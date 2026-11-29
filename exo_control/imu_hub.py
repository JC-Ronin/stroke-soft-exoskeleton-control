"""七台 WT901PWIFI Wi-Fi IMU 汇集服务（树莓派常驻进程，只用标准库）。

- 监听 TCP 1399（同时兼容 UDP 1399），按帧内设备 ID 区分各台 IMU，再按绑定表对应到身体部位；
- 每帧以树莓派 CLOCK_MONOTONIC 打接收时间。控制程序给鞋垫帧打时间用的是同一个时钟，
  因此树莓派控制数据、双鞋垫数据、七 IMU 数据三方在同一时间轴上，无需跨设备对时；
- HTTP（默认 8090）：GET /status 供电脑 App 显示，任何地址可读；
  /record/start、/record/stop、/window 只接受本机（控制程序）请求。

协议：每帧 54 字节，"WT"+10 位数字 ID 共 12 字节，片上时间（年月日时分秒 + 毫秒），
加速度/角速度/磁场/角度/温度/电量/信号/版本各 int16 小端，最后 \\r\\n。
"""
from __future__ import annotations

import csv
import json
import os
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
import queue
import re
import selectors
import socket
import struct
import threading
import time
from urllib.parse import parse_qs, urlparse

REPO_ROOT = Path(__file__).resolve().parent.parent
DEVICES_FILE = REPO_ROOT / "configs" / "imu" / "devices.json"
STATE_DIR = Path("/home/jcronin/.local/share/lowerlimb-control")
BINDING_FILE = STATE_DIR / "imu_binding.json"
# 只允许把 IMU 数据写进实验数据目录（与 runner / recording 的两个根目录一致）。
DATA_ROOTS = (Path("/home/jcronin/stroke-soft-exoskeleton-exp-data"),
              Path("/home/jcronin/proj_002_lower_limb-20260316/01-recorded_data"))

FRAME_LEN = 54
FIELDS = struct.Struct("<6BH16h")
DEVICE_ID = re.compile(r"WT\d{10}")
CONNECTED_SECONDS = 1.0      # 超过该时长没有新帧即视为断开
READY_MIN_RATE = 50.0        # 实收频率低于该值不算就绪（名义 100 Hz）
IDLE_CLOSE_SECONDS = 5.0     # TCP 连接持续无数据则关闭，等设备重连
RING_SECONDS = 15            # 保留最近若干秒数据供站立静止核对


def battery_percent(volts):
    """WT901PWIFI 锂电池电压 → 剩余电量百分比（厂家资料的分段表）。"""
    for limit, percent in ((3.96, 100), (3.93, 90), (3.87, 75), (3.82, 60), (3.79, 50), (3.77, 40),
                           (3.73, 30), (3.70, 20), (3.68, 15), (3.50, 10), (3.40, 5)):
        if volts > limit:
            return percent
    return 0


def parse(frame):
    yy, mo, dd, hh, mi, ss, ms, *v = FIELDS.unpack_from(frame, 12)
    return {
        "id": frame[:12].decode("ascii", "replace"),
        "device_time": f"20{yy:02d}-{mo:02d}-{dd:02d} {hh:02d}:{mi:02d}:{ss:02d}.{ms:03d}",
        "acc": tuple(x / 32768 * 16 for x in v[0:3]),
        "gyro": tuple(x / 32768 * 2000 for x in v[3:6]),
        "mag": tuple(x * 100 / 1024 for x in v[6:9]),
        "angle": tuple(x / 32768 * 180 for x in v[9:12]),
        "temp": v[12] / 100,
        "battery": (v[13] & 0xFFFF) / 100,
        "rssi": v[14],
        "version": v[15] & 0xFFFF,
    }


def frames(buffer):
    """从缓冲区切出完整帧；不以 WT 开头或结尾不是 \\r\\n 的字节丢弃后重新对齐。"""
    while True:
        start = buffer.find(b"WT")
        if start < 0:
            del buffer[:max(0, len(buffer) - 1)]
            return
        del buffer[:start]
        if len(buffer) < FRAME_LEN:
            return
        if buffer[FRAME_LEN - 2:FRAME_LEN] != b"\r\n":
            del buffer[:2]
            continue
        yield bytes(buffer[:FRAME_LEN])
        del buffer[:FRAME_LEN]


def load_devices(path=DEVICES_FILE):
    data = json.loads(Path(path).read_text(encoding="utf-8"))
    names = [s["name"] for s in data["segments"]]
    if len(set(names)) != len(names):
        raise ValueError("IMU 部位名称重复")
    return data


def validate_binding(binding, segments):
    """binding: {部位: 设备ID 或 ""}；部位必须已定义，设备 ID 不能重复。"""
    if not isinstance(binding, dict) or set(binding) - set(segments):
        raise ValueError("IMU 绑定的部位无效")
    used = [v for v in binding.values() if v]
    if any(not isinstance(v, str) or not DEVICE_ID.fullmatch(v) for v in used):
        raise ValueError("IMU 设备 ID 格式应为 WT + 10 位数字")
    if len(set(used)) != len(used):
        raise ValueError("同一台 IMU 不能绑定到两个部位")
    return {name: binding.get(name) or "" for name in segments}


class Device:
    def __init__(self, device_id):
        self.id = device_id
        self.address = None
        self.transport = ""
        self.frames = 0
        self.last_mono = 0
        self.latest = None
        self.arrivals = deque(maxlen=400)
        self.ring = deque(maxlen=RING_SECONDS * 120)

    def rate(self, now_ns):
        cutoff = now_ns - 2_000_000_000
        return sum(1 for t in self.arrivals if t >= cutoff) / 2.0

    def status(self, now_ns):
        age = (now_ns - self.last_mono) / 1e9 if self.last_mono else None
        rate = self.rate(now_ns)
        s = self.latest or {}
        connected = age is not None and age < CONNECTED_SECONDS
        return {
            "device_id": self.id, "ip": self.address[0] if self.address else "", "transport": self.transport,
            "connected": connected, "ready": connected and rate >= READY_MIN_RATE,
            "rate_hz": round(rate, 1), "age_s": None if age is None else round(age, 2), "frames": self.frames,
            "battery_v": s.get("battery"), "battery_pct": battery_percent(s["battery"]) if s else None,
            "rssi_dbm": s.get("rssi"), "temp_c": s.get("temp"), "version": s.get("version"),
            "angles": [round(a, 2) for a in s["angle"]] if s else None,
            "acc": [round(a, 3) for a in s["acc"]] if s else None,
            "device_time": s.get("device_time"),
        }


CSV_COLUMNS = ["epoch_ns", "receive_monotonic_ns", "segment", "device_id", "device_frame_seq", "device_time",
               "acc_x_g", "acc_y_g", "acc_z_g", "gyro_x_dps", "gyro_y_dps", "gyro_z_dps",
               "mag_x_ut", "mag_y_ut", "mag_z_ut", "roll_deg", "pitch_deg", "yaw_deg",
               "temp_c", "battery_v", "rssi_dbm"]


class Recorder:
    """把七台 IMU 写入同一个长格式 CSV（每帧一行，按 segment / device_id 区分）。

    epoch_ns 由控制程序传入的时钟锚点换算，与鞋垫 CSV 的 epoch_ns 用同一换算；receive_monotonic_ns 为原始单调钟。"""

    def __init__(self, directory, prefix, clock, binding, owner_pid=None):
        self.directory, self.prefix, self.binding = Path(directory), prefix, dict(binding)
        self.clock = {k: int(clock[k]) for k in ("anchor_source_epoch_ns", "anchor_monotonic_ns", "subtract_offset_ns")}
        self.owner_pid = owner_pid
        self.path = self.directory / f"{prefix}_imu.csv"
        self.meta_path = self.directory / f"{prefix}_imu_meta.json"
        self.queue = queue.Queue(maxsize=200_000)
        self.stopping = threading.Event()
        self.rows = 0
        self.per_device = {}
        self.error = ""
        self.stop_reason = ""
        self.started_mono = time.monotonic_ns()
        self.stopped_mono = None
        self.file = self.path.open("x", newline="", encoding="utf-8-sig")
        self.thread = threading.Thread(target=self._writer, name="imu-recorder", daemon=True)
        self.thread.start()

    def epoch(self, mono_ns):
        c = self.clock
        return c["anchor_source_epoch_ns"] + (mono_ns - c["anchor_monotonic_ns"]) - c["subtract_offset_ns"]

    def append(self, segment, device, sample, mono_ns):
        if self.stopping.is_set():
            return
        seq = self.per_device.get(device.id, 0)
        self.per_device[device.id] = seq + 1
        row = [self.epoch(mono_ns), mono_ns, segment, device.id, seq, sample["device_time"],
               *(f"{x:.5f}" for x in sample["acc"]), *(f"{x:.3f}" for x in sample["gyro"]),
               *(f"{x:.2f}" for x in sample["mag"]), *(f"{x:.3f}" for x in sample["angle"]),
               sample["temp"], sample["battery"], sample["rssi"]]
        try:
            self.queue.put_nowait(row)
        except queue.Full:
            self.error = "IMU 记录队列已满，数据不完整"

    def _writer(self):
        try:
            writer = csv.writer(self.file)
            writer.writerow(CSV_COLUMNS)
            last_flush = time.monotonic()
            while not self.stopping.is_set() or not self.queue.empty():
                try:
                    writer.writerow(self.queue.get(timeout=.2))
                    self.rows += 1
                except queue.Empty:
                    pass
                if time.monotonic() - last_flush >= 1:
                    self.file.flush()
                    os.fsync(self.file.fileno())
                    last_flush = time.monotonic()
            self.file.flush()
            os.fsync(self.file.fileno())
        except Exception as exc:
            self.error = "IMU 数据保存失败：" + str(exc)
        finally:
            self.file.close()

    def stop(self, reason):
        if self.stopping.is_set():
            return
        self.stop_reason = reason
        self.stopped_mono = time.monotonic_ns()
        self.stopping.set()
        self.thread.join(15)
        meta = {"csv_file": self.path.name, "rows": self.rows, "frames_per_device": self.per_device,
                "binding": self.binding, "stop_reason": reason, "error": self.error,
                "started_monotonic_ns": self.started_mono, "stopped_monotonic_ns": self.stopped_mono,
                "started_epoch_ns": self.epoch(self.started_mono), "stopped_epoch_ns": self.epoch(self.stopped_mono),
                "clock": self.clock,
                "time_basis": "receive_monotonic_ns 为树莓派 CLOCK_MONOTONIC，与控制/鞋垫 CSV 同一时钟；"
                              "TCP 可能把多帧合并到达，相邻帧接收时间相同，可结合 device_time 片上毫秒时间重建均匀时间轴",
                "units": {"acc": "g", "gyro": "deg/s", "mag": "uT", "angle": "deg (roll, pitch, yaw)",
                          "temp": "degC", "battery": "V", "rssi": "dBm"}}
        tmp = self.meta_path.with_name(self.meta_path.name + ".tmp")
        tmp.write_text(json.dumps(meta, ensure_ascii=False, indent=2), encoding="utf-8")
        os.replace(tmp, self.meta_path)

    def summary(self):
        return {"active": not self.stopping.is_set(), "file": self.path.name, "rows": self.rows,
                "error": self.error, "stop_reason": self.stop_reason,
                "seconds": round(((self.stopped_mono or time.monotonic_ns()) - self.started_mono) / 1e9, 1)}


class Hub:
    def __init__(self, devices_file=DEVICES_FILE, binding_file=BINDING_FILE, data_roots=DATA_ROOTS):
        config = load_devices(devices_file)
        self.config = config
        self.segments = [(s["name"], s["label"]) for s in config["segments"]]
        self.default_binding = validate_binding(config.get("default_binding", {}), [n for n, _ in self.segments])
        self.binding_file = Path(binding_file)
        self.data_roots = tuple(Path(p) for p in data_roots)
        self.lock = threading.Lock()
        self.devices: dict[str, Device] = {}
        self.recorder: Recorder | None = None
        self.binding_mtime = None
        self.binding, self.binding_verified = dict(self.default_binding), False
        self.reload_binding()

    # ---- 绑定 ----
    def reload_binding(self):
        try:
            mtime = self.binding_file.stat().st_mtime_ns
        except OSError:
            mtime = None
        if mtime == self.binding_mtime:
            return
        self.binding_mtime = mtime
        binding, verified = dict(self.default_binding), False
        if mtime is not None:
            try:
                data = json.loads(self.binding_file.read_text(encoding="utf-8"))
                binding = validate_binding(data["binding"], [n for n, _ in self.segments])
                verified = bool(data.get("verified"))
            except (OSError, ValueError, KeyError, TypeError):
                pass
        with self.lock:
            self.binding, self.binding_verified = binding, verified

    def segment_of(self, device_id):
        for name, bound in self.binding.items():
            if bound == device_id:
                return name
        return ""

    # ---- 数据 ----
    def on_frame(self, frame, mono_ns, address, transport):
        device_id = frame[:12].decode("ascii", "replace")
        if not DEVICE_ID.fullmatch(device_id):
            return
        sample = parse(frame)
        with self.lock:
            device = self.devices.get(device_id)
            if device is None:
                device = self.devices[device_id] = Device(device_id)
            device.address, device.transport = address, transport
            device.frames += 1
            device.last_mono = mono_ns
            device.latest = sample
            device.arrivals.append(mono_ns)
            device.ring.append((mono_ns, *sample["angle"], *sample["acc"], *sample["gyro"]))
            recorder = self.recorder
            segment = self.segment_of(device_id)
        if recorder is not None and segment:
            recorder.append(segment, device, sample, mono_ns)

    def status(self):
        now = time.monotonic_ns()
        with self.lock:
            bound = set(self.binding.values())
            segments = []
            for name, label in self.segments:
                device_id = self.binding.get(name, "")
                device = self.devices.get(device_id)
                item = device.status(now) if device else {"device_id": device_id, "connected": False, "ready": False}
                item.update(name=name, label=label, device_id=device_id)
                segments.append(item)
            unbound = [d.status(now) for d_id, d in sorted(self.devices.items()) if d_id not in bound]
            recorder = self.recorder.summary() if self.recorder else None
            verified = self.binding_verified
        return {"api": 1, "server_monotonic_ns": now, "segments": segments, "unbound": unbound,
                "ready_count": sum(1 for s in segments if s["ready"]), "total": len(segments),
                "binding_verified": verified, "recording": recorder,
                "tcp_port": self.config.get("tcp_port", 1399)}

    def window(self, start_ns, end_ns):
        """[start_ns, end_ns] 内各部位的样本：mono_ns, roll, pitch, yaw, acc xyz, gyro xyz。"""
        with self.lock:
            result = {}
            for name, _label in self.segments:
                device = self.devices.get(self.binding.get(name, ""))
                rows = [list(r) for r in device.ring if start_ns <= r[0] <= end_ns] if device else []
                result[name] = {"device_id": self.binding.get(name, ""), "samples": rows}
        return result

    # ---- 记录 ----
    def start_recording(self, directory, prefix, clock, owner_pid=None):
        directory = Path(directory).resolve()
        if not any(root.resolve() in directory.parents for root in self.data_roots) or not directory.is_dir():
            raise ValueError("IMU 记录目录不在实验数据目录内")
        if not re.fullmatch(r"[\w-]{1,120}", prefix):
            raise ValueError("IMU 记录文件名无效")
        with self.lock:
            if self.recorder is not None and not self.recorder.stopping.is_set():
                raise ValueError("IMU 已在记录另一实验，请先结束")
            binding = dict(self.binding)
        recorder = Recorder(directory, prefix, clock, binding, owner_pid)
        with self.lock:
            self.recorder = recorder
        return recorder.summary()

    def stop_recording(self, reason="control_stop"):
        with self.lock:
            recorder = self.recorder
        if recorder is None:
            return None
        recorder.stop(reason)
        return recorder.summary()

    def housekeeping(self):
        """每秒一次：重新读取绑定；记录发起进程意外退出时自动结束记录，避免文件无限增长。"""
        self.reload_binding()
        recorder = self.recorder
        if recorder and not recorder.stopping.is_set() and recorder.owner_pid:
            try:
                os.kill(recorder.owner_pid, 0)
            except ProcessLookupError:
                recorder.stop("owner_process_exited")
            except PermissionError:
                pass


def serve_network(hub, port, stop):
    sel = selectors.DefaultSelector()
    tcp = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    tcp.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    tcp.bind(("0.0.0.0", port))
    tcp.listen(32)
    tcp.setblocking(False)
    udp = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    udp.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    udp.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 4 * 1024 * 1024)
    udp.bind(("0.0.0.0", port))
    udp.setblocking(False)
    sel.register(tcp, selectors.EVENT_READ, "accept")
    sel.register(udp, selectors.EVENT_READ, "udp")
    conns = {}
    udp_buffers = {}
    last_house = time.monotonic()

    def close(conn):
        sel.unregister(conn)
        conns.pop(conn, None)
        conn.close()

    print(f"IMU hub: TCP/UDP 0.0.0.0:{port}", flush=True)
    while not stop.is_set():
        for key, _mask in sel.select(0.5):
            if key.data == "accept":
                try:
                    conn, address = tcp.accept()
                except OSError:
                    continue
                conn.setblocking(False)
                conn.setsockopt(socket.SOL_SOCKET, socket.SO_KEEPALIVE, 1)
                conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                sel.register(conn, selectors.EVENT_READ, "conn")
                conns[conn] = [bytearray(), address, time.monotonic()]
                print(time.strftime("%H:%M:%S"), "connected", address, flush=True)
            elif key.data == "udp":
                try:
                    data, address = udp.recvfrom(4096)
                except OSError:
                    continue
                mono = time.monotonic_ns()
                buffer = udp_buffers.setdefault(address, bytearray())
                buffer.extend(data)
                for frame in frames(buffer):
                    hub.on_frame(frame, mono, address, "udp")
            else:
                conn = key.fileobj
                state = conns[conn]
                try:
                    data = conn.recv(65536)
                except (BlockingIOError, InterruptedError):
                    continue
                except OSError:
                    data = b""
                if not data:
                    print(time.strftime("%H:%M:%S"), "closed", state[1], flush=True)
                    close(conn)
                    continue
                mono = time.monotonic_ns()
                state[2] = time.monotonic()
                state[0].extend(data)
                for frame in frames(state[0]):
                    hub.on_frame(frame, mono, state[1], "tcp")
        now = time.monotonic()
        for conn, state in list(conns.items()):
            if now - state[2] > IDLE_CLOSE_SECONDS:
                print(time.strftime("%H:%M:%S"), "idle close", state[1], flush=True)
                close(conn)
        if now - last_house >= 1:
            last_house = now
            hub.housekeeping()


def make_handler(hub):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *args):
            pass

        def reply(self, code, payload):
            body = json.dumps(payload, ensure_ascii=False).encode("utf-8")
            self.send_response(code)
            self.send_header("Content-Type", "application/json; charset=utf-8")
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)

        def local_only(self):
            if self.client_address[0] != "127.0.0.1":
                self.reply(403, {"ok": False, "message": "只允许本机控制程序调用"})
                return False
            return True

        def do_GET(self):
            url = urlparse(self.path)
            if url.path == "/status":
                self.reply(200, hub.status())
            elif url.path == "/window" and self.local_only():
                query = parse_qs(url.query)
                try:
                    start, end = int(query["start_ns"][0]), int(query["end_ns"][0])
                except (KeyError, ValueError, IndexError):
                    self.reply(400, {"ok": False, "message": "参数无效"})
                    return
                self.reply(200, {"ok": True, "segments": hub.window(start, end)})
            elif url.path != "/window":
                self.reply(404, {"ok": False, "message": "not found"})

        def do_POST(self):
            if not self.local_only():
                return
            try:
                length = int(self.headers.get("Content-Length", "0"))
                body = json.loads(self.rfile.read(min(length, 65536)) or b"{}")
                if self.path == "/record/start":
                    result = hub.start_recording(body["directory"], body["prefix"], body["clock"], body.get("owner_pid"))
                elif self.path == "/record/stop":
                    result = hub.stop_recording(body.get("reason", "control_stop"))
                else:
                    self.reply(404, {"ok": False, "message": "not found"})
                    return
                self.reply(200, {"ok": True, "recording": result})
            except (ValueError, KeyError, TypeError, OSError) as exc:
                self.reply(400, {"ok": False, "message": str(exc)})

    return Handler


def main():
    hub = Hub()
    stop = threading.Event()
    http = ThreadingHTTPServer(("0.0.0.0", int(hub.config.get("http_port", 8090))), make_handler(hub))
    http.daemon_threads = True
    threading.Thread(target=http.serve_forever, name="imu-http", daemon=True).start()
    try:
        serve_network(hub, int(hub.config.get("tcp_port", 1399)), stop)
    except KeyboardInterrupt:
        pass
    finally:
        hub.stop_recording("hub_exit")
        http.shutdown()


if __name__ == "__main__":
    main()
