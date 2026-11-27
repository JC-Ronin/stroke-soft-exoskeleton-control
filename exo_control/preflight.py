"""启动前通信检查。显式点击后才打开串口；不初始化气泵或助力算法。

原样取自旧项目 libs/app_preflight.py 与 code-014 的 InsoleOnlyPreflight，
仅把通过 backend 模块间接取得的类改为直接导入。

电机反馈需要请求：检查仅发送 mode=1、T/W/Pos/Kp/Kd 全零命令，非纯只读操作。
固定鞋垫 by-path / 电机 by-id，禁止自动把其他串口当鞋垫。
"""
import os
from pathlib import Path
import struct
import threading
import time

from .drivers.insole_parser import InsoleSerialReader
from .hip_motor import IdentifyingMotor, MotorCommand


def checked_reader_type(base):
    class CompleteFrameReader(base):
        def _run(self):
            mask = 0
            try:
                while self.running:
                    if self.ser.read(1) != b'<':
                        continue
                    if self.ser.read(2) != b'\xaa\x55':
                        continue
                    meta = self.ser.read(2)
                    if len(meta) != 2:
                        continue
                    area, seq = meta
                    payload = self.ser.read(56)
                    if len(payload) != 56 or not 65 <= area <= 68:
                        mask = 0
                        continue
                    if self.prev_seq is not None and seq != self.prev_seq:
                        if mask == 15:
                            self._emit_frame()
                        mask = 0
                    self.pressure_data[area-65] = struct.unpack('<28H', payload)
                    mask |= 1 << (area-65)
                    self.prev_seq = seq
            except Exception as exc:
                self.last_error = str(exc)
            finally:
                self.running = False
    return CompleteFrameReader


class ObservedMotor:
    def __init__(self, raw, owner):
        self.raw, self.owner = raw, owner
    def send_recv(self, command):
        state = self.raw.send_recv(command)
        self.owner.observe_motor(state)
        return state
    def close(self):
        self.raw.close()


class HardwarePreflight:
    def __init__(self, config):
        self.config = config
        self.lock = threading.RLock()
        self.halt = threading.Event()
        self.thread = None
        self.readers = []
        self.motor = None
        self.motor_id = None
        self.sink = None
        self.claimed = False
        self.closed = False
        self.items = {k:{'count':0,'stamp':0.0,'error':'未检查'} for k in ('left','right','motor')}

    def _frame(self, frame):
        with self.lock:
            item = self.items[frame.foot]
            item.update(count=item['count']+1,stamp=time.monotonic(),error='')
            sink = self.sink
        if sink:
            sink(frame)

    def observe_motor(self, state):
        with self.lock:
            item = self.items['motor']
            if state is None or state.motor_id != self.motor_id or state.mode != 1 or state.error_code:
                item.update(count=0,stamp=0.0,error='反馈缺失/ID、模式或错误码异常')
                return
            item.update(count=item['count']+1,stamp=time.monotonic(),error='',motor_id=state.motor_id)

    def snapshot(self):
        now = time.monotonic()
        with self.lock:
            result = {}
            for name,item in self.items.items():
                age = now-item['stamp'] if item['stamp'] else None
                reader = next((r for r in self.readers if r.foot==name),None)
                alive = bool(reader.running) if reader else name=='motor' and self.motor is not None
                result[name] = dict(item, age=age, ready=not self.closed and alive and
                                     item['count']>=3 and age is not None and age<1 and not item['error'])
            return result

    def ready(self):
        return all(v['ready'] for v in self.snapshot().values())

    def start(self):
        c = self.config
        ports = {'left':c.linux_left_insole_port,'right':c.linux_right_insole_port,'motor':c.linux_motor_port}
        resolved = []
        for name,port in ports.items():
            prefix = '/dev/serial/by-id/' if name=='motor' else '/dev/serial/by-path/'
            if not port.startswith(prefix) or not Path(port).exists():
                raise RuntimeError(f'{name} 固定串口缺失或不是要求的设备路径：{port}')
            resolved.append(os.path.realpath(port))
        if len(set(resolved)) != 3:
            raise RuntimeError('鞋垫与电机路径指向重复串口，拒绝检查')
        Reader = checked_reader_type(InsoleSerialReader)
        try:
            for foot in ('left','right'):
                reader = Reader(port=ports[foot],foot=foot,baudrate=c.insole_baudrate,
                                timeout=.1,toe_rows=c.toe_rows,heel_rows=c.heel_rows,on_frame=self._frame)
                self.readers.append(reader)
                reader.start()
            raw = IdentifyingMotor(serial_port=ports['motor'],baudrate=c.motor_baudrate,
                         debug=False,feedback_timeout=c.motor_feedback_timeout)
            raw.ser.write_timeout = .2
            self.motor = ObservedMotor(raw,self)
            found = []
            # 扫描全部合法 ID，防止多电机总线上误判为单个辅助侧电机。
            for motor_id in range(15):
                if self.halt.is_set():
                    raise RuntimeError('已取消通信检查')
                for _ in range(c.motor_id_scan_attempts):
                    cmd = MotorCommand(motor_id=motor_id,mode=1,torque=0,speed=0,position=0,kp=0,kd=0)
                    state = raw.send_recv(cmd)
                    if state is not None and state.motor_id==motor_id:
                        found.append(state)
                        break
            if len(found)!=1 or found[0].motor_id not in c.motor_id_to_side:
                raise RuntimeError('电机未识别、检测到多个电机或 ID 没有辅助侧映射')
            state = found[0]
            if state.mode != 1 or state.error_code:
                raise RuntimeError(f'电机反馈异常：模式 {state.mode}，错误码 {state.error_code}')
            self.motor_id = c.motor_id = state.motor_id
            c.motor_port = ports['motor']
            c.assist_side = c.motor_id_to_side[state.motor_id]
            self.observe_motor(state)
            self.thread = threading.Thread(target=self._probe_loop,daemon=True,name='PreflightZeroTorque')
            self.thread.start()
        except Exception as exc:
            self.items['motor']['error'] = str(exc)
            self.close()
            raise

    def _probe_loop(self):
        cmd = MotorCommand(motor_id=self.motor_id,mode=1,torque=0,speed=0,position=0,kp=0,kd=0)
        while not self.halt.is_set():
            try:
                self.motor.send_recv(cmd)
            except Exception as exc:
                self.observe_motor(None)
                self.items['motor']['error'] = str(exc)
            self.halt.wait(.15)

    def claim(self):
        if self.claimed or not self.ready():
            raise RuntimeError('左右鞋垫和电机必须持续收到有效新数据，通信检查未通过或已过期')
        self.halt.set()
        if self.thread:
            self.thread.join(2)
            if self.thread.is_alive():
                raise RuntimeError('电机检查线程未退出，拒绝启动第二个串口控制线程')
        if not self.ready():
            raise RuntimeError('通信在启动交接时失效，请重新检查')
        self.claimed = True
        return self.motor, self.readers

    def close(self):
        self.sink = None
        self.halt.set()
        if self.thread and self.thread is not threading.current_thread():
            self.thread.join(2)
            if self.thread.is_alive():
                raise RuntimeError('检查线程仍在退出，不能重复占用电机串口')
        errors = []
        for reader in self.readers:
            try:
                reader.stop()
            except Exception as exc:
                errors.append(str(exc))
        if self.motor:
            try:
                self.motor.close()
            except Exception as exc:
                errors.append(str(exc))
        if errors:
            raise RuntimeError('关闭通信资源失败：'+'; '.join(errors))
        self.closed = True


class InsoleOnlyPreflight(HardwarePreflight):
    """hip_motor_enabled=false 时的通信检查：只打开左右鞋垫，髋电机串口完全不碰。"""

    def start(self):
        c = self.config
        ports = {"left": c.linux_left_insole_port, "right": c.linux_right_insole_port}
        for name, port in ports.items():
            if not port.startswith("/dev/serial/by-path/") or not Path(port).exists():
                raise RuntimeError(f"{name} 固定串口缺失或不是要求的设备路径：{port}")
        if len({os.path.realpath(port) for port in ports.values()}) != 2:
            raise RuntimeError("左右鞋垫路径指向同一串口，拒绝检查")
        Reader = checked_reader_type(InsoleSerialReader)
        try:
            for foot in ("left", "right"):
                reader = Reader(port=ports[foot], foot=foot, baudrate=c.insole_baudrate,
                                timeout=.1, toe_rows=c.toe_rows, heel_rows=c.heel_rows, on_frame=self._frame)
                self.readers.append(reader)
                reader.start()
        except Exception:
            self.close()
            raise

    def snapshot(self):
        result = super().snapshot()
        result["motor"] = dict(result["motor"], ready=not self.closed, error="", disabled=True)
        return result
