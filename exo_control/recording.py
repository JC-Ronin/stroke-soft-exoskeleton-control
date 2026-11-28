"""实验会话桥接与异步记录。

SessionBridge / SessionRecorder 原样取自旧项目 libs/app_recording.py：只记录数据及发布状态，不改变硬件控制。
ControlRecorder 合并了 013 / 014 的 FullLowerLimbDataRecorder：公共列在此生成，
气动相关列由当前气动方案（pneumatics.dual_pump / single_pump）的 record_fields 提供，列名与旧脚本完全一致。
"""
import csv
import json
import os
from pathlib import Path
import queue
import threading
import time
import uuid
import numpy as np
from .session_common import EXP_DATA_ROOT, Clock, atomic_json, new_session, shanghai, valid_patient, valid_sid

# 旧布局（无患者 ID）的会话根目录；必须与电脑端 runner.py 的 RECORD_ROOT 一致，数据管理才能找到。
DEFAULT_ROOT = Path('/home/jcronin/proj_002_lower_limb-20260316/01-recorded_data')
DATA_ROOT = Path(EXP_DATA_ROOT)


class SessionBridge:
    def __init__(self, root=None, session=None, data_root=None):
        self.root = Path(root or DEFAULT_ROOT)
        self.data_root = Path(data_root or DATA_ROOT)
        self.session = session
        self.session_dir = None
        source = os.environ.get('LOWERLIMB_SESSION_FILE')
        if session is None and source:
            candidate = Path(source).resolve(strict=True)
            # 旧布局 root/<编号>/session.json；按患者布局 data_root/<患者ID>/<编号>/session.json。
            legacy = candidate.parent.parent == self.root.resolve()
            by_patient = candidate.parent.parent.parent == self.data_root.resolve()
            if not (legacy or by_patient) or candidate.name != 'session.json':
                raise ValueError('实验会话路径不合法。')
            self.session = json.loads(candidate.read_text(encoding='utf-8'))
            if candidate.parent.name != self.session.get('session_id') or by_patient and (
                    valid_patient(self.session.get('patient_id')) != candidate.parent.parent.name):
                raise ValueError('实验会话路径与编号不一致。')
            self.session_dir = candidate.parent
        self.linked = bool(self.session and self.session.get('linked_imu'))
        self.clock = Clock((self.session or {}).get('clock', {}).get('offset_ns', 0))
        self.lock = threading.RLock()
        self.state = {}
        self.directory = None
        if self.session:
            self.open_session(self.session)

    def open_session(self, session):
        self.session = session
        sid = valid_sid(session['session_id'])
        if self.session_dir is not None and self.session_dir.name == sid:
            self.directory = self.session_dir
        else:
            self.directory = self.root / sid
        self.directory.mkdir(parents=True, exist_ok=True)
        session = dict(session, device_clock=self.clock.metadata())
        atomic_json(self.directory / 'session.json', session)
        self.state = {'session_id': session['session_id'], 'recording': False,
                      'control_state': 'ready', 'save_status': 'not_started', 'ended': False,
                      'pid': os.getpid()}
        self.update()

    def ensure(self):
        if self.directory is None:
            self.open_session(new_session('standalone', False))

    def _read(self, name):
        if self.directory is None:
            return {}
        try:
            value = json.loads((self.directory/name).read_text(encoding='utf-8'))
            return value if value.get('session_id') == self.session['session_id'] else {}
        except (OSError, ValueError, AttributeError):
            return {}

    def imu_ready(self):
        if not self.linked:
            return True
        presence = self._read('app_presence.json')
        age = time.monotonic()-presence.get('server_monotonic',0)
        return bool(presence.get('ready') and 0 <= age < 4)

    def await_imu_start(self, cancel, timeout=12):
        if not self.linked:
            return
        if not self.imu_ready():
            raise RuntimeError('电脑未在线或七台 IMU 未就绪')
        request_id = uuid.uuid4().hex
        self.update(control_state='awaiting_imu',start_request_id=request_id)
        deadline = time.monotonic()+timeout
        while time.monotonic()<deadline and not cancel.is_set():
            ack = self._read('app_start_ack.json')
            age = time.monotonic()-ack.get('server_monotonic',0)
            if ack.get('request_id')==request_id and ack.get('recording') and 0<=age<4 and self.imu_ready():
                self.update(imu_started_epoch_ns=ack.get('imu_started_epoch_ns'))
                return
            cancel.wait(.05)
        raise RuntimeError('启动已取消或未收到电脑 IMU 写盘确认，未启动助力')

    def update(self, **fields):
        with self.lock:
            if self.directory is None:
                return
            self.state.update(fields)
            self.state['updated_at'] = shanghai(self.clock.epoch())
            try:
                atomic_json(self.directory / 'status.json', self.state)
            except OSError as exc:
                # 状态盘损坏绝不能阻止原有泄气/释放路径。
                self.state['state_publication_error'] = str(exc)

    def end_without_recording(self, reason):
        try:
            self.ensure()
        except OSError as exc:
            self.state['state_publication_error'] = str(exc)
            return
        if not self.state.get('ended'):
            stamp = self.clock.epoch()
            self.update(recording=False, ended=True, stop_epoch_ns=stamp,
                        recording_stopped_at=shanghai(stamp), stop_reason=reason,
                        save_status='no_data')


class MatrixFile:
    """把全部鞋垫矩阵追加写入单个 .npy 文件，第 i 帧对应 CSV 第 i 行数据（frame_seq = i）。

    文件头预留固定长度，每次落盘都改写其中的帧数，断电后已落盘部分仍可直接 np.load。"""
    HEADER = 128

    def __init__(self, path):
        self.path = path
        self.f = path.open('xb')
        self.f.write(b' ' * self.HEADER)
        self.shape, self.dtype, self.count = None, np.dtype(np.uint16), 0

    def append(self, matrices):
        block = np.stack(matrices)
        if self.shape is None:
            self.shape, self.dtype = block.shape[1:], block.dtype
        elif block.shape[1:] != self.shape:
            raise ValueError(f'鞋垫矩阵尺寸由 {self.shape} 变为 {block.shape[1:]}')
        self.f.write(np.ascontiguousarray(block, dtype=self.dtype).tobytes())
        self.count += len(block)

    def sync(self):
        header = repr({'descr': np.lib.format.dtype_to_descr(self.dtype), 'fortran_order': False,
                       'shape': (self.count, *(self.shape or ()))})
        self.f.seek(0)
        self.f.write(b'\x93NUMPY\x01\x00' + (self.HEADER - 10).to_bytes(2, 'little')
                     + header.ljust(self.HEADER - 11).encode('latin1') + b'\n')
        self.f.seek(0, os.SEEK_END)
        self.f.flush()
        os.fsync(self.f.fileno())

    def close(self):
        self.f.close()


class SessionRecorder:
    def __init__(self, record_dir, bridge):
        self.bridge = bridge
        self.lock = threading.RLock()
        self.recording = False
        self.count = 0
        self.saved_count = 0
        self.part = 0
        self.thread = None
        self.error = ''
        self.started_mono = None

    def start(self):
        with self.lock:
            if self.recording:
                return
            if self.thread and self.thread.is_alive():
                raise RuntimeError('上一次记录仍在落盘。')
            if self.bridge.linked and self.bridge.state.get('ended'):
                raise RuntimeError('本次联动实验已结束，请退出脚本后从 App 新建实验。')
            self.bridge.ensure()
            self.part += 1
            prefix = self.bridge.session['session_id'] + f'_part{self.part:03d}'
            # 不覆盖上次断电留下的文件。
            while (self.bridge.directory / (prefix + '_control.csv')).exists():
                self.part += 1
                prefix = self.bridge.session['session_id'] + f'_part{self.part:03d}'
            self.prefix = prefix
            self.csv_path = self.bridge.directory / (prefix + '_control.csv')
            self.matrix_path = self.bridge.directory / (prefix + '_insole_matrices.npy')
            self.queue = queue.Queue(maxsize=8192)
            self.stopping = threading.Event()
            self.count = self.saved_count = 0
            self.error = ''
            self.started_mono = time.monotonic()
            self.recording = True
            self.bridge.update(recording=True, ended=False, stop_epoch_ns=None,
                               recording_stopped_at=None, save_status='recording',
                               recording_started_at=shanghai(self.bridge.clock.epoch()), part=self.part)
            self.thread = threading.Thread(target=self._writer, name='insole-recorder', daemon=True)
            self.thread.start()

    def append_frame(self, row, matrix, foot, source_ns, mono_ns):
        if not self.recording:
            return
        stamp = self.bridge.clock.epoch(mono_ns)
        item = dict(row, timestamp_shanghai=shanghai(stamp), epoch_ns=stamp,
                    source_epoch_ns=int(source_ns), receive_monotonic_ns=int(mono_ns), frame_seq=self.count,
                    session_id=self.bridge.session['session_id'])
        try:
            self.queue.put_nowait((item, matrix.copy(), foot))
            self.count += 1
        except queue.Full:
            self.error = '记录队列已满；数据不完整，控制逻辑未被改变。'
            self._mark_stop('queue_overflow')

    def _mark_stop(self, reason):
        self.recording = False
        self.stopping.set()
        stamp = self.bridge.clock.epoch()
        try:
            if not self.bridge.state.get('ended'):
                self.bridge.update(recording=False, ended=True, stop_epoch_ns=stamp,
                                   recording_stopped_at=shanghai(stamp), stop_reason=reason,
                                   save_status='failed' if self.error else 'saving', error=self.error)
        except OSError as exc:
            self.error = '状态文件写入失败：' + str(exc)

    def _writer(self):
        # 每次记录只产生两个数据文件：逐帧 CSV + 单个矩阵 .npy；时间戳、足别等都在 CSV 中，按行号对应。
        batch = []
        f = matrices = None
        try:
            f = self.csv_path.open('x', newline='', encoding='utf-8-sig')
            matrices = MatrixFile(self.matrix_path)
            writer = None
            last_flush = time.monotonic()
            def flush_batch():
                if batch:
                    matrices.append([v[1] for v in batch])
                    batch.clear()
                f.flush()
                os.fsync(f.fileno())
                matrices.sync()
            while not self.stopping.is_set() or not self.queue.empty():
                try:
                    item = self.queue.get(timeout=.2)
                    if writer is None:
                        writer = csv.DictWriter(f, fieldnames=list(item[0]))
                        writer.writeheader()
                    writer.writerow(item[0])
                    batch.append(item)
                    self.saved_count += 1
                except queue.Empty:
                    pass
                if len(batch) >= 256 or time.monotonic() - last_flush >= 1:
                    flush_batch()
                    last_flush = time.monotonic()
            flush_batch()
        except Exception as exc:
            with self.lock:
                self.error = '数据保存失败：' + str(exc)
                self._mark_stop('writer_error')
        finally:
            for handle in (f, matrices):
                if handle:
                    handle.close()
            try:
                self.bridge.update(save_status='failed' if self.error else 'completed',
                                   saved_frames=self.saved_count, error=self.error,
                                   csv_file=str(self.csv_path), matrix_file=str(self.matrix_path))
            except OSError:
                pass

    def stop_and_save(self):
        with self.lock:
            if self.thread is None:
                self.bridge.end_without_recording('stop_before_data')
                return None, None, 0
            self._mark_stop('web_stop_recording')
            thread = self.thread
        thread.join(timeout=15)
        if thread.is_alive():
            self.error = '落盘尚未完成，请查看状态文件；硬件释放不因此被阻塞。'
            self.bridge.update(save_status='saving', error=self.error)
        return self.csv_path, self.matrix_path, self.saved_count

    def is_recording(self):
        return self.recording

    def row_count(self):
        return self.count

    def elapsed_seconds(self):
        return time.monotonic() - self.started_mono if self.recording else 0.0


class ControlRecorder(SessionRecorder):
    """每个完整鞋垫帧写一行：步态/髋电机公共列 + 气动方案专属列 + 各阶段平均时长。"""

    def __init__(self, record_dir, bridge, variant):
        super().__init__(record_dir, bridge)
        self.variant = variant

    def record(self, frame, update, control, target_torque, motor_feedback, pneumatic, received_ns, received_mono_ns) -> None:
        with self.lock:
            if not self.recording:
                return
            row: dict[str, object] = {
                "timestamp": update.timestamp,
                "foot": update.foot,
                "grf": update.grf,
                "cop_y": update.cop_y,
                "heel_sum": update.heel_sum,
                "toe_sum": update.toe_sum,
                "filtered_grf": update.filtered_grf,
                "filtered_heel_sum": update.filtered_heel_sum,
                "effective_grf_threshold": update.effective_grf_threshold,
                "effective_heel_threshold": update.effective_heel_threshold,
                "grf_active": int(update.grf_active),
                "heel_active": int(update.heel_active),
                "hs_edge": int(update.hs_edge),
                "event": "|".join(event.value for event in update.events),
                "assist_side": control.assist_side,
                "nonassist_side": control.nonassist_side,
                "assist_phase": control.phase.value,
                "assist_ready": int(control.assist_ready),
                "standing": int(control.standing),
                "expected_hs_side": control.expected_hs_side,
                "recovery_count": control.recovery_count,
                "transition_source": control.last_transition_source,
                "target_torque": target_torque,
                "motor_torque": "" if motor_feedback is None else motor_feedback.torque,
                "motor_position": "" if motor_feedback is None else motor_feedback.position,
                "motor_speed": "" if motor_feedback is None else motor_feedback.speed,
                "motor_temperature": "" if motor_feedback is None else motor_feedback.temperature,
                "motor_error_code": "" if motor_feedback is None else motor_feedback.error_code,
            }
            row.update(self.variant.record_fields(pneumatic))
            for key, value in control.phase_averages.items():
                row[f"avg_{key}"] = "" if value is None else value
            self.append_frame(row, frame.matrix, update.foot, received_ns, received_mono_ns)
