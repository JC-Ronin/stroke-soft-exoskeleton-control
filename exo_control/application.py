"""髋电机 + 膝踝气动的全下肢辅助控制主体（合并原 code-010 Application 与 code-013/014 的扩展）。

气动部分由 config.pneumatic_variant 选择 pneumatics.dual_pump 或 pneumatics.single_pump，
步态识别、髋关节力矩控制、通信检查与数据记录在两个方案间完全相同。

调试开关 hip_motor_enabled=false：不打开、不扫描髋电机串口，也不发送任何电机命令，
通信检查只要求左右鞋垫；辅助侧改由配置 assist_side 指定。
"""

from __future__ import annotations

import threading
import time
from typing import Optional

from .gait import AdaptiveFootEventDetector, AssistPhase, FootEvent, FourPhaseAssistController
from .hip_motor import MotorCommand
from .pneumatics import PneumaticMode, get_variant
from .preflight import HardwarePreflight, InsoleOnlyPreflight
from .recording import ControlRecorder


class Application:
    def __init__(self, config, bridge) -> None:
        self.args = config
        self.variant = get_variant(config.pneumatic_variant)
        self.stop_event = threading.Event()
        self.latest_updates: dict[str, object] = {}
        self.state_lock = threading.Lock()
        self.detectors = {
            "left": AdaptiveFootEventDetector("left", config),
            "right": AdaptiveFootEventDetector("right", config),
        }
        self.insole_readers = []
        self.controller = FourPhaseAssistController(config)
        self.motor = None
        self.motor_feedback = None
        self.motor_lock = threading.Lock()
        self.motor_thread: Optional[threading.Thread] = None
        self.recorder = ControlRecorder(getattr(config, "record_dir", None), bridge, self.variant)
        self.imu_recording = False
        self.pneumatics = self.variant.PneumaticController(config)
        self.last_control_phase = AssistPhase.WAITING
        self.hip_motor_enabled = bool(config.hip_motor_enabled)
        self.check = (HardwarePreflight if self.hip_motor_enabled else InsoleOnlyPreflight)(config)

    def start_hardware(self) -> None:
        # 将检查阶段已打开的串口直接交接，不重复打开、不重新盲扫。
        self.motor, self.insole_readers = self.check.claim()
        self.controller.set_assist_side(self.args.assist_side)
        try:
            self.pneumatics.initialize()
            if self.hip_motor_enabled:
                self.motor.send_recv(MotorCommand(motor_id=self.args.motor_id,
                                     mode=1, torque=0, speed=0, position=0, kp=0, kd=0))
            if not self.check.ready():
                raise RuntimeError("启动交接时通信失效，拒绝开始控制")
            self.check.sink = self._on_insole_frame
            if self.hip_motor_enabled:
                self.motor_thread = threading.Thread(target=self._motor_loop, name="MotorLoop", daemon=True)
                self.motor_thread.start()
            else:
                print(f"hip motor disabled (debug): assist_side={self.args.assist_side} from config")
        except Exception:
            self.end_control()
            raise

    def _on_insole_frame(self, frame) -> None:
        # 在完整鞋垫帧进入回调时记时，不改变检测器及控制器原有时间变量。
        received_ns, received_mono_ns = time.time_ns(), time.monotonic_ns()
        update = self.detectors[frame.foot].update(frame)
        previous_phase = self.last_control_phase
        self.controller.handle_update(update)
        control = self.controller.snapshot()
        self.last_control_phase = control.phase

        if update.events and FootEvent.HS in update.events and control.assist_ready:
            if update.foot == control.assist_side:
                self.pneumatics.request_mode(PneumaticMode.EXTENSION, f"{update.foot} assist HS")
            else:
                self.pneumatics.request_mode(PneumaticMode.FLEXION, f"{update.foot} opposite HS")
        elif control.standing and previous_phase != AssistPhase.STANDING:
            self.pneumatics.request_exhaust("standing detected")
        elif control.phase == AssistPhase.WAITING and previous_phase not in {
            AssistPhase.WAITING,
            AssistPhase.STANDING,
        }:
            self.pneumatics.request_exhaust("heel-strike timeout")
        elif not control.assist_ready and control.phase != AssistPhase.STANDING:
            self.pneumatics.request_mode(PneumaticMode.IDLE, "waiting for timing history")

        with self.state_lock:
            self.latest_updates[frame.foot] = update
        with self.motor_lock:
            motor_feedback = self.motor_feedback
        pneumatic = self.pneumatics.snapshot()
        self.recorder.record(
            frame=frame,
            update=update,
            control=control,
            target_torque=self.controller.torque(),
            motor_feedback=motor_feedback,
            pneumatic=pneumatic,
            received_ns=received_ns,
            received_mono_ns=received_mono_ns,
        )
        if update.events:
            event_text = "|".join(event.value for event in update.events)
            print(
                f"[{update.foot}] {event_text} -> {control.phase.value}, "
                f"torque={self.controller.torque():+.3f}, pneumatics={pneumatic.mode.value}"
            )

    def _motor_loop(self) -> None:
        assert self.motor is not None
        cmd = MotorCommand(motor_id=self.args.motor_id, mode=1, torque=0.0, speed=0.0,
                           position=0.0, kp=0.0, kd=0.0)
        while not self.stop_event.is_set():
            cmd.torque = self.controller.torque()
            feedback = self.motor.send_recv(cmd)
            with self.motor_lock:
                self.motor_feedback = feedback
            time.sleep(self.args.motor_period)

    def _release_motor_control(self) -> None:
        if self.motor is None:
            return
        release_cmd = MotorCommand(motor_id=self.args.motor_id, mode=self.args.release_motor_mode,
                                   torque=0.0, speed=0.0, position=0.0, kp=0.0, kd=0.0)
        for _ in range(self.args.release_command_count):
            feedback = self.motor.send_recv(release_cmd)
            with self.motor_lock:
                self.motor_feedback = feedback
            time.sleep(self.args.motor_period)

    def _stop_motor_and_readers(self, release: bool) -> None:
        if release:
            self.controller.force_zero()
        self.stop_event.set()
        if self.motor_thread and self.motor_thread.is_alive():
            self.motor_thread.join(timeout=2.0)
        if release:
            self._release_motor_control()
        for reader in self.insole_readers:
            reader.stop()
        if self.motor is not None:
            self.motor.close()

    def snapshot(self):
        with self.state_lock:
            latest_updates = dict(self.latest_updates)
        with self.motor_lock:
            motor_feedback = self.motor_feedback
        return (latest_updates, self.controller.snapshot(), motor_feedback,
                self.controller.torque(), self.pneumatics.snapshot())

    def stop(self) -> None:
        self.pneumatics.begin_shutdown("application stop")
        self._stop_motor_and_readers(release=False)
        self.pneumatics.wait_shutdown()

    def end_control(self) -> None:
        if self.check.closed:
            return
        self.check.sink = None
        self.pneumatics.begin_shutdown("end release")
        self._stop_motor_and_readers(release=True)
        self.pneumatics.wait_shutdown()
        self.check.closed = True

    def start_recording(self) -> None:
        # 鞋垫/控制数据与七台 IMU 数据同时开始记录，文件前缀相同；IMU 由汇集服务写入同一实验目录，
        # 两者的 receive_monotonic_ns 都是树莓派单调钟，epoch_ns 用同一时钟锚点换算。
        self.recorder.start()
        bridge = self.recorder.bridge
        if not bridge.linked:
            return
        try:
            if not bridge.imu_ready():
                raise RuntimeError("七台 IMU 未全部就绪，未开始记录")
            bridge.imu.start_recording(bridge.directory, self.recorder.prefix, bridge.clock.metadata())
            self.imu_recording = True
            bridge.update(imu_file=self.recorder.prefix + "_imu.csv")
        except Exception:
            self.recorder.stop_and_save()
            raise

    def stop_recording_and_save(self):
        result = self.recorder.stop_and_save()
        if self.imu_recording:
            self.imu_recording = False
            bridge = self.recorder.bridge
            try:
                summary = bridge.imu.stop_recording()["recording"] or {}
                bridge.update(imu_rows=summary.get("rows"), imu_error=summary.get("error", ""))
            except Exception as exc:
                bridge.update(imu_error="IMU 记录结束失败：" + str(exc))
        return result
