"""单泵全下肢气动（原 code-013_full_lower_limb_web_app.py）：一个气泵经两个电磁阀给膝、踝充气。

默认硬件连接（与双泵方案不同，切换方案前必须改接线）：
    M3：唯一气泵   M2：膝关节电磁阀   M1：踝关节电磁阀
    AIN0 / AIN1：两路气压传感器（两路都超过降速阈值才算达压）
电磁阀断电走伸展气路、通电走屈曲气路（extension_/flexion_*_valve_on 可配置）。

气动策略：
    辅助侧着地（HS）→ 伸展充气；非辅助侧着地（HS）→ 屈曲充气
气泵先按高速 PWM 运行，两路气压连续 pressure_confirm_count 次超过降速阈值后切换为保持 PWM。
"""

from __future__ import annotations

import threading
import time
from dataclasses import dataclass
from typing import Optional

from . import PneumaticMode

SUBTITLE = "髋电机与膝踝单泵气动辅助"

PNEUMATIC_LABELS = {
    "idle": "待机", "extension": "伸展充气", "flexion": "屈曲充气",
    "exhaust_stage_1": "泄气第 1 段", "exhaust_stage_2": "泄气第 2 段",
    "released": "已释放", "error": "故障",
}


@dataclass
class PneumaticSnapshot:
    initialized: bool
    mode: PneumaticMode
    pump_speed: int
    knee_valve_on: bool
    ankle_valve_on: bool
    pressures_kpa: tuple[Optional[float], Optional[float]]
    active_pressure_channels: tuple[int, int]
    pressure_threshold_kpa: float
    pressure_confirm_count: int
    pressure_confirm_required: int
    pressure_stable: bool
    last_trigger: str
    error: str


class PneumaticController:
    """Own all MotorHAT and ADS1115 I2C traffic from one worker thread."""

    def __init__(self, config) -> None:
        self.config = config
        self.enabled = bool(config.pneumatic_enabled)
        self.lock = threading.Lock()
        self.wake_event = threading.Event()
        self.worker: Optional[threading.Thread] = None
        self.mh = None
        self.pump = None
        self.knee_valve = None
        self.ankle_valve = None
        self.ads = None
        self.ads_bus = None
        self.initialized = False
        self.desired_mode = PneumaticMode.IDLE
        self.mode = PneumaticMode.IDLE
        self.pump_speed = 0
        self.knee_valve_on = False
        self.ankle_valve_on = False
        self.pressures: list[Optional[float]] = [None, None]
        self.active_pressure_channels = self._pressure_channels()
        self.pressure_confirm_count = 0
        self.pressure_stable = False
        self.last_trigger = "not initialized"
        self.error = ""
        self.shutdown_requested = False

    def initialize(self) -> None:
        if not self.enabled:
            with self.lock:
                self.mode = PneumaticMode.RELEASED
                self.last_trigger = "pneumatics disabled"
            return
        try:
            from ..drivers.Emakefun_MotorHAT import Emakefun_MotorHAT
            from ..drivers import ads1115 as ads

            self.mh = Emakefun_MotorHAT(addr=int(self.config.motor_hat_i2c_address))
            self.pump = self.mh.getMotor(int(self.config.pump_channel))
            self.knee_valve = self.mh.getMotor(int(self.config.knee_valve_channel))
            self.ankle_valve = self.mh.getMotor(int(self.config.ankle_valve_channel))
            self.ads = ads
            self.ads_bus = ads.SMBus(int(self.config.ads1115_i2c_bus))
            self._set_outputs(0, False, False)
            with self.lock:
                self.initialized = True
                self.mode = PneumaticMode.IDLE
                self.last_trigger = "hardware initialized"
            self.worker = threading.Thread(target=self._worker_loop, name="PneumaticLoop", daemon=True)
            self.worker.start()
        except Exception as exc:
            self._release_all_outputs()
            self._close_bus()
            with self.lock:
                self.error = str(exc)
                self.mode = PneumaticMode.ERROR
            raise RuntimeError(f"Pneumatic hardware initialization failed: {exc}") from exc

    def request_mode(self, mode: PneumaticMode, trigger: str) -> None:
        if mode not in {PneumaticMode.IDLE, PneumaticMode.EXTENSION, PneumaticMode.FLEXION}:
            raise ValueError(f"Unsupported pneumatic mode request: {mode}")
        with self.lock:
            if not self.enabled or self.shutdown_requested:
                return
            if self.mode in {PneumaticMode.EXHAUST_STAGE_1, PneumaticMode.EXHAUST_STAGE_2}:
                return
            if self.desired_mode == mode and self.mode == mode:
                return
            self.desired_mode = mode
            self.last_trigger = trigger
        self.wake_event.set()

    def request_exhaust(self, trigger: str) -> None:
        with self.lock:
            if not self.enabled or self.shutdown_requested:
                return
            if self.desired_mode in {PneumaticMode.EXHAUST_STAGE_1, PneumaticMode.EXHAUST_STAGE_2}:
                return
            self.desired_mode = PneumaticMode.EXHAUST_STAGE_1
            self.last_trigger = trigger
        self.wake_event.set()

    def begin_shutdown(self, trigger: str = "end release") -> None:
        with self.lock:
            if not self.enabled or self.shutdown_requested:
                return
            self.shutdown_requested = True
            self.desired_mode = PneumaticMode.EXHAUST_STAGE_1
            self.last_trigger = trigger
        self.wake_event.set()

    def wait_shutdown(self) -> None:
        if self.worker and self.worker.is_alive():
            timeout = 2.0 * float(self.config.exhaust_stage_duration) * int(self.config.exhaust_cycles) + 3.0
            self.worker.join(timeout=timeout)
        self._close_bus()

    def snapshot(self) -> PneumaticSnapshot:
        with self.lock:
            return PneumaticSnapshot(
                initialized=self.initialized,
                mode=self.mode,
                pump_speed=self.pump_speed,
                knee_valve_on=self.knee_valve_on,
                ankle_valve_on=self.ankle_valve_on,
                pressures_kpa=tuple(self.pressures),
                active_pressure_channels=self.active_pressure_channels,
                pressure_threshold_kpa=float(self.config.pressure_upper_kpa),
                pressure_confirm_count=self.pressure_confirm_count,
                pressure_confirm_required=int(self.config.pressure_confirm_count),
                pressure_stable=self.pressure_stable,
                last_trigger=self.last_trigger,
                error=self.error,
            )

    def _worker_loop(self) -> None:
        try:
            while True:
                loop_started = time.monotonic()
                self.wake_event.clear()
                with self.lock:
                    desired = self.desired_mode
                    shutting_down = self.shutdown_requested

                if desired == PneumaticMode.EXHAUST_STAGE_1:
                    self._run_exhaust_sequence()
                    # 手动泄气途中收到结束请求：气囊已泄完，直接退出，不再重复整段泄气。
                    with self.lock:
                        shutting_down = shutting_down or self.shutdown_requested
                    if shutting_down:
                        break
                    continue

                if desired != self.mode:
                    self._apply_mode(desired)

                if desired in {PneumaticMode.EXTENSION, PneumaticMode.FLEXION}:
                    self._read_pressures_and_regulate(desired)

                remaining = max(
                    0.0,
                    float(self.config.pressure_poll_period) - (time.monotonic() - loop_started),
                )
                self.wake_event.wait(remaining)
        except Exception as exc:
            self._handle_worker_error(exc)
        finally:
            self._release_all_outputs()
            self._close_bus()

    def _apply_mode(self, mode: PneumaticMode) -> None:
        if mode == PneumaticMode.IDLE:
            pump_speed, knee_on, ankle_on = 0, False, False
        elif mode == PneumaticMode.EXTENSION:
            pump_speed = int(self.config.pump_fast_speed)
            knee_on = bool(self.config.extension_knee_valve_on)
            ankle_on = bool(self.config.extension_ankle_valve_on)
        elif mode == PneumaticMode.FLEXION:
            pump_speed = int(self.config.pump_fast_speed)
            knee_on = bool(self.config.flexion_knee_valve_on)
            ankle_on = bool(self.config.flexion_ankle_valve_on)
        else:
            return
        self._set_outputs(pump_speed, knee_on, ankle_on)
        with self.lock:
            self.mode = mode
            self.pressure_confirm_count = 0
            self.pressure_stable = False

    def _read_pressures_and_regulate(self, mode: PneumaticMode) -> None:
        assert self.ads is not None and self.ads_bus is not None
        values = []
        for channel in range(2):
            raw = self.ads.read_raw_from_channel(self.ads_bus, channel)
            values.append(float(self.ads.voltage_to_airp(self.ads.raw_to_voltage(raw))))

        channels = self._pressure_channels()
        both_high = all(values[channel] > float(self.config.pressure_upper_kpa) for channel in channels)
        with self.lock:
            self.pressures = values
            self.active_pressure_channels = channels
            self.pressure_confirm_count = self.pressure_confirm_count + 1 if both_high else 0
            reached = self.pressure_confirm_count >= int(self.config.pressure_confirm_count)
            already_stable = self.pressure_stable
            if reached:
                self.pressure_stable = True
        if reached and not already_stable:
            self._set_pump_speed(int(self.config.pump_hold_speed))

    def _run_exhaust_sequence(self) -> None:
        duration = float(self.config.exhaust_stage_duration)
        # 两个泄气阀位轮流各保持 duration 秒，共 exhaust_cycles 次（默认 0.5 秒 × 6 次，每个阀位共 3 秒）。
        for _cycle in range(int(self.config.exhaust_cycles)):
            self._set_outputs(
                0,
                bool(self.config.exhaust_stage_1_knee_valve_on),
                bool(self.config.exhaust_stage_1_ankle_valve_on),
            )
            with self.lock:
                self.mode = PneumaticMode.EXHAUST_STAGE_1
                self.pressure_confirm_count = 0
                self.pressure_stable = False
            time.sleep(duration)

            self._set_outputs(
                0,
                bool(self.config.exhaust_stage_2_knee_valve_on),
                bool(self.config.exhaust_stage_2_ankle_valve_on),
            )
            with self.lock:
                self.mode = PneumaticMode.EXHAUST_STAGE_2
            time.sleep(duration)

        self._set_outputs(0, False, False)
        self._release_all_outputs()
        with self.lock:
            self.mode = PneumaticMode.RELEASED
            if not self.shutdown_requested:
                self.desired_mode = PneumaticMode.IDLE

    def _pressure_channels(self) -> tuple[int, int]:
        return tuple(int(channel) for channel in self.config.pressure_sensor_channels)

    def _set_outputs(self, pump_speed: int, knee_on: bool, ankle_on: bool) -> None:
        assert self.mh is not None and self.pump is not None
        assert self.knee_valve is not None and self.ankle_valve is not None
        self.pump.setSpeed(int(pump_speed))
        self.pump.run(self.mh.FORWARD)
        valve_speed = int(self.config.valve_on_speed)
        self.knee_valve.setSpeed(valve_speed if knee_on else 0)
        self.knee_valve.run(self.mh.FORWARD)
        self.ankle_valve.setSpeed(valve_speed if ankle_on else 0)
        self.ankle_valve.run(self.mh.FORWARD)
        with self.lock:
            self.pump_speed = int(pump_speed)
            self.knee_valve_on = knee_on
            self.ankle_valve_on = ankle_on

    def _set_pump_speed(self, speed: int) -> None:
        assert self.mh is not None and self.pump is not None
        self.pump.setSpeed(int(speed))
        self.pump.run(self.mh.FORWARD)
        with self.lock:
            self.pump_speed = int(speed)

    def _release_all_outputs(self) -> None:
        if self.mh is None:
            return
        for motor in (self.pump, self.knee_valve, self.ankle_valve):
            if motor is None:
                continue
            try:
                motor.setSpeed(0)
                motor.run(self.mh.RELEASE)
            except Exception:
                pass
        with self.lock:
            self.pump_speed = 0
            self.knee_valve_on = False
            self.ankle_valve_on = False

    def _handle_worker_error(self, exc: Exception) -> None:
        try:
            self._set_outputs(0, False, False)
        except Exception:
            pass
        with self.lock:
            self.error = str(exc)
            self.mode = PneumaticMode.ERROR
            self.desired_mode = PneumaticMode.ERROR

    def _close_bus(self) -> None:
        bus, self.ads_bus = self.ads_bus, None
        if bus is not None:
            try:
                bus.close()
            except Exception:
                pass


def validate(config) -> None:
    if float(config.pressure_upper_kpa) <= 0:
        raise ValueError("pressure_upper_kpa must be positive")
    motor_hat_channels = [int(config.pump_channel), int(config.knee_valve_channel), int(config.ankle_valve_channel)]
    if len(set(motor_hat_channels)) != 3 or any(channel not in range(1, 5) for channel in motor_hat_channels):
        raise ValueError("pump/knee/ankle MotorHAT channels must be distinct values from 1 to 4")
    pressure_channels = [int(channel) for channel in config.pressure_sensor_channels]
    if len(pressure_channels) != 2 or set(pressure_channels) != {0, 1}:
        raise ValueError("pressure_sensor_channels must map once each to connected ADS1115 AIN0/AIN1")


def record_fields(pneumatic: PneumaticSnapshot) -> dict[str, object]:
    active_pressures = [
        pneumatic.pressures_kpa[channel] for channel in pneumatic.active_pressure_channels
    ]
    active_pressure_min = (
        min(active_pressures) if all(value is not None for value in active_pressures) else ""
    )
    return {
        "pneumatic_mode": pneumatic.mode.value,
        "pump_speed": pneumatic.pump_speed,
        "knee_valve_on": int(pneumatic.knee_valve_on),
        "ankle_valve_on": int(pneumatic.ankle_valve_on),
        "pressure_sensor_ain0_kpa": pneumatic.pressures_kpa[0],
        "pressure_sensor_ain1_kpa": pneumatic.pressures_kpa[1],
        "active_pressure_channels": "+".join(str(value) for value in pneumatic.active_pressure_channels),
        "active_pressure_min_kpa": active_pressure_min,
        "pressure_threshold_kpa": pneumatic.pressure_threshold_kpa,
        "pressure_confirm_count": pneumatic.pressure_confirm_count,
        "pressure_stable": int(pneumatic.pressure_stable),
        "pneumatic_trigger": pneumatic.last_trigger,
        "pneumatic_error": pneumatic.error,
    }


# ---------------- 网页显示 ----------------

def build_panel(metric, config) -> None:
    from nicegui import ui

    ui.label(f"膝 / 踝气动（单泵 · M{config.pump_channel} 泵）").classes("subhead")
    with ui.element("div").classes("metrics three"):
        metric("pneu_mode", "气动模式", extra_class="primary")
        metric("pressure_stable", "达压状态", extra_class="primary")
        metric("pump_speed", "气泵驱动")
    ui.label("气路与气压").classes("subhead")
    with ui.element("div").classes("metrics four"):
        metric("knee_route", f"膝气路（M{config.knee_valve_channel}）", extra_class="primary")
        metric("ankle_route", f"踝气路（M{config.ankle_valve_channel}）", extra_class="primary")
        metric("pressure_ain0", "气压 AIN0", extra_class="primary")
        metric("pressure_ain1", "气压 AIN1", extra_class="primary")


def update_panel(labels, pneumatic, fmt, ui_text, ui_error) -> None:
    if pneumatic is None:
        for key in [
            "pneu_mode", "pump_speed", "knee_route", "ankle_route", "pressure_ain0",
            "pressure_ain1", "pressure_stable", "pneu_error",
        ]:
            labels[key].text = "--"
        return
    labels["pneu_mode"].text = PNEUMATIC_LABELS.get(pneumatic.mode.value, pneumatic.mode.value)
    labels["pump_speed"].text = f"{pneumatic.pump_speed} / 255"
    labels["knee_route"].text = "屈曲（通电）" if pneumatic.knee_valve_on else "伸展（断电）"
    labels["ankle_route"].text = "屈曲（通电）" if pneumatic.ankle_valve_on else "伸展（断电）"
    labels["pressure_ain0"].text = fmt(pneumatic.pressures_kpa[0], 1, " kPa")
    labels["pressure_ain1"].text = fmt(pneumatic.pressures_kpa[1], 1, " kPa")
    if pneumatic.mode in {PneumaticMode.EXTENSION, PneumaticMode.FLEXION}:
        labels["pressure_stable"].text = (
            "达压·低速保持" if pneumatic.pressure_stable else
            f"快速充气 {pneumatic.pressure_confirm_count}/{pneumatic.pressure_confirm_required}"
        )
    else:
        labels["pressure_stable"].text = "未参与调速"
    labels["pneu_error"].text = ui_error(pneumatic.error) or "无"
