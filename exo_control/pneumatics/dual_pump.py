"""双泵全下肢气动（原 code-014_hospital_2pumps.py）：膝、踝各用一个气泵。

气动硬件（MotorHAT 通道与 ADS1115 通道均可在配置文件中修改）：
    M1：踝关节电磁阀，在踝背屈气囊与踝跖屈气囊之间切换气泵连通
    M2：膝关节电磁阀，在膝屈曲气囊与膝伸展气囊之间切换气泵连通
    M3：踝关节气泵        M4：膝关节气泵
    AIN0：踝关节气泵气压   AIN1：膝关节气泵气压
每个气泵同一时刻只与一个气囊连通，因此气压传感器读数即为当前连通气囊的气压。
电磁阀驱动值 255 时连通哪个气囊由 ankle_valve_on_bag / knee_valve_on_bag 指定，
实测方向相反时只需修改这两项，无需改代码。

气动策略：
    辅助侧着地（HS）→ 膝连通伸展气囊、踝连通跖屈气囊
    非辅助侧着地（HS）→ 膝连通屈曲气囊、踝连通背屈气囊
两个气泵各自先按高速 PWM 运行。电磁阀切换后等待 pressure_settle_seconds 再开始判断该泵连通气囊的气压；
连续达到规定采样次数、且气压超过该关节的降速阈值（kPa）后，该关节气泵切换为较低的保持 PWM 并继续运行。
两个关节互不影响；该阈值不是硬限压保护。
结束泄气：先停止两个气泵，再按停止时的阀位逐个泄气——阀位为 0 的关节先切到 255 保持 exhaust_stage_duration 秒，
再切回 0；另一关节随后同样处理。顺序随阀位变化，不固定。
"""

from __future__ import annotations

import threading
import time
from dataclasses import dataclass, field, replace
from typing import Optional

from . import PneumaticMode

SUBTITLE = "髋电机与膝踝双泵气动辅助"

JOINTS = ("ankle", "knee")
# 泄气前阀位需保持的时间（秒）；停止时若阀位刚切换不足该时间，先等待，保证读取的是稳定阀位。
EXHAUST_VALVE_STEADY_SECONDS = 0.5
# 每个关节电磁阀两侧的气囊；阀驱动值 255 时连通哪一个由配置 <joint>_valve_on_bag 决定。
JOINT_BAGS = {"ankle": ("dorsiflexion", "plantarflexion"), "knee": ("flexion", "extension")}
BAG_LABELS = {
    "dorsiflexion": "踝背屈气囊",
    "plantarflexion": "踝跖屈气囊",
    "flexion": "膝屈曲气囊",
    "extension": "膝伸展气囊",
}
# 各充气模式下每个关节要连通（充气）的气囊，沿用 code-013 的伸展/屈曲分组。
MODE_BAGS = {
    PneumaticMode.EXTENSION: {"ankle": "plantarflexion", "knee": "extension"},
    PneumaticMode.FLEXION: {"ankle": "dorsiflexion", "knee": "flexion"},
}
PNEUMATIC_LABELS = {
    "idle": "待机", "extension": "伸展充气（膝伸·踝跖屈）", "flexion": "屈曲充气（膝屈·踝背屈）",
    "exhaust_stage_1": "泄气第 1 段", "exhaust_stage_2": "泄气第 2 段",
    "released": "已释放", "error": "故障",
}


@dataclass
class JointPneumatics:
    """单个关节的阀、泵与气压状态；控制器内部可变，对外只提供副本。"""

    valve_on: bool = False
    connected_bag: str = ""
    pump_speed: int = 0
    pressure_kpa: Optional[float] = None
    switched_at: float = 0.0
    settling: bool = False
    confirm_count: int = 0
    stable: bool = False
    bag_pressures_kpa: dict[str, Optional[float]] = field(default_factory=dict)


@dataclass
class PneumaticSnapshot:
    initialized: bool
    mode: PneumaticMode
    joints: dict[str, JointPneumatics]
    upper_kpa: dict[str, float]
    pressure_confirm_required: int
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
        self.valves: dict[str, object] = {}
        self.pumps: dict[str, object] = {}
        self.ads = None
        self.ads_bus = None
        self.initialized = False
        self.desired_mode = PneumaticMode.IDLE
        self.mode = PneumaticMode.IDLE
        self.joints = {
            joint: JointPneumatics(
                connected_bag=self._bag_for(joint, False),
                bag_pressures_kpa=dict.fromkeys(JOINT_BAGS[joint]),
            )
            for joint in JOINTS
        }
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
            for joint in JOINTS:
                self.valves[joint] = self.mh.getMotor(int(getattr(self.config, f"{joint}_valve_channel")))
                self.pumps[joint] = self.mh.getMotor(int(getattr(self.config, f"{joint}_pump_channel")))
            self.ads = ads
            self.ads_bus = ads.SMBus(int(self.config.ads1115_i2c_bus))
            self._set_outputs(0, dict.fromkeys(JOINTS, False))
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
            timeout = 2.0 * float(self.config.exhaust_stage_duration) + 3.0
            self.worker.join(timeout=timeout)
        self._close_bus()

    def snapshot(self) -> PneumaticSnapshot:
        with self.lock:
            return PneumaticSnapshot(
                initialized=self.initialized,
                mode=self.mode,
                joints={
                    joint: replace(state, bag_pressures_kpa=dict(state.bag_pressures_kpa))
                    for joint, state in self.joints.items()
                },
                upper_kpa={joint: self._upper_kpa(joint) for joint in JOINTS},
                pressure_confirm_required=int(self.config.pressure_confirm_count),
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
                    if shutting_down:
                        break
                    continue

                if desired != self.mode:
                    self._apply_mode(desired)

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
            pump_speed, valves = 0, dict.fromkeys(JOINTS, False)
        elif mode in MODE_BAGS:
            pump_speed = int(self.config.pump_fast_speed)
            valves = {joint: self._valve_for(joint, bag) for joint, bag in MODE_BAGS[mode].items()}
        else:
            return
        self._set_outputs(pump_speed, valves)
        with self.lock:
            self.mode = mode

    def _read_pressures_and_regulate(self, mode: PneumaticMode) -> None:
        assert self.ads is not None and self.ads_bus is not None
        values = {}
        for joint in JOINTS:
            channel = int(getattr(self.config, f"{joint}_pressure_channel"))
            raw = self.ads.read_raw_from_channel(self.ads_bus, channel)
            values[joint] = float(self.ads.voltage_to_airp(self.ads.raw_to_voltage(raw)))

        now = time.monotonic()
        settle = float(self.config.pressure_settle_seconds)
        required = int(self.config.pressure_confirm_count)
        reached = []
        with self.lock:
            for joint, state in self.joints.items():
                state.pressure_kpa = values[joint]
                state.settling = now - state.switched_at < settle
                if state.settling:
                    continue
                # 阀切换稳定后，该泵的气压读数即为当前连通气囊的气压。
                state.bag_pressures_kpa[state.connected_bag] = values[joint]
                if mode not in MODE_BAGS or state.stable:
                    continue
                state.confirm_count = state.confirm_count + 1 if values[joint] > self._upper_kpa(joint) else 0
                if state.confirm_count >= required:
                    state.stable = True
                    reached.append(joint)
        for joint in reached:
            self._set_pump_speed(joint, int(self.config.pump_hold_speed))

    def _run_exhaust_sequence(self) -> None:
        duration = float(self.config.exhaust_stage_duration)
        # 先停止两个气泵，阀位暂不改变。
        for joint in JOINTS:
            self._set_pump_speed(joint, 0)
        self._wait_valves_steady()
        with self.lock:
            steady = {joint: state.valve_on for joint, state in self.joints.items()}
        # 按停止时的阀位决定顺序：阀位为 0 的关节先泄气，即切到相反位置保持 duration 秒再切回原位；另一关节随后同样处理。
        for stage, joint in enumerate(sorted(JOINTS, key=lambda name: steady[name]), 1):
            self._set_outputs(0, {**steady, joint: not steady[joint]})
            with self.lock:
                self.mode = PneumaticMode.EXHAUST_STAGE_1 if stage == 1 else PneumaticMode.EXHAUST_STAGE_2
            time.sleep(duration)
            self._set_outputs(0, steady)

        self._set_outputs(0, dict.fromkeys(JOINTS, False))
        self._release_all_outputs()
        with self.lock:
            self.mode = PneumaticMode.RELEASED
            if not self.shutdown_requested:
                self.desired_mode = PneumaticMode.IDLE

    def _wait_valves_steady(self) -> None:
        with self.lock:
            last_switch = max(state.switched_at for state in self.joints.values())
        remaining = EXHAUST_VALVE_STEADY_SECONDS - (time.monotonic() - last_switch)
        if remaining > 0:
            time.sleep(remaining)

    def _bag_for(self, joint: str, valve_on: bool) -> str:
        on_bag = getattr(self.config, f"{joint}_valve_on_bag")
        off_bag = next(bag for bag in JOINT_BAGS[joint] if bag != on_bag)
        return on_bag if valve_on else off_bag

    def _valve_for(self, joint: str, bag: str) -> bool:
        return bag == getattr(self.config, f"{joint}_valve_on_bag")

    def _upper_kpa(self, joint: str) -> float:
        return float(getattr(self.config, f"{joint}_pressure_upper_kpa"))

    def _set_outputs(self, pump_speed: int, valves: dict[str, bool]) -> None:
        assert self.mh is not None and len(self.pumps) == len(self.valves) == len(JOINTS)
        valve_speed = int(self.config.valve_on_speed)
        for joint in JOINTS:
            self.valves[joint].setSpeed(valve_speed if valves[joint] else 0)
            self.valves[joint].run(self.mh.FORWARD)
            self.pumps[joint].setSpeed(int(pump_speed))
            self.pumps[joint].run(self.mh.FORWARD)
        # 每次重设阀位都重新开始稳定等待和达压计数。
        now = time.monotonic()
        with self.lock:
            for joint, state in self.joints.items():
                state.valve_on = valves[joint]
                state.connected_bag = self._bag_for(joint, valves[joint])
                state.pump_speed = int(pump_speed)
                state.switched_at = now
                state.settling = True
                state.confirm_count = 0
                state.stable = False

    def _set_pump_speed(self, joint: str, speed: int) -> None:
        assert self.mh is not None
        self.pumps[joint].setSpeed(int(speed))
        self.pumps[joint].run(self.mh.FORWARD)
        with self.lock:
            self.joints[joint].pump_speed = int(speed)

    def _release_all_outputs(self) -> None:
        if self.mh is None:
            return
        for motor in (*self.valves.values(), *self.pumps.values()):
            try:
                motor.setSpeed(0)
                motor.run(self.mh.RELEASE)
            except Exception:
                pass
        with self.lock:
            for joint, state in self.joints.items():
                state.pump_speed = 0
                state.valve_on = False
                state.connected_bag = self._bag_for(joint, False)

    def _handle_worker_error(self, exc: Exception) -> None:
        try:
            self._set_outputs(0, dict.fromkeys(JOINTS, False))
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
    for joint in JOINTS:
        if float(getattr(config, f"{joint}_pressure_upper_kpa")) <= 0:
            raise ValueError(f"{joint}_pressure_upper_kpa must be positive")
        if getattr(config, f"{joint}_valve_on_bag") not in JOINT_BAGS[joint]:
            raise ValueError(f"{joint}_valve_on_bag must be one of {JOINT_BAGS[joint]}")
    if float(config.pressure_settle_seconds) < 0:
        raise ValueError("pressure_settle_seconds must not be negative")
    motor_hat_channels = [int(getattr(config, f"{joint}_{part}_channel")) for joint in JOINTS for part in ("valve", "pump")]
    if len(set(motor_hat_channels)) != 4 or any(channel not in range(1, 5) for channel in motor_hat_channels):
        raise ValueError("ankle/knee valve and pump MotorHAT channels must be distinct values from 1 to 4")
    pressure_channels = [int(getattr(config, f"{joint}_pressure_channel")) for joint in JOINTS]
    if len(set(pressure_channels)) != 2 or any(channel not in range(4) for channel in pressure_channels):
        raise ValueError("ankle/knee pressure channels must be distinct ADS1115 inputs 0-3")


def record_fields(pneumatic: PneumaticSnapshot) -> dict[str, object]:
    row: dict[str, object] = {"pneumatic_mode": pneumatic.mode.value}
    for joint, state in pneumatic.joints.items():
        row.update({
            f"{joint}_valve_on": int(state.valve_on),
            f"{joint}_connected_bag": state.connected_bag,
            f"{joint}_pump_speed": state.pump_speed,
            f"{joint}_sensor_kpa": state.pressure_kpa,
            f"{joint}_settling": int(state.settling),
            f"{joint}_confirm_count": state.confirm_count,
            f"{joint}_pressure_stable": int(state.stable),
            f"{joint}_upper_kpa": pneumatic.upper_kpa[joint],
        })
        for bag, value in state.bag_pressures_kpa.items():
            row[f"{bag}_bag_kpa"] = value
    row["pneumatic_trigger"] = pneumatic.last_trigger
    row["pneumatic_error"] = pneumatic.error
    return row


# ---------------- 网页显示 ----------------

def build_panel(metric, config) -> None:
    from nicegui import ui

    ui.label("膝关节 / 踝关节气动（双泵）").classes("subhead")
    with ui.element("div").classes("metrics two"):
        metric("pneu_mode", "气动模式", extra_class="primary")
        metric("pressure_limit", "降速阈值")
    for joint, name in (("ankle", "踝关节"), ("knee", "膝关节")):
        title = (f"{name} · M{getattr(config, f'{joint}_valve_channel')} 阀 / "
                 f"M{getattr(config, f'{joint}_pump_channel')} 泵 / "
                 f"AIN{getattr(config, f'{joint}_pressure_channel')}")
        ui.label(title).classes("subhead")
        with ui.element("div").classes("metrics three"):
            metric(f"{joint}_route", "当前连通气囊", extra_class="primary")
            metric(f"{joint}_sensor", "泵端气压", extra_class="primary")
            metric(f"{joint}_state", "达压状态", extra_class="primary")
            metric(f"{joint}_pump", "气泵驱动值")
            for bag in JOINT_BAGS[joint]:
                metric(f"{joint}_{bag}", BAG_LABELS[bag])
    with ui.element("div").classes("metrics two"):
        metric("pneu_trigger", "气路触发来源", extra_class="wide")


def update_panel(labels, pneumatic, fmt, ui_text, ui_error) -> None:
    if pneumatic is None:
        for key in ["pneu_mode", "pressure_limit", "pneu_trigger", "pneu_error"]:
            labels[key].text = "--"
        for joint in JOINTS:
            for key in ["route", "pump", "state", "sensor", *JOINT_BAGS[joint]]:
                labels[f"{joint}_{key}"].text = "--"
        return
    labels["pneu_mode"].text = PNEUMATIC_LABELS.get(pneumatic.mode.value, pneumatic.mode.value)
    labels["pressure_limit"].text = (
        f"踝 {fmt(pneumatic.upper_kpa['ankle'], 0)} / 膝 {fmt(pneumatic.upper_kpa['knee'], 0)} kPa"
    )
    for joint, state in pneumatic.joints.items():
        valve_value = 255 if state.valve_on else 0
        labels[f"{joint}_route"].text = f"{BAG_LABELS[state.connected_bag]}（阀 {valve_value}）"
        labels[f"{joint}_pump"].text = f"{state.pump_speed} / 255"
        if pneumatic.mode not in MODE_BAGS:
            labels[f"{joint}_state"].text = "未参与调速"
        elif state.settling:
            labels[f"{joint}_state"].text = "切换稳定中"
        elif state.stable:
            labels[f"{joint}_state"].text = "达压·低速保持"
        else:
            labels[f"{joint}_state"].text = (
                f"快速充气 {state.confirm_count}/{pneumatic.pressure_confirm_required}"
            )
        labels[f"{joint}_sensor"].text = fmt(state.pressure_kpa, 1, " kPa")
        for bag, value in state.bag_pressures_kpa.items():
            labels[f"{joint}_{bag}"].text = fmt(value, 1, " kPa")
    labels["pneu_trigger"].text = ui_text(pneumatic.last_trigger)
    labels["pneu_error"].text = ui_error(pneumatic.error) or "无气动错误"
