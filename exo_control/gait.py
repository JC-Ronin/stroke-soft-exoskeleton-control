# -*- coding: utf-8 -*-
"""步态识别与髋关节四阶段助力算法。

FootEvent / FootUpdate / OnlineLowpassFilter / TorqueInterpolator 原样取自 code-010；
AdaptiveFootEventDetector / FourPhaseAssistController 原样取自 code-013 / code-014（两者相同）。
双泵与单泵方案共用这一份算法，气动部分见 exo_control.pneumatics。

控制策略：
    辅助侧着地（HS）→ 伸展增力 → 伸展减力 → 非辅助侧着地（HS）
    非辅助侧着地（HS）→ 屈曲增力 → 屈曲减力 → 辅助侧着地（HS）
增力和减力时序采用最近双侧半周期的平均时长。
新检测到的着地事件优先于尚未完成的减力过程。
"""

from __future__ import annotations

import threading
import time
from collections import deque
from dataclasses import dataclass
from enum import Enum
from typing import Deque, Optional

import numpy as np

try:
    from scipy.signal import butter, sosfilt, sosfilt_zi
except ImportError:
    # 树莓派 rpi5-gpio 环境未装 scipy 时退回滑动平均，与旧脚本行为一致。
    butter = None
    sosfilt = None
    sosfilt_zi = None


PHASE_LABELS = {
    "waiting_for_assist_hs": "等待着地",
    "extension_rise": "伸展增力",
    "extension_fall": "伸展减力",
    "flexion_rise": "屈曲增力",
    "flexion_fall": "屈曲减力",
    "standing": "站立",
}

PHASE_COLORS = {
    "waiting_for_assist_hs": "#64748b",
    "extension_rise": "#22c55e",
    "extension_fall": "#f59e0b",
    "flexion_rise": "#38bdf8",
    "flexion_fall": "#f43f5e",
    "standing": "#eab308",
}

IDLE_PHASES = ("waiting_for_assist_hs", "standing")
ASSIST_PHASES = (
    "extension_rise",
    "extension_fall",
    "flexion_rise",
    "flexion_fall",
)


class FootEvent(str, Enum):
    HS = "HS"
    HO = "HO"
    TO = "TO"


@dataclass
class FootUpdate:
    foot: str
    timestamp: float
    grf: float
    cop_y: float
    heel_sum: float
    toe_sum: float
    filtered_grf: float
    filtered_heel_sum: float
    grf_active: bool
    heel_active: bool
    events: list[FootEvent]


class OnlineLowpassFilter:
    def __init__(self, sample_rate_hz: float, cutoff_hz: float, order: int, fallback_window: int) -> None:
        self.fallback_values: Deque[float] = deque(maxlen=max(2, fallback_window))
        self.sos = None
        self.zi = None
        self.initialized = False
        if butter is not None and sosfilt is not None and sosfilt_zi is not None and sample_rate_hz > 0:
            nyquist = sample_rate_hz * 0.5
            normalized_cutoff = min(max(cutoff_hz / nyquist, 0.001), 0.99)
            self.sos = butter(max(1, order), normalized_cutoff, btype="lowpass", output="sos")
            self.zi = sosfilt_zi(self.sos) * 0.0

    def update(self, value: float) -> float:
        value = float(value)
        if self.sos is not None and self.zi is not None and sosfilt is not None:
            if not self.initialized and sosfilt_zi is not None:
                self.zi = sosfilt_zi(self.sos) * value
                self.initialized = True
            y, self.zi = sosfilt(self.sos, np.array([value], dtype=float), zi=self.zi)
            return float(y[-1])
        self.fallback_values.append(value)
        return float(sum(self.fallback_values) / len(self.fallback_values))


class TorqueInterpolator:
    def __init__(self) -> None:
        self.current_torque = 0.0
        self.start_torque = 0.0
        self.target_torque = 0.0
        self.start_time = time.time()
        self.duration = 0.0
        self.lock = threading.Lock()

    def set_target(self, target_torque: float, duration: float) -> None:
        with self.lock:
            self.current_torque = self._value_unlocked()
            self.start_torque = self.current_torque
            self.target_torque = target_torque
            self.start_time = time.time()
            self.duration = max(duration, 0.0)

    def value(self) -> float:
        with self.lock:
            return self._value_unlocked()

    def _value_unlocked(self) -> float:
        if self.duration <= 0:
            self.current_torque = self.target_torque
            return self.current_torque
        ratio = min(max((time.time() - self.start_time) / self.duration, 0.0), 1.0)
        self.current_torque = self.start_torque + (self.target_torque - self.start_torque) * ratio
        return self.current_torque


class AssistPhase(str, Enum):
    WAITING = "waiting_for_assist_hs"
    EXTENSION_RISE = "extension_rise"
    EXTENSION_FALL = "extension_fall"
    FLEXION_RISE = "flexion_rise"
    FLEXION_FALL = "flexion_fall"
    STANDING = "standing"


@dataclass
class ControlSnapshot:
    phase: AssistPhase
    assist_side: str
    nonassist_side: str
    assist_ready: bool
    standing: bool
    phase_averages: dict[str, Optional[float]]
    expected_hs_side: str
    recovery_count: int
    last_transition_source: str


class AdaptiveFootEventDetector:
    """Low-pass filtering plus adaptive, hysteretic GRF contact detection."""

    def __init__(self, foot: str, config) -> None:
        self.foot = foot
        self.fixed_grf_threshold = float(getattr(config, f"{foot}_grf_threshold"))
        self.fixed_heel_threshold = float(getattr(config, f"{foot}_ho_threshold"))
        self.grf_ratio = float(config.adaptive_grf_ratio)
        self.heel_ratio = float(config.adaptive_heel_ratio)
        self.contact_off_ratio = float(config.contact_off_ratio)
        self.confirm_count = int(config.event_confirm_count)
        self.refractory_seconds = float(config.hs_refractory_seconds)
        self.detection_lag_frames = int(config.detection_lag_frames)
        self.adaptive_enabled = bool(config.adaptive_threshold_enabled)
        window_frames = max(
            int(config.adaptive_min_samples),
            round(float(config.adaptive_window_seconds) * float(config.insole_sample_rate_hz)),
        )
        self.adaptive_min_samples = int(config.adaptive_min_samples)
        self.threshold_update_frames = int(config.threshold_update_frames)
        self.grf_filter = OnlineLowpassFilter(
            config.insole_sample_rate_hz,
            config.lowpass_cutoff_hz,
            config.lowpass_order,
            config.filter_window_frames,
        )
        self.heel_filter = OnlineLowpassFilter(
            config.insole_sample_rate_hz,
            config.lowpass_cutoff_hz,
            config.lowpass_order,
            config.filter_window_frames,
        )
        self.grf_lag: Deque[float] = deque(maxlen=max(1, self.detection_lag_frames))
        self.heel_lag: Deque[float] = deque(maxlen=max(1, self.detection_lag_frames))
        self.grf_window: Deque[float] = deque(maxlen=window_frames)
        self.heel_window: Deque[float] = deque(maxlen=window_frames)
        self.effective_grf_threshold = self.fixed_grf_threshold
        self.effective_heel_threshold = self.fixed_heel_threshold
        self.grf_baseline = 0.0
        self.heel_baseline = 0.0
        self.contact_state: Optional[bool] = None
        self.contact_candidate_count = 0
        self.last_hs_time = float("-inf")
        self.sample_count = 0

    def update(self, frame):
        filtered_grf = self.grf_filter.update(frame.features.grf)
        filtered_heel = self.heel_filter.update(frame.features.heel_sum)
        self.grf_lag.append(filtered_grf)
        self.heel_lag.append(filtered_heel)
        detection_grf = self._lagged(self.grf_lag)
        detection_heel = self._lagged(self.heel_lag)
        timestamp = time.time()
        hs_edge = False

        if np.isfinite(detection_grf) and np.isfinite(detection_heel):
            self.grf_window.append(detection_grf)
            self.heel_window.append(detection_heel)
            self.sample_count += 1
            if self.sample_count % self.threshold_update_frames == 0:
                self._refresh_thresholds()
            hs_edge = self._update_contact(detection_grf, timestamp)

        update = FootUpdate(
            foot=self.foot,
            timestamp=timestamp,
            grf=frame.features.grf,
            cop_y=frame.features.cop_y,
            heel_sum=frame.features.heel_sum,
            toe_sum=frame.features.toe_sum,
            filtered_grf=detection_grf,
            filtered_heel_sum=detection_heel,
            grf_active=bool(self.contact_state),
            heel_active=bool(detection_heel > self.effective_heel_threshold),
            events=[],
        )
        update.effective_grf_threshold = self.effective_grf_threshold
        update.effective_heel_threshold = self.effective_heel_threshold
        update.hs_edge = hs_edge
        update.grf_baseline = self.grf_baseline
        update.last_hs_time = None if not np.isfinite(self.last_hs_time) else self.last_hs_time
        return update

    def _lagged(self, values: Deque[float]) -> float:
        if len(values) < self.detection_lag_frames:
            return float("nan")
        return float(values[0])

    def _refresh_thresholds(self) -> None:
        if not self.adaptive_enabled or len(self.grf_window) < self.adaptive_min_samples:
            return
        grf_values = np.fromiter(self.grf_window, dtype=float)
        heel_values = np.fromiter(self.heel_window, dtype=float)
        self.grf_baseline, grf_peak = np.percentile(grf_values, [5.0, 95.0])
        self.heel_baseline, heel_peak = np.percentile(heel_values, [5.0, 95.0])
        grf_adaptive = self.grf_baseline + self.grf_ratio * max(grf_peak - self.grf_baseline, 0.0)
        heel_adaptive = self.heel_baseline + self.heel_ratio * max(heel_peak - self.heel_baseline, 0.0)
        self.effective_grf_threshold = max(self.fixed_grf_threshold, float(grf_adaptive))
        self.effective_heel_threshold = max(self.fixed_heel_threshold, float(heel_adaptive))

    def _update_contact(self, grf: float, timestamp: float) -> bool:
        if self.contact_state is None:
            self.contact_state = grf > self.effective_grf_threshold
            return False

        off_threshold = self.grf_baseline + self.contact_off_ratio * max(
            self.effective_grf_threshold - self.grf_baseline,
            0.0,
        )
        condition = grf <= off_threshold if self.contact_state else grf > self.effective_grf_threshold
        self.contact_candidate_count = self.contact_candidate_count + 1 if condition else 0
        if self.contact_candidate_count < self.confirm_count:
            return False

        self.contact_candidate_count = 0
        if self.contact_state:
            self.contact_state = False
            return False

        self.contact_state = True
        if timestamp - self.last_hs_time < self.refractory_seconds:
            return False
        self.last_hs_time = timestamp
        return True


class FourPhaseAssistController:
    """Four torque phases anchored by alternating left/right heel strikes."""

    def __init__(self, config) -> None:
        self.assist_side = config.assist_side
        self.nonassist_side = "left" if self.assist_side == "right" else "right"
        self.extension_peak_torque = float(config.extension_peak_torque)
        self.flexion_peak_torque = float(config.flexion_peak_torque)
        self.extension_peak_fraction = float(config.extension_peak_fraction)
        self.flexion_peak_fraction = float(config.flexion_peak_fraction)
        self.default_half_cycle_duration = float(config.default_half_cycle_duration)
        self.min_half_cycle_duration = float(config.min_half_cycle_duration)
        self.max_half_cycle_duration = float(config.max_half_cycle_duration)
        self.default_transition_time = float(config.default_transition_time)
        self.standing_duration = float(config.standing_duration)
        self.phase = AssistPhase.WAITING
        self.phase_start_time: Optional[float] = None
        self.anchor_time: Optional[float] = None
        self.histories: dict[str, Deque[float]] = {
            "extension_half": deque(maxlen=int(config.history_size)),
            "flexion_half": deque(maxlen=int(config.history_size)),
        }
        self.interpolator = TorqueInterpolator()
        self.foot_updates: dict[str, object] = {}
        self.both_grf_active_since: Optional[float] = None
        self.standing = False
        self.recovery_count = 0
        self.last_transition_source = "waiting"
        self.lock = threading.Lock()

    def handle_update(self, update) -> None:
        with self.lock:
            update.events.clear()
            self.foot_updates[update.foot] = update
            now = update.timestamp
            self._update_standing(now)
            if self.standing:
                if self.phase != AssistPhase.STANDING:
                    self._reset_histories()
                    self.phase = AssistPhase.STANDING
                    self.phase_start_time = now
                    self.anchor_time = None
                    self.last_transition_source = "standing"
                    self.interpolator.set_target(0.0, self.default_transition_time)
                return

            if self.phase == AssistPhase.STANDING:
                self.phase = AssistPhase.WAITING
                self.phase_start_time = None
                self.anchor_time = None
                self.last_transition_source = "standing exit"

            if bool(getattr(update, "hs_edge", False)) and self._handle_hs(update.foot, now):
                update.events.append(FootEvent.HS)
                return

            self._update_timed_phase(now)
            self._check_timeout(now)

    def torque(self) -> float:
        return self.interpolator.value()

    def force_zero(self) -> None:
        with self.lock:
            self.phase = AssistPhase.WAITING
            self.phase_start_time = None
            self.anchor_time = None
            self.last_transition_source = "manual zero"
            self.interpolator.set_target(0.0, 0.0)

    def set_assist_side(self, assist_side: str) -> None:
        if assist_side not in {"left", "right"}:
            raise ValueError("assist_side must be 'left' or 'right'")
        with self.lock:
            self.assist_side = assist_side
            self.nonassist_side = "left" if assist_side == "right" else "right"
            self.phase = AssistPhase.WAITING
            self.phase_start_time = None
            self.anchor_time = None
            self.standing = False
            self.both_grf_active_since = None
            self.recovery_count = 0
            self.last_transition_source = "side changed"
            self._reset_histories()
            self.interpolator.set_target(0.0, 0.0)

    def snapshot(self) -> ControlSnapshot:
        with self.lock:
            return ControlSnapshot(
                phase=self.phase,
                assist_side=self.assist_side,
                nonassist_side=self.nonassist_side,
                assist_ready=self.assist_ready(),
                standing=self.standing,
                phase_averages=self.phase_averages(),
                expected_hs_side=self._expected_hs_side(),
                recovery_count=self.recovery_count,
                last_transition_source=self.last_transition_source,
            )

    def assist_ready(self) -> bool:
        return all(len(history) == history.maxlen for history in self.histories.values())

    def phase_averages(self) -> dict[str, Optional[float]]:
        extension_half = self._history_average("extension_half")
        flexion_half = self._history_average("flexion_half")
        return {
            "extension_half": extension_half,
            "flexion_half": flexion_half,
            "extension_rise": None if extension_half is None else extension_half * self.extension_peak_fraction,
            "extension_fall": None if extension_half is None else extension_half * (1.0 - self.extension_peak_fraction),
            "flexion_rise": None if flexion_half is None else flexion_half * self.flexion_peak_fraction,
            "flexion_fall": None if flexion_half is None else flexion_half * (1.0 - self.flexion_peak_fraction),
        }

    def _handle_hs(self, foot: str, now: float) -> bool:
        if self.phase == AssistPhase.WAITING:
            if foot != self.assist_side:
                return False
            self._start_lobe("extension", now, "assist HS")
            return True

        extension_active = self.phase in {AssistPhase.EXTENSION_RISE, AssistPhase.EXTENSION_FALL}
        flexion_active = self.phase in {AssistPhase.FLEXION_RISE, AssistPhase.FLEXION_FALL}
        expected = self.nonassist_side if extension_active else self.assist_side
        if foot == expected:
            if self.anchor_time is not None:
                duration = now - self.anchor_time
                history_key = "extension_half" if extension_active else "flexion_half"
                if self.min_half_cycle_duration <= duration <= self.max_half_cycle_duration:
                    self.histories[history_key].append(duration)
                else:
                    self.recovery_count += 1
            self._start_lobe("flexion" if extension_active else "extension", now, f"{foot} HS")
            return True

        same_lobe_anchor = (extension_active and foot == self.assist_side) or (
            flexion_active and foot == self.nonassist_side
        )
        if same_lobe_anchor and self.anchor_time is not None:
            if now - self.anchor_time >= self.min_half_cycle_duration:
                self.recovery_count += 1
                self._start_lobe("extension" if extension_active else "flexion", now, f"{foot} HS resync")
                return True
        return False

    def _start_lobe(self, lobe: str, now: float, source: str) -> None:
        self.anchor_time = now
        self.phase_start_time = now
        self.last_transition_source = source
        if lobe == "extension":
            self.phase = AssistPhase.EXTENSION_RISE
            peak = self.extension_peak_torque
            duration = self._predicted_half("extension_half") * self.extension_peak_fraction
        else:
            self.phase = AssistPhase.FLEXION_RISE
            peak = self.flexion_peak_torque
            duration = self._predicted_half("flexion_half") * self.flexion_peak_fraction
        if self.assist_ready():
            self.interpolator.set_target(peak, duration)
        else:
            self.interpolator.set_target(0.0, self.default_transition_time)

    def _update_timed_phase(self, now: float) -> None:
        if self.anchor_time is None:
            return
        elapsed = now - self.anchor_time
        if self.phase == AssistPhase.EXTENSION_RISE:
            half = self._predicted_half("extension_half")
            if elapsed >= half * self.extension_peak_fraction:
                self.phase = AssistPhase.EXTENSION_FALL
                self.phase_start_time = now
                self.last_transition_source = "extension timer"
                self.interpolator.set_target(0.0, max(half - elapsed, 0.0))
        elif self.phase == AssistPhase.FLEXION_RISE:
            half = self._predicted_half("flexion_half")
            if elapsed >= half * self.flexion_peak_fraction:
                self.phase = AssistPhase.FLEXION_FALL
                self.phase_start_time = now
                self.last_transition_source = "flexion timer"
                self.interpolator.set_target(0.0, max(half - elapsed, 0.0))

    def _check_timeout(self, now: float) -> None:
        if self.anchor_time is None or now - self.anchor_time <= self.max_half_cycle_duration:
            return
        self.recovery_count += 1
        self.phase = AssistPhase.WAITING
        self.phase_start_time = None
        self.anchor_time = None
        self.last_transition_source = "HS timeout"
        self.interpolator.set_target(0.0, self.default_transition_time)

    def _update_standing(self, now: float) -> None:
        left = self.foot_updates.get("left")
        right = self.foot_updates.get("right")
        both_active = left is not None and right is not None and left.grf_active and right.grf_active
        if both_active:
            if self.both_grf_active_since is None:
                self.both_grf_active_since = now
            self.standing = now - self.both_grf_active_since >= self.standing_duration
        else:
            self.both_grf_active_since = None
            self.standing = False

    def _expected_hs_side(self) -> str:
        if self.phase in {AssistPhase.EXTENSION_RISE, AssistPhase.EXTENSION_FALL}:
            return self.nonassist_side
        return self.assist_side

    def _predicted_half(self, key: str) -> float:
        value = self._history_average(key)
        return self.default_half_cycle_duration if value is None else value

    def _history_average(self, key: str) -> Optional[float]:
        history = self.histories[key]
        return None if not history else sum(history) / len(history)

    def _reset_histories(self) -> None:
        for history in self.histories.values():
            history.clear()
