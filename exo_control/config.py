"""合并 common.json + 方案配置 + App 实验参数，并执行与原 code-010 / code-014 相同的校验。

只依赖标准库；气动方案专属的校验由 pneumatics.<variant>.validate 完成。
"""

from __future__ import annotations

import importlib
from types import SimpleNamespace

from . import profiles

SIDES = {"left", "right"}


def _validate_common(config: dict) -> None:
    # ---- 原 code-010 load_config 的校验 ----
    if config["assist_side"] not in SIDES:
        raise ValueError("config field 'assist_side' must be 'left' or 'right'")
    side_map = {}
    for key, value in config["motor_id_to_side"].items():
        motor_id = int(key)
        if not 0 <= motor_id <= 14:
            raise ValueError("config field 'motor_id_to_side' IDs must be between 0 and 14")
        if value not in SIDES:
            raise ValueError("config field 'motor_id_to_side' values must be 'left' or 'right'")
        side_map[motor_id] = value
    config["motor_id_to_side"] = side_map
    for key in [
        "history_size", "toe_rows", "heel_rows", "release_command_count", "filter_window_frames",
        "lowpass_order", "detection_lag_frames", "event_confirm_count", "motor_id_scan_attempts",
    ]:
        if int(config[key]) <= 0:
            raise ValueError(f"config field '{key}' must be positive")
    for key in [
        "motor_period", "ui_period", "standing_duration", "default_transition_time",
        "insole_sample_rate_hz", "lowpass_cutoff_hz", "motor_feedback_timeout",
    ]:
        if float(config[key]) <= 0:
            raise ValueError(f"config field '{key}' must be positive")
    if config["toe_rows"] > 16 or config["heel_rows"] > 16:
        raise ValueError("config fields 'toe_rows' and 'heel_rows' must not exceed 16")
    if config["release_motor_mode"] not in {0, 1, 2}:
        raise ValueError("config field 'release_motor_mode' must be 0, 1, or 2")

    # ---- 原 code-014 load_config 中与气动方案无关的校验 ----
    for key in [
        "adaptive_window_seconds", "adaptive_min_samples", "threshold_update_frames",
        "hs_refractory_seconds", "default_half_cycle_duration", "min_half_cycle_duration",
        "max_half_cycle_duration",
    ]:
        if float(config[key]) <= 0:
            raise ValueError(f"config field '{key}' must be positive")
    for key in ["adaptive_grf_ratio", "adaptive_heel_ratio", "contact_off_ratio"]:
        if not 0.0 < float(config[key]) < 1.0:
            raise ValueError(f"config field '{key}' must be between 0 and 1")
    for key in ["extension_peak_fraction", "flexion_peak_fraction"]:
        if not 0.1 <= float(config[key]) <= 0.9:
            raise ValueError(f"config field '{key}' must be between 0.1 and 0.9")
    if config["min_half_cycle_duration"] >= config["max_half_cycle_duration"]:
        raise ValueError("min_half_cycle_duration must be smaller than max_half_cycle_duration")
    for key in ["pump_fast_speed", "pump_hold_speed", "valve_on_speed"]:
        if not 0 <= int(config[key]) <= 255:
            raise ValueError(f"config field '{key}' must be between 0 and 255")
    if int(config["pump_hold_speed"]) > int(config["pump_fast_speed"]):
        raise ValueError("pump_hold_speed must not exceed pump_fast_speed")
    if int(config["pressure_confirm_count"]) <= 0:
        raise ValueError("pressure_confirm_count must be positive")
    if float(config["pressure_poll_period"]) <= 0 or float(config["exhaust_stage_duration"]) <= 0:
        raise ValueError("pressure_poll_period and exhaust_stage_duration must be positive")
    if int(config["exhaust_cycles"]) <= 0:
        raise ValueError("exhaust_cycles must be positive")
    # 禁用髋电机时辅助侧只能来自配置。
    if not isinstance(config["hip_motor_enabled"], bool):
        raise ValueError("hip_motor_enabled must be true or false")
    if not isinstance(config["pneumatic_enabled"], bool):
        raise ValueError("pneumatic_enabled must be true or false")


def build_config(profile_id: str, overrides=None) -> SimpleNamespace:
    profile = profiles.load_profile(profile_id)
    clean = profiles.validate_overrides(profile, overrides)
    merged = profiles.load_common()
    merged.update(profile["config"])
    merged.update(clean)

    meta = profile["profile"]
    variant_name = meta.get("pneumatic_variant", "")
    _validate_common(merged)
    config = SimpleNamespace(**merged)
    config.profile_id = profile_id
    config.profile_title = meta.get("title", profile_id)
    config.pneumatic_variant = variant_name
    config.web_port = int(meta.get("web_port", 8080))
    # 固定实验类型的方案（如仅步态采集 only-gait）；空串表示由 App 的“启用 IMU”决定。
    config.session_mode = meta.get("session_mode", "")
    if config.session_mode == "only-gait" and (config.hip_motor_enabled or config.pneumatic_enabled):
        raise ValueError("仅步态采集方案必须禁用髋电机与膝踝气动")
    config.overrides = clean
    # 气动方案校验不依赖 numpy / 硬件驱动，可在 runner 中提前执行。
    variant = importlib.import_module(f"{__package__}.pneumatics.{variant_name}")
    variant.validate(config)
    return config
