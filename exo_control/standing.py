"""实验开始前的 5 秒站立静止采集：作为本次穿戴位置下全下肢运动学的姿态基准。

核对规则（刻意宽松）：只看矢状面对应的 pitch——每个部位 5 秒内 pitch 的变化范围（最大值 − 最小值）不超过阈值即通过；
roll / yaw 仍计算并保存范围、均值、标准差，但不参与判定。阈值可在网页上随时调整。每次尝试都保存到 <实验目录>/standing_calibration/tryNN.*，
通过的那次另存为 <实验编号>_standing_calibration.json / _raw.csv 供后续分析使用。
"""
from __future__ import annotations

import csv
import time

import numpy as np

from .session_common import atomic_json, shanghai

COLUMNS = ["epoch_ns", "receive_monotonic_ns", "segment", "device_id", "roll_deg", "pitch_deg", "yaw_deg",
           "acc_x_g", "acc_y_g", "acc_z_g", "gyro_x_dps", "gyro_y_dps", "gyro_z_dps"]
AXES = ("roll", "pitch", "yaw")
JUDGED_AXIS = AXES.index("pitch")   # 只按矢状面的 pitch 判定
MIN_COVERAGE = 0.8   # 实收样本数至少为名义样本数的 80%


def wrap(deg):
    return (deg + 180.0) % 360.0 - 180.0


def analyze(segments, duration_s, threshold_deg, nominal_rate_hz=100.0):
    """segments: {部位: {"device_id", "samples": [[mono, roll, pitch, yaw, ax, ay, az, gx, gy, gz], ...]}}。"""
    expected = duration_s * nominal_rate_hz
    result, failures = {}, []
    for name, item in segments.items():
        samples = np.asarray(item.get("samples") or [], dtype=float).reshape(-1, 10)
        entry = {"device_id": item.get("device_id", ""), "samples": len(samples)}
        if len(samples) < expected * MIN_COVERAGE:
            entry.update(passed=False, reason=f"数据不足（{len(samples)}/{int(expected)} 帧）")
            failures.append(f"{name} 数据不足")
            result[name] = entry
            continue
        # 角度在 ±180° 处会跳变，先展开再算范围与均值。
        angles = np.degrees(np.unwrap(np.radians(samples[:, 1:4]), axis=0))
        ranges = angles.max(axis=0) - angles.min(axis=0)
        pitch_range = float(ranges[JUDGED_AXIS])
        entry.update(
            range_deg=dict(zip(AXES, np.round(ranges, 3).tolist())),
            mean_deg=dict(zip(AXES, np.round(wrap(angles.mean(axis=0)), 4).tolist())),
            std_deg=dict(zip(AXES, np.round(angles.std(axis=0), 4).tolist())),
            mean_acc_g=np.round(samples[:, 4:7].mean(axis=0), 5).tolist(),
            mean_gyro_dps=np.round(samples[:, 7:10].mean(axis=0), 4).tolist(),
            pitch_range_deg=round(pitch_range, 3),
            passed=pitch_range <= threshold_deg)
        if not entry["passed"]:
            entry["reason"] = f"pitch 变化 {pitch_range:.1f}° > {threshold_deg:g}°"
            failures.append(f"{name} {entry['reason']}")
        result[name] = entry
    return {"passed": not failures and bool(result), "failures": failures, "segments": result}


def capture(client, bridge, duration_s, threshold_deg, cancel, nominal_rate_hz=100.0, labels=None):
    """采集并核对一次；返回结果字典（含 passed / message）。调用方在后台线程执行。"""
    status = client.status(max_age=0)
    if not status:
        raise RuntimeError("IMU 汇集服务未运行，无法采集站立静止数据")
    if status.get("ready_count", 0) < status.get("total", 7):
        raise RuntimeError(f"IMU 未全部就绪（{status.get('ready_count', 0)}/{status.get('total', 7)}），请检查连接")
    bridge.ensure()
    start = time.monotonic_ns()
    if cancel.wait(duration_s):
        raise RuntimeError("站立静止采集已取消")
    end = start + int(duration_s * 1e9)
    time.sleep(0.15)  # 等最后一批 TCP 帧到达汇集服务
    segments = client.window(start, end)
    result = analyze(segments, duration_s, threshold_deg, nominal_rate_hz)
    sid = bridge.session["session_id"]
    folder = bridge.directory / "standing_calibration"
    folder.mkdir(exist_ok=True)
    attempt = 1
    while (folder / f"try{attempt:02d}.json").exists():
        attempt += 1
    clock = bridge.clock
    result.update(session_id=sid, attempt=attempt, duration_s=duration_s, threshold_deg=threshold_deg,
                  criterion="每个部位 pitch 在采集时段内的变化范围（max-min）不超过阈值（roll/yaw 不参与判定）",
                  start_monotonic_ns=start, end_monotonic_ns=end,
                  start_epoch_ns=clock.epoch(start), end_epoch_ns=clock.epoch(end),
                  started_at=shanghai(clock.epoch(start)), device_clock=clock.metadata(),
                  labels=labels or {}, raw_file=f"try{attempt:02d}_raw.csv")
    raw = folder / f"try{attempt:02d}_raw.csv"
    write_raw(raw, segments, clock)
    atomic_json(folder / f"try{attempt:02d}.json", result)
    if result["passed"]:
        final_raw = bridge.directory / f"{sid}_standing_calibration_raw.csv"
        final_raw.write_bytes(raw.read_bytes())
        atomic_json(bridge.directory / f"{sid}_standing_calibration.json",
                    dict(result, raw_file=final_raw.name, source_attempt=f"standing_calibration/try{attempt:02d}.json"))
    bridge.update(standing_passed=result["passed"], standing_attempts=attempt,
                  standing_threshold_deg=threshold_deg)
    return result


def write_raw(path, segments, clock):
    with path.open("w", newline="", encoding="utf-8-sig") as f:
        writer = csv.writer(f)
        writer.writerow(COLUMNS)
        for name, item in segments.items():
            for row in item.get("samples") or []:
                mono = int(row[0])
                writer.writerow([clock.epoch(mono), mono, name, item.get("device_id", ""),
                                 *(round(v, 4) for v in row[1:])])


def summary(result):
    """网页上显示的一行结论。"""
    if result["passed"]:
        worst = max(s.get("pitch_range_deg", 0) for s in result["segments"].values())
        return f"第 {result['attempt']} 次通过（pitch 最大变化 {worst:.1f}° ≤ {result['threshold_deg']:g}°）"
    return f"第 {result['attempt']} 次未通过：" + "；".join(result["failures"][:3])
