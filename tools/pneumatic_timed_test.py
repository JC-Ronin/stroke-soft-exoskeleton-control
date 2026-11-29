"""双泵气动定时测试（原 code-014_pneumatic_timed_test.py）。

不使用压力鞋垫和髋关节电机，按固定时长轮流切换“伸展充气 / 屈曲充气”，只验证阀位方向、
切换稳定等待、分关节达压降速和结束时的两位置泄气流程。
直接复用 exo_control.pneumatics.dual_pump 与 configs/dual_pump.json，与正式控制行为一致。

树莓派 5 运行（在仓库根目录）：
    ~/miniconda3/envs/rpi5-gpio/bin/python tools/pneumatic_timed_test.py
常用参数：
    --phase-seconds 8         每个阶段时长（秒）
    --cycles 3                循环次数（一次循环 = 依次执行 --sequence 中的全部阶段）
    --sequence extension,flexion   阶段顺序，可选 extension / flexion / idle
    --ankle-upper 60 --knee-upper 60   临时覆盖降速阈值（kPa），不改配置文件
按 Ctrl+C 可随时提前结束，结束时同样执行完整泄气流程后再释放输出。
每次运行在 logs/pneumatic_test/ 下保存一份 CSV（按 pressure_poll_period 采样，不提交到仓库）。
"""

from __future__ import annotations

import argparse
import csv
import signal
import sys
import time
from datetime import datetime
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(REPO_ROOT))

from exo_control.config import build_config  # noqa: E402
from exo_control.pneumatics import PneumaticMode as Mode  # noqa: E402
from exo_control.pneumatics import dual_pump as m  # noqa: E402

LOG_DIR = REPO_ROOT / "logs" / "pneumatic_test"
JOINT_LABELS = {"ankle": "踝", "knee": "膝"}


def parse_args():
    parser = argparse.ArgumentParser(description="双泵气动逻辑定时测试（不使用鞋垫）")
    parser.add_argument("--phase-seconds", type=float, default=8.0)
    parser.add_argument("--cycles", type=int, default=3)
    parser.add_argument("--sequence", default="extension,flexion")
    parser.add_argument("--ankle-upper", type=float, help="临时覆盖 ankle_pressure_upper_kpa")
    parser.add_argument("--knee-upper", type=float, help="临时覆盖 knee_pressure_upper_kpa")
    parser.add_argument("--print-period", type=float, default=0.5)
    args = parser.parse_args()
    if args.phase_seconds <= 0 or args.cycles <= 0 or args.print_period <= 0:
        parser.error("--phase-seconds、--cycles、--print-period 必须为正数")
    return args


def joint_text(joint: str, state, upper: float, required: int) -> str:
    if state.settling:
        status = "稳定中"
    elif state.stable:
        status = "达压保持"
    else:
        status = f"计数{state.confirm_count}/{required}"
    kpa = "--" if state.pressure_kpa is None else f"{state.pressure_kpa:6.1f}"
    return (f"{JOINT_LABELS[joint]}[{m.BAG_LABELS[state.connected_bag]} 阀{255 if state.valve_on else 0:>3} "
            f"泵{state.pump_speed:>3} {kpa}/{upper:g}kPa {status}]")


def main() -> int:
    args = parse_args()
    names = {"extension": Mode.EXTENSION, "flexion": Mode.FLEXION, "idle": Mode.IDLE}
    try:
        sequence = [names[item.strip()] for item in args.sequence.split(",") if item.strip()]
    except KeyError as exc:
        print(f"未知阶段 {exc}，可选 extension / flexion / idle")
        return 2
    if not sequence:
        print("--sequence 不能为空")
        return 2

    overrides = {"pneumatic_enabled": True}
    if args.ankle_upper is not None:
        overrides["ankle_pressure_upper_kpa"] = args.ankle_upper
    if args.knee_upper is not None:
        overrides["knee_pressure_upper_kpa"] = args.knee_upper
    # 覆盖值同样经过方案参数范围与配置校验。
    config = build_config("dual_pump", overrides)

    print("阀位映射：踝阀 255 →", m.BAG_LABELS[config.ankle_valve_on_bag],
          "；膝阀 255 →", m.BAG_LABELS[config.knee_valve_on_bag])
    for mode in (Mode.EXTENSION, Mode.FLEXION):
        bags = m.MODE_BAGS[mode]
        print(f"  {m.PNEUMATIC_LABELS.get(mode.value, mode.value)}：踝 → {m.BAG_LABELS[bags['ankle']]}，"
              f"膝 → {m.BAG_LABELS[bags['knee']]}")
    print(f"阶段 {args.phase_seconds:g} 秒 × {len(sequence)} 个 × {args.cycles} 次循环；"
          f"降速阈值 踝 {config.ankle_pressure_upper_kpa:g} / 膝 {config.knee_pressure_upper_kpa:g} kPa；"
          f"切换后等待 {config.pressure_settle_seconds:g} 秒；Ctrl+C 提前结束\n")

    stop = {"flag": False}

    def request_stop(*_):
        stop["flag"] = True

    signal.signal(signal.SIGINT, request_stop)
    signal.signal(signal.SIGTERM, request_stop)

    LOG_DIR.mkdir(parents=True, exist_ok=True)
    log_path = LOG_DIR / f"pneumatic_test_{datetime.now():%Y%m%d_%H%M%S}.csv"
    pc = m.PneumaticController(config)
    pc.initialize()
    print("气动硬件已初始化，日志：", log_path)

    fields = ["t_s", "phase_index", "requested_mode", "mode", "phase_elapsed_s"]
    for joint in m.JOINTS:
        fields += [f"{joint}_valve_on", f"{joint}_connected_bag", f"{joint}_pump_speed", f"{joint}_sensor_kpa",
                   f"{joint}_settling", f"{joint}_confirm_count", f"{joint}_stable"]
    t0 = time.monotonic()
    phase_index, phase_started = -1, t0
    next_print = t0
    stable_seen: dict[str, bool] = {}
    phases = [mode for _ in range(args.cycles) for mode in sequence]
    try:
        with log_path.open("w", newline="", encoding="utf-8") as handle:
            writer = csv.DictWriter(handle, fieldnames=fields)
            writer.writeheader()
            while not stop["flag"]:
                now = time.monotonic()
                wanted = int((now - t0) // args.phase_seconds)
                if wanted >= len(phases):
                    break
                if wanted != phase_index:
                    phase_index, phase_started = wanted, t0 + wanted * args.phase_seconds
                    mode = phases[phase_index]
                    pc.request_mode(mode, f"timed test phase {phase_index + 1}")
                    stable_seen = dict.fromkeys(m.JOINTS, False)
                    print(f"\n=== 阶段 {phase_index + 1}/{len(phases)}：{m.PNEUMATIC_LABELS.get(mode.value, mode.value)} ===")

                snap = pc.snapshot()
                if snap.mode == Mode.ERROR:
                    print("气动线程出错：", snap.error)
                    break
                elapsed = now - phase_started
                row = {"t_s": round(now - t0, 3), "phase_index": phase_index + 1,
                       "requested_mode": phases[phase_index].value, "mode": snap.mode.value,
                       "phase_elapsed_s": round(elapsed, 3)}
                for joint, state in snap.joints.items():
                    row.update({f"{joint}_valve_on": int(state.valve_on), f"{joint}_connected_bag": state.connected_bag,
                                f"{joint}_pump_speed": state.pump_speed, f"{joint}_sensor_kpa": state.pressure_kpa,
                                f"{joint}_settling": int(state.settling), f"{joint}_confirm_count": state.confirm_count,
                                f"{joint}_stable": int(state.stable)})
                    # 只认本阶段切换之后的达压（气动线程切换前快照里还是上一阶段的状态）。
                    if state.stable and state.switched_at >= phase_started and not stable_seen[joint]:
                        stable_seen[joint] = True
                        print(f"  >> {JOINT_LABELS[joint]}关节达到 {snap.upper_kpa[joint]:g} kPa，"
                              f"阀切换后 {now - state.switched_at:.2f} 秒降为保持 PWM {state.pump_speed}")
                writer.writerow(row)

                if now >= next_print:
                    next_print = now + args.print_period
                    parts = [joint_text(j, s, snap.upper_kpa[j], snap.pressure_confirm_required)
                             for j, s in snap.joints.items()]
                    print(f"{elapsed:5.1f}s {snap.mode.value:<10} " + "  ".join(parts))
                time.sleep(float(config.pressure_poll_period))
    finally:
        print("\n开始轮流泄气（每次 %g 秒，循环 %d 次），完成后释放全部输出……"
              % (float(config.exhaust_stage_duration), int(config.exhaust_cycles)))
        pc.begin_shutdown("timed test end")
        pc.wait_shutdown()
        print("结束，最终模式：", pc.snapshot().mode.value)
    return 0


if __name__ == "__main__":
    sys.exit(main())
