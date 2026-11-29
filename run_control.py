"""全下肢辅助控制入口：按方案（profile）+ 实验参数启动网页控制台。

用法（树莓派 rpi5-gpio 环境）：
    python run_control.py                                   # 默认方案（双泵全下肢）
    python run_control.py --profile single_pump             # 单泵全下肢（需改接硬件）
    python run_control.py --profile only_gait               # 仅步态采集（鞋垫 + 七台 IMU，不助力）
    python run_control.py --overrides '{"extension_peak_torque": 4.0}'
    python run_control.py --overrides-file params.json
    python run_control.py --list                            # 列出方案与可调参数
通常由电脑端 App 经 runner 启动，不需要手动执行。
启动后在同一局域网浏览器访问 http://lowerlimb.local:8080 。
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

from exo_control import profiles  # noqa: E402
from exo_control.config import build_config  # noqa: E402


def default_profile_id() -> str:
    items = profiles.list_profiles()
    for item in items:
        if item["default"]:
            return item["id"]
    return items[0]["id"]


def parse_args(argv=None):
    parser = argparse.ArgumentParser(description="全下肢辅助控制（方案 + 实验参数）")
    parser.add_argument("--profile", help="方案 ID，见 configs/*.json；缺省为默认方案")
    parser.add_argument("--overrides", help="实验参数 JSON 字符串")
    parser.add_argument("--overrides-file", help="实验参数 JSON 文件")
    parser.add_argument("--host", default="0.0.0.0")
    parser.add_argument("--port", type=int, help="网页端口；缺省使用方案配置")
    parser.add_argument("--list", action="store_true", help="以 JSON 列出全部方案后退出")
    parser.add_argument("--check-config", action="store_true", help="只校验配置并打印合并结果后退出")
    return parser.parse_args(argv)


def load_overrides(args) -> dict:
    overrides = {}
    if args.overrides_file:
        with open(args.overrides_file, "r", encoding="utf-8") as fp:
            overrides.update(json.load(fp))
    if args.overrides:
        overrides.update(json.loads(args.overrides))
    return overrides


def main(argv=None) -> int:
    args = parse_args(argv)
    if args.list:
        return profiles.main()
    profile_id = args.profile or default_profile_id()
    # 启动前先校验一次，参数错误时直接退出而不是等到点击“检查通信”。
    try:
        overrides = load_overrides(args)
        config = build_config(profile_id, overrides)
    except (ValueError, OSError) as exc:  # json.JSONDecodeError 是 ValueError 子类
        print(f"配置错误：{exc}", file=sys.stderr)
        return 2
    print(f"profile={profile_id} ({config.profile_title}) overrides={json.dumps(config.overrides, ensure_ascii=False)}")
    if args.check_config:
        values = {key: value for key, value in vars(config).items()}
        values["motor_id_to_side"] = {str(k): v for k, v in config.motor_id_to_side.items()}
        print(json.dumps(values, ensure_ascii=False, indent=2, sort_keys=True))
        return 0

    from exo_control.recording import SessionBridge
    from exo_control.web_ui import WebRuntime, serve

    bridge = SessionBridge()
    # 仅步态采集由方案 only_gait 决定（runner 已校验方案与实验类型一致）；这里再兜底一次。
    only_gait = config.session_mode == "only-gait" or bridge.mode == "only-gait"

    def config_factory():
        built = build_config(profile_id, overrides)
        if only_gait:
            # 仅步态采集：只读鞋垫并记录（另有七台 IMU），髋电机与膝踝气动完全不动作。
            built.session_mode = "only-gait"
            built.hip_motor_enabled = False
            built.pneumatic_enabled = False
        return built

    config = config_factory()
    runtime = WebRuntime(config_factory, bridge)
    serve(runtime, config, host=args.host, port=args.port)
    return 0


if __name__ == "__main__":
    sys.exit(main())
