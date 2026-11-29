"""控制方案（profile）的读取与实验参数校验。

只依赖标准库：树莓派上的 runner（系统 python3）也会直接导入本模块列出方案、校验参数。
方案文件位于 configs/<id>.json，结构：
    profile  方案元信息（标题、说明、是否默认、硬件改接提示、气动类型、网页端口、
             固定实验类型 session_mode，如仅步态采集为 "only-gait"）
    tunables App 中允许调整的实验参数（键、类型、范围、单位、分组、说明）
    config   该方案专属的配置值，会覆盖 configs/common.json 中的同名项
App 只能修改 tunables 中列出的键，其余配置只能改仓库里的 JSON 文件。

命令行：
    python -m exo_control.profiles          # 以 JSON 输出全部方案摘要
"""

from __future__ import annotations

import json
import math
import sys
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parent.parent
CONFIG_DIR = REPO_ROOT / "configs"
COMMON_FILE = "common.json"
TUNABLE_TYPES = {"bool", "float", "int", "choice"}


def _read_json(path: Path) -> dict:
    with path.open("r", encoding="utf-8") as fp:
        data = json.load(fp)
    if not isinstance(data, dict):
        raise ValueError(f"{path.name} 顶层必须是 JSON 对象")
    return data


def load_common() -> dict:
    data = _read_json(CONFIG_DIR / COMMON_FILE)
    return {key: value for key, value in data.items() if not key.startswith("_")}


def profile_ids() -> list[str]:
    return sorted(path.stem for path in CONFIG_DIR.glob("*.json") if path.name != COMMON_FILE)


def load_profile(profile_id: str) -> dict:
    if not isinstance(profile_id, str) or profile_id not in profile_ids():
        raise ValueError(f"未知的控制方案：{profile_id}")
    data = _read_json(CONFIG_DIR / f"{profile_id}.json")
    meta = data.get("profile")
    if not isinstance(meta, dict) or meta.get("id") != profile_id:
        raise ValueError(f"{profile_id}.json 的 profile.id 必须与文件名一致")
    tunables = data.get("tunables", [])
    for item in tunables:
        if item.get("type") not in TUNABLE_TYPES:
            raise ValueError(f"{profile_id}.json 参数 {item.get('key')} 的类型无效")
    data.setdefault("config", {})
    return data


def _defaults(profile: dict) -> dict:
    merged = load_common()
    merged.update(profile["config"])
    return merged


def list_profiles() -> list[dict]:
    """返回 App 显示所需的方案摘要，参数附带当前默认值。"""
    result = []
    for profile_id in profile_ids():
        profile = load_profile(profile_id)
        defaults = _defaults(profile)
        tunables = []
        for item in profile["tunables"]:
            entry = dict(item)
            entry["default"] = defaults.get(item["key"])
            tunables.append(entry)
        meta = profile["profile"]
        result.append({
            "id": profile_id,
            "title": meta.get("title", profile_id),
            "description": meta.get("description", ""),
            "default": bool(meta.get("default", False)),
            "order": int(meta.get("order", 99)),
            "hardware_warning": meta.get("hardware_warning", ""),
            "pneumatic_variant": meta.get("pneumatic_variant", ""),
            "web_port": int(meta.get("web_port", 8080)),
            "session_mode": meta.get("session_mode", ""),
            "tunables": tunables,
        })
    result.sort(key=lambda item: (item["order"], item["id"]))
    return result


def _check_number(item: dict, value, kind):
    label = item.get("label", item["key"])
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError(f"参数“{label}”必须是数字")
    if kind is int:
        if isinstance(value, float):
            if not value.is_integer():
                raise ValueError(f"参数“{label}”必须是整数")
            value = int(value)
    else:
        value = float(value)
        if not math.isfinite(value):
            raise ValueError(f"参数“{label}”必须是有限数值")
    if "min" in item and value < item["min"]:
        raise ValueError(f"参数“{label}”不能小于 {item['min']}")
    if "max" in item and value > item["max"]:
        raise ValueError(f"参数“{label}”不能大于 {item['max']}")
    return value


def validate_overrides(profile: dict, overrides) -> dict:
    """只接受方案声明的可调参数，并按类型与范围校验；返回规范化后的副本。"""
    if overrides is None:
        return {}
    if not isinstance(overrides, dict):
        raise ValueError("实验参数必须是 JSON 对象")
    tunables = {item["key"]: item for item in profile["tunables"]}
    clean = {}
    for key, value in overrides.items():
        item = tunables.get(key)
        if item is None:
            raise ValueError(f"方案“{profile['profile'].get('title', '')}”不允许调整参数：{key}")
        kind = item["type"]
        label = item.get("label", key)
        if kind == "bool":
            if not isinstance(value, bool):
                raise ValueError(f"参数“{label}”必须是 true 或 false")
            clean[key] = value
        elif kind == "choice":
            choices = [choice[0] if isinstance(choice, list) else choice for choice in item.get("choices", [])]
            if value not in choices:
                raise ValueError(f"参数“{label}”只能取 {', '.join(map(str, choices))}")
            clean[key] = value
        else:
            clean[key] = _check_number(item, value, int if kind == "int" else float)
    return clean


def main() -> int:
    json.dump(list_profiles(), sys.stdout, ensure_ascii=False, indent=2)
    sys.stdout.write("\n")
    return 0


if __name__ == "__main__":
    sys.exit(main())
