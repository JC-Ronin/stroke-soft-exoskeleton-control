"""膝踝气动方案。

每个方案模块提供相同接口，主程序只通过接口调用，不关心硬件细节：
    PneumaticController(config)       独占 MotorHAT 与 ADS1115 的 I2C 访问，单独工作线程
    validate(config)                  方案专属配置校验，不合法时抛 ValueError
    record_fields(pneumatic) -> dict  CSV 中气动相关列（列名与旧脚本一致）
    PNEUMATIC_LABELS / SUBTITLE       网页显示文字
    build_panel(metric, config)       在执行器面板中创建气动区域
    update_panel(labels, pneumatic, fmt, ui_text, ui_error)  刷新气动区域（pneumatic 可为 None）
模块导入时只依赖标准库；硬件驱动与 NiceGUI 均在函数内延迟导入。
"""

from __future__ import annotations

import importlib
from enum import Enum

VARIANTS = ("dual_pump", "single_pump")


class PneumaticMode(str, Enum):
    IDLE = "idle"
    EXTENSION = "extension"
    FLEXION = "flexion"
    EXHAUST_STAGE_1 = "exhaust_stage_1"
    EXHAUST_STAGE_2 = "exhaust_stage_2"
    RELEASED = "released"
    ERROR = "error"


def get_variant(name: str):
    if name not in VARIANTS:
        raise ValueError(f"未知气动方案：{name}（可选 {', '.join(VARIANTS)}）")
    return importlib.import_module(f"{__name__}.{name}")
