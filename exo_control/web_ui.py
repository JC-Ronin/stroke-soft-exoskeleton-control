"""网页控制台：WebRuntime（检查 / 开始 / 归零 / 泄气 / 结束的工作线程）与 NiceGUI 页面。

页面按客户端各自构建（每个浏览器标签页有独立的标签与定时器），控制状态只在 WebRuntime 中保存一份。
气动方案相关的面板由 pneumatics.<variant>.build_panel / update_panel 提供。
"""

from __future__ import annotations

import threading
import time
from typing import Callable, Optional

from .gait import ASSIST_PHASES, IDLE_PHASES, PHASE_COLORS, PHASE_LABELS
from .pneumatics import PneumaticMode, get_variant


class WebRuntime:
    def __init__(self, config_factory: Callable, bridge) -> None:
        self.config_factory = config_factory
        self.bridge = bridge
        self.lock = threading.Lock()
        self.app = None
        self.worker: Optional[threading.Thread] = None
        self.busy = False
        self.running = False
        self.status = "Idle"
        self.error = ""
        self.last_saved = ""
        self.last_action_time = time.time()
        self.cancel = threading.Event()

    def communication_status(self):
        app = self.app
        if app is None:
            return {name: {"ready": False, "age": None, "error": "未检查"} for name in ("left", "right", "motor")}
        return app.check.snapshot()

    def can_start(self):
        return bool(not self.busy and not self.running and self.app and self.app.check.ready()
                    and self.bridge.imu_ready() and not self.bridge.state.get("ended"))

    def check_communications(self):
        if self.running or self.busy or self.bridge.state.get("ended"):
            return
        self.cancel.clear()

        def task():
            from .application import Application

            if self.app:
                self.app.check.close()
            app = Application(self.config_factory(), self.bridge)
            self.app = app
            self._set_status("Checking")
            self.bridge.update(control_state="checking")
            app.check.start()
            if self.cancel.is_set():
                app.check.close()
                self.bridge.end_without_recording("cancelled_check")
                self.bridge.update(control_state="released")
                self._set_status("Released")
                return
            self._set_status("Ready to start")
            self.bridge.update(control_state="ready")

        self.run_in_worker(task)

    def _set_status(self, status: str, error: str = "") -> None:
        with self.lock:
            self.status = status
            self.error = error
            self.last_action_time = time.time()

    def run_in_worker(self, target) -> None:
        with self.lock:
            if self.busy:
                return
            self.busy = True

        def wrapped() -> None:
            try:
                target()
            except Exception as exc:
                self._set_status("Error", str(exc))
                self.bridge.update(control_state="error", error=str(exc))
            finally:
                with self.lock:
                    self.busy = False

        self.worker = threading.Thread(target=wrapped, daemon=True)
        self.worker.start()

    def start_control(self) -> None:
        if not self.can_start():
            self._set_status("Ready to start", "通信检查或 IMU 联动尚未就绪，请先检查")
            return
        self.cancel.clear()

        def task() -> None:
            app = self.app
            self._set_status("Starting")
            try:
                if not app or not app.check.ready():
                    raise RuntimeError("通信检查失效，请重新检查")
                # 先等电脑实际启动记录并确认，再开启设备控制。普通模式自动记录鞋垫。
                self.bridge.await_imu_start(self.cancel)
                if self.cancel.is_set() or not app.check.ready():
                    raise RuntimeError("启动已取消或通信检查失效")
                app.start_recording()
                app.start_hardware()
                if self.cancel.is_set():
                    raise RuntimeError("启动已取消")
            except Exception:
                if app:
                    try:
                        if app.check.claimed:
                            app.end_control()
                        else:
                            app.check.close()
                    finally:
                        if app.recorder.is_recording():
                            app.stop_recording_and_save()
                self.bridge.end_without_recording("control_start_failed")
                raise
            with self.lock:
                self.app = app
                self.running = True
                self.status = "Running"
            self.bridge.update(control_state="running", control_started_epoch_ns=self.bridge.clock.epoch())

        self.run_in_worker(task)

    def zero_torque(self) -> None:
        if not self.running:
            return
        with self.lock:
            app = self.app
        if app is not None:
            app.controller.force_zero()
            self._set_status("Zero torque")

    def exhaust_airbags(self) -> None:
        if not self.running:
            return
        with self.lock:
            app = self.app
        if app is None:
            self._set_status("Idle", "Start control before exhausting airbags.")
            return
        app.controller.force_zero()
        app.pneumatics.request_exhaust("manual exhaust")
        self._set_status("Exhausting")

    def end_control(self) -> None:
        self.cancel.set()
        if self.busy:
            if self.app and not self.app.check.claimed:
                self.app.check.halt.set()
            return  # 启动/检查工作线程看见取消后自行清理，不并行操作串口

        def task() -> None:
            with self.lock:
                app = self.app
                if app is None:
                    self.running = False
                    self.status = "Released"
                    self.bridge.end_without_recording("released_before_control")
                    self.bridge.update(control_state="released")
                    return
                self.status = "Releasing"
            # 先执行硬件释放，不让文件落盘等待延迟零力矩/泄气。
            try:
                if app.check.claimed:
                    app.end_control()
                else:
                    app.check.close()
            finally:
                if app.recorder.is_recording():
                    paths = app.stop_recording_and_save()
                    self.last_saved = f"{paths[2]} 帧 | {paths[0]}"
                else:
                    self.bridge.end_without_recording("web_end_control")
            with self.lock:
                self.app = None
                self.running = False
                self.status = "Released"
            self.bridge.update(control_state="released", control_stopped_epoch_ns=self.bridge.clock.epoch())

        self.run_in_worker(task)

    def shutdown(self):
        self.end_control()
        if self.worker and self.worker is not threading.current_thread():
            self.worker.join(25)

    def snapshot(self):
        with self.lock:
            app = self.app
            status = self.status
            error = self.error
            last_saved = self.last_saved
            busy = self.busy
            running = self.running
        if app is None:
            return None, None, None, 0.0, None, status, error, last_saved, busy, running
        try:
            updates, control, feedback, torque, pneumatic = app.snapshot()
            if status == "Exhausting" and pneumatic.mode in {PneumaticMode.IDLE, PneumaticMode.RELEASED}:
                self._set_status("Running")
                status = "Running"
            return updates, control, feedback, torque, pneumatic, status, error, last_saved, busy, running
        except Exception as exc:
            self._set_status("Error", str(exc))
            return None, None, None, 0.0, None, "Error", str(exc), last_saved, busy, running


# ---------------- 界面文字 ----------------
# 只转换界面显示，控制状态字符串及 CSV 字段保持原样。
UI_TEXT = {
    "Checking": "正在检查通信（电机零力矩）", "Ready to start": "等待通信就绪",
    "Idle": "待机", "Starting": "启动中", "Running": "运行中",
    "Error": "故障", "Zero torque": "髋力矩归零", "Exhausting": "正在泄气",
    "Recording": "记录中", "Saved": "已保存", "Releasing": "正在释放",
    "Released": "已释放", "left": "左侧", "right": "右侧",
    "waiting": "等待辅助侧着地", "standing": "持续站立",
    "standing exit": "结束站立", "manual zero": "手动归零",
    "side changed": "辅助侧已识别", "assist HS": "辅助侧着地",
    "extension timer": "伸展半步计时", "flexion timer": "屈曲半步计时",
    "HS timeout": "等待着地超时", "not initialized": "尚未初始化",
    "pneumatics disabled": "气动未启用", "hardware initialized": "硬件已初始化",
    "standing detected": "检测到站立", "heel-strike timeout": "等待着地超时",
    "waiting for timing history": "等待时序学习", "application stop": "程序停止",
    "end release": "结束并释放", "manual exhaust": "手动泄气",
    "Start control before exhausting airbags.": "请先开始控制，再执行气囊泄气。",
    "Start control before recording.": "请先开始控制，再开始记录。",
    "No active controller.": "当前控制尚未启动。",
    "No recorded rows to save.": "没有可保存的记录数据。",
    "HS": "着地（HS）", "HO": "足跟抬起", "TO": "足尖离地",
}
for _side, _name in (("left", "左脚"), ("right", "右脚")):
    UI_TEXT.update({
        f"{_side} HS": f"{_name}着地",
        f"{_side} HS resync": f"{_name}着地重新同步",
        f"{_side} assist HS": f"{_name}着地（辅助侧）",
        f"{_side} opposite HS": f"{_name}着地（非辅助侧）",
    })

STATUS_TONES = {
    "Running": "ok", "Ready to start": "info", "Checking": "busy", "Starting": "busy",
    "Releasing": "busy", "Exhausting": "busy", "Zero torque": "warn", "Error": "bad",
}


def ui_text(value: str) -> str:
    return UI_TEXT.get(value, value)


def ui_error(message: str) -> str:
    if not message:
        return ""
    if message in UI_TEXT:
        return UI_TEXT[message]
    # 未知异常保留原始诊断细节，避免翻译掩盖设备路径或错误码。
    return "异常：" + message


def fmt(value, digits: int = 2, unit: str = "") -> str:
    if value is None:
        return "--"
    try:
        return f"{float(value):.{digits}f}{unit}"
    except (TypeError, ValueError):
        return "--"


CSS = """
:root { --bg:#0b1118; --panel:#111a24; --panel-2:#0d151e; --line:rgba(148,163,184,.14);
        --text:#e8eef5; --muted:#8a9bb0; --ok:#34d399; --info:#60a5fa; --warn:#fbbf24; --bad:#f87171; }
html, body, #q-app { width:100%; height:100%; margin:0; overflow:hidden; }
body { background:var(--bg); color:var(--text); font-family:"Inter","PingFang SC","Microsoft YaHei",system-ui,sans-serif; }
.nicegui-content { width:100%; height:100%; padding:0; }
.page { box-sizing:border-box; width:100%; height:100dvh; padding:12px 16px 14px; gap:10px; overflow:hidden;
  background: radial-gradient(1200px 500px at 10% -10%, rgba(52,211,153,.08), transparent 60%),
              radial-gradient(900px 420px at 95% -5%, rgba(96,165,250,.10), transparent 60%), var(--bg); }
.topbar { box-sizing:border-box; width:100%; align-items:center; justify-content:space-between; gap:14px; flex:0 0 auto;
  padding:10px 14px; border-radius:14px; background:linear-gradient(180deg, rgba(17,26,36,.92), rgba(13,21,30,.92));
  border:1px solid var(--line); box-shadow:0 10px 30px rgba(0,0,0,.25); }
.brand { gap:2px; }
.brand-title { font-size:19px; font-weight:800; letter-spacing:.5px; color:#f8fafc; line-height:1.1; }
.brand-subtitle { color:var(--muted); font-size:12px; line-height:1.2; }
.badge { display:inline-flex; align-items:center; gap:6px; padding:3px 10px; border-radius:999px; font-size:12px; font-weight:700;
  background:rgba(96,165,250,.12); color:#bfdbfe; border:1px solid rgba(96,165,250,.28); }
.status-pill { padding:5px 12px; border-radius:999px; font-size:13px; font-weight:800; border:1px solid var(--line);
  background:rgba(148,163,184,.10); color:#cbd5e1; white-space:nowrap; }
.status-pill.ok { background:rgba(52,211,153,.15); color:var(--ok); border-color:rgba(52,211,153,.35); }
.status-pill.info { background:rgba(96,165,250,.14); color:var(--info); border-color:rgba(96,165,250,.35); }
.status-pill.busy { background:rgba(251,191,36,.14); color:var(--warn); border-color:rgba(251,191,36,.35); }
.status-pill.warn { background:rgba(251,191,36,.14); color:var(--warn); border-color:rgba(251,191,36,.35); }
.status-pill.bad { background:rgba(248,113,113,.15); color:var(--bad); border-color:rgba(248,113,113,.4); }
.button-row { gap:8px; flex-wrap:nowrap; justify-content:flex-end; }
.control-btn { min-height:36px; border-radius:10px; font-weight:800; font-size:12.5px; padding:4px 14px; white-space:nowrap;
  letter-spacing:.3px; box-shadow:0 4px 14px rgba(0,0,0,.25); text-transform:none; }
.infobar { width:100%; gap:8px; align-items:center; flex-wrap:wrap; flex:0 0 auto; }
.comm { font-size:12px; padding:4px 10px; border-radius:8px; background:rgba(148,163,184,.08); border:1px solid var(--line); color:#cbd5e1; }
.comm.ok { background:rgba(52,211,153,.10); border-color:rgba(52,211,153,.30); color:#a7f3d0; }
.comm.off { color:var(--muted); }
.hint { font-size:12px; color:var(--muted); }
.params { font-size:12px; color:#cbd5e1; padding:4px 10px; border-radius:8px; background:rgba(96,165,250,.07); border:1px dashed rgba(96,165,250,.28); }
.grid-main { width:100%; min-height:0; display:grid; grid-template-columns:.86fr .86fr 1.02fr 1.42fr; gap:10px; align-items:stretch; flex:1 1 0; overflow:hidden; }
.panel { box-sizing:border-box; width:100%; height:100%; min-width:0; min-height:0; display:flex; flex-direction:column; gap:0;
  background:linear-gradient(180deg, var(--panel), var(--panel-2)); border:1px solid var(--line); border-radius:14px;
  box-shadow:0 14px 36px rgba(0,0,0,.28); overflow:hidden; }
.q-card.panel { padding:12px !important; }
.panel-title { width:100%; align-items:center; gap:8px; margin-bottom:10px; flex:0 0 auto; }
.title-dot { width:9px; height:9px; border-radius:50%; background:var(--accent); box-shadow:0 0 10px var(--accent); }
.title-text { font-size:14px; font-weight:800; color:#f8fafc; white-space:nowrap; }
.title-line { height:1px; flex:1; background:linear-gradient(90deg, color-mix(in srgb, var(--accent) 45%, transparent), transparent); }
.panel-body { width:100%; min-height:0; display:grid; gap:8px; flex:1 1 0; }
.insole-body { grid-template-rows:2fr 1.6fr 1fr .9fr; }
.gait-body { grid-template-rows:1fr auto 2.2fr 1.4fr; }
.actuator-body { display:flex; flex-direction:column; gap:6px; overflow-y:auto; padding-right:2px; }
.actuator-body > * { flex:0 0 auto; }
.actuator-body .metrics { gap:6px; }
.actuator-body .metric { min-height:40px; height:auto; padding:5px 8px; }
.actuator-body .metric.primary { min-height:44px; }
.actuator-body .metric-key { font-size:11px; }
.actuator-body .metric-value { font-size:14px; }
.actuator-body .metric.primary .metric-value { font-size:17px; }
.subhead { color:var(--accent); font-size:11.5px; font-weight:800; letter-spacing:.4px; margin-top:4px; }
.metrics { display:grid; width:100%; min-height:0; gap:8px; }
.metrics.two { grid-template-columns:repeat(2, minmax(0, 1fr)); }
.metrics.three { grid-template-columns:repeat(3, minmax(0, 1fr)); }
.metric { box-sizing:border-box; min-width:0; min-height:0; height:100%; justify-content:center; gap:3px; padding:8px 10px;
  border-radius:10px; background:rgba(255,255,255,.025); border:1px solid rgba(148,163,184,.10); }
.metric.primary { background:rgba(255,255,255,.04); border-color:color-mix(in srgb, var(--accent) 28%, transparent); }
.metric.primary .metric-value { font-size:clamp(17px, 1.3vw, 23px); }
.metric.hero { align-items:center; text-align:center;
  background:linear-gradient(180deg, color-mix(in srgb, var(--accent) 16%, transparent), color-mix(in srgb, var(--accent) 5%, transparent));
  border-color:color-mix(in srgb, var(--accent) 40%, transparent); }
.metric.hero .metric-value { color:var(--accent); font-size:clamp(19px, 1.55vw, 27px); }
.metric.wide { grid-column:1 / -1; }
.metric-key { color:var(--muted); font-size:clamp(11px, .72vw, 13px); line-height:1.15; }
.metric-value { max-width:100%; color:#f8fafc; font-size:clamp(14px, .95vw, 18px); line-height:1.15; font-weight:800;
  overflow-wrap:anywhere; font-variant-numeric:tabular-nums; }
.chip-row { min-height:0; align-content:center; flex-wrap:wrap; gap:6px; }
.phase-chip-stack { min-height:0; justify-content:center; gap:6px; }
.phase-chip-row { width:100%; min-height:0; align-items:center; flex-wrap:wrap; gap:6px; }
.phase-chip-row .chip { flex:0 0 auto; }
.chip { border:1px solid rgba(148,163,184,.20); border-radius:999px; padding:5px 10px; font-size:clamp(10px, .62vw, 12px);
  line-height:1; font-weight:800; transition:all .2s ease; }
.actuator-body::-webkit-scrollbar { width:6px; }
.actuator-body::-webkit-scrollbar-thumb { background:rgba(148,163,184,.25); border-radius:3px; }
@media (max-height:720px) {
  .page { padding-top:8px; padding-bottom:8px; gap:7px; }
  .topbar { padding:6px 10px; }
  .brand-subtitle, .hint { display:none; }
  .panel-body, .metrics { gap:5px; }
  .q-card.panel { padding:8px !important; }
  .panel-title { margin-bottom:6px; }
  .metric { padding:5px 7px; }
}
@media (max-width:1450px) {
  .brand-subtitle { display:none; }
  .control-btn { padding-inline:9px; font-size:11.5px; }
  .grid-main { gap:7px; }
  .q-card.panel { padding:9px !important; }
}
"""


def _describe_overrides(config) -> str:
    profile = None
    try:
        from .profiles import load_profile
        profile = load_profile(config.profile_id)
    except Exception:
        pass
    if not profile or not config.overrides:
        return "实验参数：全部使用方案默认值"
    labels = {item["key"]: item for item in profile["tunables"]}
    parts = []
    for key, value in config.overrides.items():
        item = labels.get(key, {})
        if isinstance(value, bool):
            value = "是" if value else "否"
        elif item.get("type") == "choice":
            value = dict((c[0], c[1]) for c in item.get("choices", []) if isinstance(c, list)).get(value, value)
        parts.append(f"{item.get('label', key)} = {value}{item.get('unit', '') if isinstance(value, (int, float)) else ''}")
    return "实验参数：" + "；".join(parts)


def build_page(runtime: WebRuntime, config) -> None:
    """为一个浏览器客户端构建页面；所有标签都只属于该客户端。"""
    from nicegui import ui

    variant = get_variant(config.pneumatic_variant)
    bridge = runtime.bridge
    labels: dict = {}
    phase_chips: dict = {}
    status_chips: dict = {}

    def metric(key: str, name: str, initial: str = "--", extra_class: str = "") -> None:
        with ui.column().classes(f"metric {extra_class}".strip()):
            ui.label(name).classes("metric-key")
            labels[key] = ui.label(initial).classes("metric-value")

    def card(title: str, accent: str):
        c = ui.card().classes("panel")
        c.style(f"--accent:{accent};")
        with c:
            with ui.row().classes("panel-title"):
                ui.element("div").classes("title-dot")
                ui.label(title).classes("title-text")
                ui.element("div").classes("title-line")
        return c

    def set_chip(chip, active: bool, color: str) -> None:
        bg = color if active else "rgba(148, 163, 184, .10)"
        fg = "#0b1118" if active else "#cbd5e1"
        glow = f"box-shadow:0 0 12px {color}66;" if active else ""
        chip.style(f"background:{bg}; color:{fg}; border-color:{bg};{glow}")

    def insole_card(foot: str, title: str, accent: str) -> None:
        with card(title, accent):
            with ui.element("div").classes("panel-body insole-body"):
                with ui.element("div").classes("metrics two"):
                    metric(f"{foot}_grf", "总压力（原始）", extra_class="primary")
                    metric(f"{foot}_heel", "足跟压力", extra_class="primary")
                    metric(f"{foot}_cop", "压力中心（纵向）", extra_class="primary")
                    metric(f"{foot}_toe", "脚趾压力", extra_class="primary")
                with ui.element("div").classes("metrics two"):
                    metric(f"{foot}_fgrf", "总压力（滤波）")
                    metric(f"{foot}_gthr", "自适应接触阈值")
                    metric(f"{foot}_fheel", "足跟压力（滤波）")
                    metric(f"{foot}_hthr", "自适应足跟阈值")
                with ui.element("div").classes("metrics two"):
                    metric(f"{foot}_grf_state", "全足接触")
                    metric(f"{foot}_heel_state", "足跟接触")
                metric(f"{foot}_event", "最近着地事件", extra_class="hero")

    ui.dark_mode().enable()
    ui.add_css(CSS)

    with ui.column().classes("page"):
        with ui.row().classes("topbar"):
            with ui.row().classes("items-center gap-4"):
                with ui.column().classes("brand"):
                    ui.label("全下肢辅助控制台").classes("brand-title")
                    ui.label(f"树莓派 5 · {variant.SUBTITLE}").classes("brand-subtitle")
                ui.label(config.profile_title).classes("badge")
                status_pill = ui.label("待机").classes("status-pill")
            with ui.row().classes("button-row"):
                check_button = ui.button("检查通信（零力矩）", on_click=runtime.check_communications,
                                         color="blue").classes("control-btn")
                start_button = ui.button("开始控制并记录", on_click=runtime.start_control,
                                         color="positive").classes("control-btn")
                start_button.disable()
                ui.button("髋力矩归零", on_click=runtime.zero_torque, color="indigo").classes("control-btn")
                ui.button("气囊泄气", on_click=runtime.exhaust_airbags, color="purple").classes("control-btn")
                ui.button("结束控制并释放", on_click=runtime.end_control, color="negative").classes("control-btn")

        with ui.row().classes("infobar"):
            for key in ("left", "right", "motor", "imu"):
                labels["comm_" + key] = ui.label("未检查").classes("comm off")
            ui.label("检查只发送零力矩命令，不启动气泵；双鞋垫和电机须持续有新数据。").classes("hint")
            ui.label(_describe_overrides(config)).classes("params")

        with ui.element("div").classes("grid-main"):
            insole_card("left", "左脚鞋垫", "#34d399")
            insole_card("right", "右脚鞋垫", "#60a5fa")

            with card("步态 · 自适应着地检测", "#a78bfa"):
                with ui.element("div").classes("panel-body gait-body"):
                    metric("phase", "当前阶段", extra_class="hero")
                    with ui.column().classes("phase-chip-stack"):
                        for group in (IDLE_PHASES, ASSIST_PHASES):
                            with ui.row().classes("phase-chip-row"):
                                for phase in group:
                                    phase_chips[phase] = ui.label(PHASE_LABELS[phase]).classes("chip")
                    with ui.element("div").classes("metrics two"):
                        metric("assist_side", "辅助侧")
                        metric("nonassist_side", "非辅助侧")
                        metric("expected_hs", "下一着地侧")
                        metric("recoveries", "重新同步次数")
                        metric("ready", "历史学习")
                        metric("standing", "是否站立")
                        metric("transition_source", "最近转换来源", extra_class="wide")
                        metric("record", "数据记录", extra_class="wide")
                    with ui.element("div").classes("metrics three"):
                        metric("ext_half", "伸展半步均时")
                        metric("flx_half", "屈曲半步均时")
                        metric("ext_rise", "伸展增力均时")
                        metric("ext_fall", "伸展减力均时")
                        metric("flx_rise", "屈曲增力均时")
                        metric("flx_fall", "屈曲减力均时")

            with card("执行器 · 髋膝踝", "#fbbf24"):
                with ui.element("div").classes("panel-body actuator-body"):
                    with ui.row().classes("chip-row"):
                        status_chips["running"] = ui.label("运行").classes("chip")
                        status_chips["busy"] = ui.label("处理中").classes("chip")
                        status_chips["error"] = ui.label("故障").classes("chip")
                    ui.label("髋关节电机").classes("subhead")
                    with ui.element("div").classes("metrics two"):
                        metric("target_torque", "目标力矩", extra_class="primary")
                        metric("motor_torque", "反馈力矩", extra_class="primary")
                        metric("status", "控制状态")
                        metric("motor_id", "电机编号")
                        metric("motor_pos", "关节位置")
                        metric("motor_speed", "转速")
                    variant.build_panel(metric, config)
                    with ui.element("div").classes("metrics three"):
                        metric("motor_mode", "电机模式")
                        metric("motor_err", "电机错误码")
                        metric("motor_temp", "电机温度")
                    with ui.element("div").classes("metrics two"):
                        metric("saved", "最近保存的数据", extra_class="wide")
                        metric("pneu_error", "气动错误", "无气动错误")
                        metric("error", "系统错误", "无系统错误")

    def update_ui() -> None:
        updates, control, feedback, torque, pneumatic, status, error, last_saved, busy, running = runtime.snapshot()
        comm = runtime.communication_status()
        for key, name in (("left", "左鞋垫"), ("right", "右鞋垫"), ("motor", "髋电机")):
            item = comm[key]
            label = labels["comm_" + key]
            if item.get("disabled"):
                label.text = f"{name}：调试模式已禁用"
                label.classes(replace="comm off")
                continue
            age = f"{item['age']:.1f} 秒" if item["age"] is not None else "--"
            label.text = (f"{name}：{'通信正常' if item['ready'] else '未就绪'} · {age}"
                          + (f" · {item['error']}" if item.get("error") else ""))
            label.classes(replace="comm ok" if item["ready"] else "comm")
        imu_label = labels["comm_imu"]
        if bridge.linked:
            imu_ready = bridge.imu_ready()
            imu_label.text = "IMU：电脑在线且七台就绪" if imu_ready else "IMU：等待电脑在线 / 七台就绪"
            imu_label.classes(replace="comm ok" if imu_ready else "comm")
        else:
            imu_label.text = "IMU：本次未启用"
            imu_label.classes(replace="comm off")
        start_button.set_enabled(runtime.can_start())
        check_button.set_enabled(not busy and not running and not bridge.state.get("ended"))

        status_pill.text = ui_text(status)
        status_pill.classes(replace=f"status-pill {STATUS_TONES.get(status, '')}".strip())
        labels["status"].text = ui_text(status)
        labels["error"].text = ui_error(error) or "无系统错误"
        labels["saved"].text = last_saved or "--"
        set_chip(status_chips["running"], running, "#34d399")
        set_chip(status_chips["busy"], busy, "#fbbf24")
        set_chip(status_chips["error"], bool(error), "#f87171")

        if control is None:
            for key in ["assist_side", "nonassist_side", "phase", "ready", "standing", "expected_hs",
                        "recoveries", "transition_source", "ext_half", "flx_half", "ext_rise",
                        "ext_fall", "flx_rise", "flx_fall"]:
                labels[key].text = "--"
            for phase, chip in phase_chips.items():
                set_chip(chip, False, PHASE_COLORS[phase])
        else:
            phase_value = control.phase.value
            labels["assist_side"].text = ui_text(control.assist_side)
            labels["nonassist_side"].text = ui_text(control.nonassist_side)
            labels["phase"].text = PHASE_LABELS.get(phase_value, phase_value)
            labels["ready"].text = "已就绪" if control.assist_ready else "学习中"
            labels["standing"].text = "是" if control.standing else "否"
            labels["expected_hs"].text = ui_text(control.expected_hs_side)
            labels["recoveries"].text = str(control.recovery_count)
            labels["transition_source"].text = ui_text(control.last_transition_source)
            avg_map = {
                "ext_half": "extension_half", "flx_half": "flexion_half",
                "ext_rise": "extension_rise", "ext_fall": "extension_fall",
                "flx_rise": "flexion_rise", "flx_fall": "flexion_fall",
            }
            for ui_key, phase_key in avg_map.items():
                labels[ui_key].text = fmt(control.phase_averages.get(phase_key), 3, " 秒")
            for phase, chip in phase_chips.items():
                set_chip(chip, phase == phase_value, PHASE_COLORS[phase])

        for foot in ["left", "right"]:
            update = updates.get(foot) if updates else None
            prefix = f"{foot}_"
            if update is None:
                for key in ["grf", "fgrf", "gthr", "cop", "toe", "heel", "fheel", "hthr",
                            "grf_state", "heel_state", "event"]:
                    labels[prefix + key].text = "--"
                continue
            labels[prefix + "grf"].text = fmt(update.grf, 1)
            labels[prefix + "fgrf"].text = fmt(update.filtered_grf, 1)
            labels[prefix + "gthr"].text = fmt(update.effective_grf_threshold, 1)
            labels[prefix + "cop"].text = fmt(update.cop_y, 2)
            labels[prefix + "toe"].text = fmt(update.toe_sum, 1)
            labels[prefix + "heel"].text = fmt(update.heel_sum, 1)
            labels[prefix + "fheel"].text = fmt(update.filtered_heel_sum, 1)
            labels[prefix + "hthr"].text = fmt(update.effective_heel_threshold, 1)
            labels[prefix + "grf_state"].text = "着地" if update.grf_active else "离地"
            labels[prefix + "heel_state"].text = "接触" if update.heel_active else "离开"
            if update.events:
                labels[prefix + "event"].text = " | ".join(ui_text(event.value) for event in update.events)
            elif update.last_hs_time is None:
                labels[prefix + "event"].text = "--"
            else:
                labels[prefix + "event"].text = f"着地于 {max(time.time() - update.last_hs_time, 0.0):.1f} 秒前"

        labels["target_torque"].text = fmt(torque, 3, " Nm")
        if feedback is None:
            for key in ["motor_torque", "motor_id", "motor_mode", "motor_speed", "motor_pos",
                        "motor_temp", "motor_err"]:
                labels[key].text = "--"
        else:
            labels["motor_torque"].text = fmt(feedback.torque, 3, " Nm")
            labels["motor_id"].text = str(feedback.motor_id)
            labels["motor_mode"].text = str(feedback.mode)
            labels["motor_speed"].text = fmt(feedback.speed, 2, " rad/s")
            labels["motor_pos"].text = fmt(feedback.position, 3, " rad")
            labels["motor_temp"].text = fmt(feedback.temperature, 0, " °C")
            labels["motor_err"].text = str(feedback.error_code)

        variant.update_panel(labels, pneumatic, fmt, ui_text, ui_error)

        app = runtime.app
        if app is not None and app.recorder.is_recording():
            labels["record"].text = f"记录中 {app.recorder.elapsed_seconds():.1f} 秒 / {app.recorder.row_count()} 帧"
        else:
            labels["record"].text = "未记录"

    ui.timer(float(config.ui_period), update_ui)


def serve(runtime: WebRuntime, config, host: str = "0.0.0.0", port: Optional[int] = None) -> None:
    from nicegui import app as web_app, ui

    web_app.on_shutdown(runtime.shutdown)

    @ui.page("/")
    def index() -> None:
        build_page(runtime, config)

    ui.run(host=host, port=int(port or config.web_port), title=f"全下肢辅助控制台 · {config.profile_title}",
           language="zh-CN", reload=False, show=False)
