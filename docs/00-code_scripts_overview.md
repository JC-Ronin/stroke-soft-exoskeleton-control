# code-0 脚本功能管理文档

本文档记录 `/home/jcronin/proj_002_lower_limb-20260316` 目录下 `code-0*.py` 脚本的主要用途。表格只做快速索引，具体参数、串口、按键路径和安全流程以脚本开头注释及源码为准。

| 脚本 | 功能简述 |
| --- | --- |
| `code-000_only_key.py` | USB 键盘按键事件读取测试，验证 4 个外接按钮是否能被树莓派识别。 |
| `code-002_insole2ankles-1get-insole.py` | 鞋垫串口采集与 GRF/COP-Y 特征计算，用于足底压力数据验证。 |
| `code-002_insole2ankles-2control.py` | 基于鞋垫步态事件的踝关节气动辅助控制脚本。 |
| `code-002_insole2ankles-3savedatas.py` | 在鞋垫踝关节控制基础上增加 pickle 数据保存。 |
| `code-002_insole2ankles-4only-last-step.py` | 基于上一周期时间比例触发踝关节辅助。 |
| `code-002_insole2ankles-5-last-2step-time.py` | 基于最近两个步态周期估计辅助时序。 |
| `code-002_insole2ankles-6-only-by-keyboard.py` | 不依赖鞋垫事件的键盘手动泵阀控制。 |
| `code-003_win-datetime.py` | 打印上海时区毫秒级时间戳。 |
| `code-005_keyboard-to-lower-limb.py` | 键盘控制下肢系统，包含泵阀和髋关节电机力矩命令。 |
| `code-007_dual-direct-speed_1-pwm-pump.py` | IO 扩展板 PWM 输出和泵驱动占空比测试。 |
| `code-007_dual-direct-speed_2-manual-ctrl.py` | PWM、ADC 压力读取、泵阀动作的手动调试。 |
| `code-008_key2limb_01-test.py` | 下肢平台早期按键联调脚本，含压力显示和基础控制接口。 |
| `code-008_key2limb_02-withmotor.py` | 按键控制下肢平台并轮询显示 GO-M8010 电机反馈。 |
| `code-008_key2limb_03-4valves-out.py` | 4 路阀/气囊输出版本，适配树莓派 5 的 lgpio。 |
| `code-008_key2limb_04-ext-flx-demo.py` | 髋关节伸展/屈曲辅助 demo，按键切换伸屈模式。 |
| `code-008_key2limb_05-indepent-ctrl.py` | 髋、膝、踝三模块独立按键控制。 |
| `code-008_key2limb_06-indepent-speed.py` | 独立控制加气囊升压时间记录，输出 CSV。 |
| `code-008_key2limb_07-indep-bag-test.py` | 简化气囊通道联动测试，低力矩验证气囊/电机状态。 |
| `code-009_key2airbag-for-ccx.py` | 面向 CCX 的键盘气囊控制和气压显示脚本。 |
| `code-010_gait_motor_app.py` | Windows 版髋关节实时控制脚本的树莓派 5 移植版，支持电机串口自动识别和鞋垫 by-path 固定映射。 |
| `code-011_web_ui_preview.py` | NiceGUI Web UI for the code-010 dual-insole hip-motor controller; browser controls for start, record, zero torque, end release, and live insole/motor/state-machine status. |
| `code-012_gait_motor_web_app.py` | 基于双侧自适应 GRF heel-strike 的四阶段髋关节助力控制；使用半步周期历史进行增减力矩插值，并集成 NiceGUI 实时控制界面。 |
| `code-012_gait_motor_web_app_bkup_before_013_20260910.py` | 创建 `code-013` 前保存的 `code-012` 控制脚本基线备份。 |
| `code-012_gait_motor_config_bkup_before_013_20260910.json` | 创建 `code-013` 前保存的 `code-012` 参数配置基线备份。 |
| `code-013_full_lower_limb_web_app.py` | 在 `code-012` 四阶段髋电机助力基础上加入膝踝双阀气路、ADS1115 双传感器压力监测、双路达标泵速保持和完整泄气流程。 |
| `code-013_full_lower_limb_config.json` | `code-013` 的串口、步态、电机、泵阀、压力通道、压力上限与泄气时序配置。 |
| `code-013_full_lower_limb_web_app_bkup_before_2sensor_20260911.py` | 将压力采集修正为仅使用真实连接的 `AIN0/AIN1` 前保存的 `code-013` 脚本备份。 |
| `code-013_full_lower_limb_config_bkup_before_2sensor_20260911.json` | 双传感器修正前保存的 `code-013` 配置备份。 |
## 使用提醒

- 这些脚本大多会直接操作树莓派 GPIO/I2C、泵、阀、气囊或 GO-M8010 电机，运行前先确认硬件接线、气路泄压和急停方式。
- 外接键盘路径多处写死为 `/dev/input/by-id/usb-4132_2107-event-kbd`，更换键盘或 USB 口后可能需要修改。
- 需要串口鞋垫或电机的脚本，应先确认设备名、波特率、电机 ID、力矩方向和权限。
- 建议从项目根目录运行脚本，例如 `python3 code-000_only_key.py`，这样相对路径和 `libs` 导入更容易保持一致。
