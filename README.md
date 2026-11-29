# 卒中软体外骨骼 · 树莓派控制代码

髋关节电机 + 膝踝气动的全下肢辅助控制程序，运行在树莓派 5（`lowerlimb.local`）上，
由电脑端 App 选择**控制方案**并调整**实验参数**后启动，结束时由 App 关闭进程。

## 控制方案

| 方案 ID | 名称 | 说明 |
|---|---|---|
| `dual_pump`（默认） | 双泵全下肢 | 髋电机 + 膝、踝各一个气泵（原 `code-014_hospital_2pumps.py`） |
| `single_pump` | 单泵全下肢 | 髋电机 + 单个气泵经两个电磁阀给膝、踝充气（原 `code-013`）。**硬件连接与双泵不同，使用前必须改接** |

两个方案共用同一套步态识别（双侧自适应 HS 检测）、四阶段髋关节力矩控制、通信检查与数据记录，
只有气动部分不同。

### 单泵方案的硬件改接

- MotorHAT：M3 接唯一气泵，M2 接膝关节电磁阀，M1 接踝关节电磁阀，M4 不接；
- 气压传感器：两路分别接 ADS1115 AIN0 / AIN1；
- 鞋垫：左鞋垫插 USB 1.1 口，右鞋垫插 USB 1.2 口（双泵方案为左 1.4 / 右 1.3）。

## 目录结构

```
run_control.py              启动入口：--profile + 实验参数 → 网页控制台（端口 8080）
configs/
  common.json               所有方案共用的步态、髋电机、串口、气动公共参数
  dual_pump.json            双泵方案：元信息、App 可调参数（tunables）、专属配置
  single_pump.json          单泵方案
exo_control/
  profiles.py               方案列表与实验参数校验（仅标准库，runner 也会调用）
  config.py                 合并 common + 方案 + 实验参数，并做全部配置校验
  application.py            控制主体：通信交接、鞋垫回调、电机循环、气动触发、记录
  gait.py                   自适应着地检测与四阶段髋力矩控制
  pneumatics/
    dual_pump.py            双泵气动控制器 + CSV 字段 + 网页面板
    single_pump.py          单泵气动控制器 + CSV 字段 + 网页面板
  preflight.py              通信检查（零力矩探测电机、确认双鞋垫持续有数据）
  recording.py              会话桥接（App/IMU 联动）与分段 CSV / 鞋垫矩阵记录
  web_ui.py                 WebRuntime 与 NiceGUI 页面
  hip_motor.py              GO-M8010 电机（带 ID 识别）
  session_common.py         会话编号、时钟偏移等公共函数
  drivers/                  鞋垫串口解析、电机协议、MotorHAT、ADS1115 驱动
tools/
  pneumatic_timed_test.py   双泵气动定时测试（不用鞋垫和电机）
tests/                      单元测试（不访问硬件）
docs/                       历史说明文档
```

## App 可调的实验参数

每个方案文件的 `tunables` 列出 App 中可以修改的参数（类型、范围、单位、分组）。
App 传入的参数只允许这些键，并在树莓派端再次校验范围；其余配置（串口、通道、阈值算法等）
只能修改仓库中的 JSON 文件。

当前可调：伸展/屈曲峰值力矩、峰值时刻比例、是否启用髋电机（及禁用时的辅助侧）、
是否启用气动、降速阈值（双泵分膝/踝）、快速/保持 PWM、每次泄气时长与泄气循环次数。

## 手动运行

```bash
cd ~/stroke-soft-exoskeleton-control
PY=~/miniconda3/envs/rpi5-gpio/bin/python
$PY run_control.py --list                                    # 列出方案与参数
$PY run_control.py                                           # 默认方案（双泵）
$PY run_control.py --profile single_pump                     # 单泵（先改接硬件）
$PY run_control.py --overrides '{"extension_peak_torque": 4}'
$PY run_control.py --profile dual_pump --check-config        # 只校验并打印合并后的配置
$PY tools/pneumatic_timed_test.py --phase-seconds 8 --cycles 2
$PY -m unittest discover -s tests
```

浏览器访问 `http://lowerlimb.local:8080`：先“检查通信（零力矩）”，再“开始控制并记录”，
结束时点“结束控制并释放”（先髋力矩归零并释放电机，再两侧轮流泄气（默认每次 0.5 秒、循环 6 次，每侧共 3 秒）后释放 MotorHAT）。

## 数据位置

- 由 App 按患者启动：`~/stroke-soft-exoskeleton-exp-data/<患者ID>/<实验编号>/`
- 未指定患者：沿用旧目录 `~/proj_002_lower_limb-20260316/01-recorded_data/<实验编号>/`

实验数据、日志、密钥均不提交到本仓库（见 `.gitignore`）。

## 注意

- 双泵方案中电磁阀 255 对应哪个气囊（`ankle_valve_on_bag` / `knee_valve_on_bag`）尚未实测确认；
  若方向相反，只需修改 `configs/dual_pump.json`，无需改代码。
- 降速阈值不是硬限压保护。
- 代码注释使用简体中文。
