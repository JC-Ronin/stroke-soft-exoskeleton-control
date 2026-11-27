# code-013 全下肢四阶段助力更新记录

## 版本基线

- 原始版本：`code-012_gait_motor_web_app.py` 与 `code-012_gait_motor_config.json`。
- 创建 `code-013` 前的备份：`code-012_gait_motor_web_app_bkup_before_013_20260910.py` 与 `code-012_gait_motor_config_bkup_before_013_20260910.json`。
- 双传感器修正前备份：`code-013_full_lower_limb_web_app_bkup_before_2sensor_20260911.py` 与 `code-013_full_lower_limb_config_bkup_before_2sensor_20260911.json`。
- 新版本：`code-013_full_lower_limb_web_app.py`，配置文件为 `code-013_full_lower_limb_config.json`。

## 控制策略

髋关节继续使用 `code-012` 的双侧自适应 HS 四阶段力矩策略：辅助侧 HS 触发伸展力矩上升，健侧 HS 触发屈曲力矩上升，两个半步周期的后段按历史平均时间平滑回落到 0。新 HS 可抢占尚未结束的上一力矩阶段。

膝、踝采用一个气泵和两个二位电磁阀进行开环气路选择，并用实际连接在 `AIN0/AIN1` 的两个气压传感器限制泵速。这两只传感器位于相同气路位置，作为冗余双传感器共同判定，不是伸展和屈曲模式各使用一只。`AIN2/AIN3` 未接传感器，不参与采集、显示或控制：

| 接受的步态事件 | 膝/踝气路 | 当前充气压力通道 | 气泵行为 |
| --- | --- | --- | --- |
| 辅助侧 HS | 伸展气囊 | `AIN0` 与 `AIN1` | 先以 255 运行；两路同时连续 2 次超过 50 kPa 后降至 128 |
| 健侧 HS | 屈曲气囊 | `AIN0` 与 `AIN1` | 先以 255 运行；两路同时连续 2 次超过 50 kPa 后降至 128 |

只有在髋控制器的半步周期历史数组填满、`assist_ready` 为真后，HS 才会启动气动辅助。检测到站立或 HS 超时会停止助力并执行泄气。

## 结束泄气

`Exhaust` 和 `End Release` 都先把髋目标力矩置 0，并让气泵立即保持关闭。默认泄气顺序为：

1. 膝阀 ON、踝阀 OFF，保持 2 秒。
2. 膝阀 OFF、踝阀 ON，保持 2 秒。
3. 两阀都置 OFF，随后释放气泵和阀的 MotorHAT 输出。

`End Release` 在泄气完成后再结束硬件控制。`Zero Torque` 只将髋电机目标力矩归零，不改变当前气路。

## 关键配置

- `pressure_upper_kpa`：压力上限，默认 `50.0`。
- `pressure_confirm_count`：`AIN0/AIN1` 同时越限所需连续次数，默认 `2`；任意一路未越限都会清零计数。
- `pump_fast_speed` / `pump_hold_speed`：快速充气和达压保持 PWM，默认 `255 / 128`。
- `pressure_poll_period`：两路压力轮询目标周期，默认 `0.05 s`；若 ADS1115 两次转换总耗时超过该值，则实际周期由转换耗时决定。
- `pressure_sensor_channels`：两个有效传感器通道，必须配置为 `[0, 1]`。
- `*_valve_on`：伸展、屈曲和两段泄气使用的阀位。
- `exhaust_stage_duration`：每个泄气阀位的保持时间，默认 `2.0 s`。

## 使用

在树莓派项目目录运行：

```bash
/home/jcronin/miniconda3/envs/rpi5-gpio/bin/python code-013_full_lower_limb_web_app.py
```

浏览器访问 `http://192.168.3.89:8080`。开始控制前应确认两路压力传感器、泵阀气路、电机方向和急停方式；首次测试建议不穿戴并限制供气。
