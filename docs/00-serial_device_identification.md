# 树莓派 5 串口设备识别记录

本文档记录 `code-010_gait_motor_app.py` 移植时对当前 USB 串口设备的识别结果。

## 当前确认规则

- 重新插拔并给电机侧转接器上电后，Linux 已枚举到第三个串口节点：`/dev/ttyUSB2`。
- 两个串口设备都是 Silicon Labs CP2102，且 USB 序列号都为 `0001`。
- 因为两个 CP2102 的 `ID_VENDOR_ID`、`ID_MODEL_ID`、`ID_SERIAL_SHORT` 完全相同，不能依赖 `/dev/serial/by-id` 稳定区分左右鞋垫或电机。
- 当前固定识别规则：`1.1` 物理口为左脚鞋垫，`1.2` 物理口为右脚鞋垫，FTDI `by-id` 为电机串口。
- GO-M8010 电机可以通过发送零力矩 FOC 命令并读取反馈 `motor_id` 来自动识别；鞋垫协议当前没有携带左右脚 ID，无法完全自动区分左右鞋垫。

## 当前看到的串口路径

| Linux 节点 | 稳定物理路径 | USB 信息 |
| --- | --- | --- |
| `/dev/ttyUSB1` | `/dev/serial/by-path/platform-xhci-hcd.1-usb-0:1.1:1.0-port0` | CP2102, VID:PID `10c4:ea60`, serial `0001` |
| `/dev/ttyUSB0` | `/dev/serial/by-path/platform-xhci-hcd.1-usb-0:1.2:1.0-port0` | CP2102, VID:PID `10c4:ea60`, serial `0001` |
| `/dev/ttyUSB2` | `/dev/serial/by-id/usb-FTDI_USB__-__Serial_Converter_FTA0AUPQ-if00-port0` | FTDI FT232H, VID:PID `0403:6014`, serial `FTA0AUPQ`; GO-M8010 feedback ID `1`, mode `1`, err `0` |

## `code-010` 当前策略

- `code-010_gait_motor_app.py` 默认读取 `code-010_gait_motor_config.json`。
- 启动时会枚举 `/dev/serial/by-path`、`/dev/ttyUSB*`、`/dev/ttyACM*`。
- 程序会优先使用 `linux_motor_port` 指定的 FTDI by-id 路径；若留空，则尝试扫描所有候选串口，找到能返回 GO-M8010 motor feedback 的端口，并根据 `motor_id_to_side` 自动设置辅助侧。
- 左右鞋垫使用配置文件里的固定 by-path：
  - left insole: `/dev/serial/by-path/platform-xhci-hcd.1-usb-0:1.1:1.0-port0`
  - right insole: `/dev/serial/by-path/platform-xhci-hcd.1-usb-0:1.2:1.0-port0`
- 电机使用固定 FTDI by-id：
  - motor: `/dev/serial/by-id/usb-FTDI_USB__-__Serial_Converter_FTA0AUPQ-if00-port0`

## 后续建议

- 若要真正做到左右鞋垫自动识别，最好更换带唯一 USB serial number 的 USB-UART 模块，或给 CP2102 烧写不同序列号。
- 另一种工程上可接受的方式是固定左右鞋垫和电机的物理 USB 口，并长期使用 `/dev/serial/by-path`。
- 当前电机转接器建议固定使用 `/dev/serial/by-id/usb-FTDI_USB__-__Serial_Converter_FTA0AUPQ-if00-port0`。如果后续 Linux 又只看到 2 个串口，应优先检查第三个设备的数据线、供电、USB hub、`lsusb` 和 `dmesg -w`。
