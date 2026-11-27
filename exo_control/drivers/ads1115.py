#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""读取 ADS1115 的 AIN0~AIN3 电压并计算 airp（树莓派 I2C-1）。"""

import time
from smbus2 import SMBus

# ADS1115 默认地址通常为 0x48（ADDR 接 GND）
ADS1115_ADDR = 0x48
I2C_BUS = 1

# 寄存器地址
REG_CONVERSION = 0x00
REG_CONFIG = 0x01

# 采样配置
DATA_RATE = 0x0080  # 128 SPS
PGA_FS_6144 = 0x0000  # PGA = ±6.144V（适合 0~5V 传感器）

# 单端输入通道配置：AINx 相对 GND
MUX_SINGLE_ENDED = {
    0: 0x4000,  # AIN0
    1: 0x5000,  # AIN1
    2: 0x6000,  # AIN2
    3: 0x7000,  # AIN3
}

def build_config(channel: int) -> int:
    """组装 ADS1115 配置字（单次转换模式）。"""
    if channel not in MUX_SINGLE_ENDED:
        raise ValueError(f"无效通道: {channel}，仅支持 0~3。")

    return (
        0x8000  # OS: 写1启动单次转换
        | MUX_SINGLE_ENDED[channel]
        | PGA_FS_6144
        | 0x0100  # MODE: 单次转换
        | DATA_RATE
        | 0x0003  # COMP_QUE: 禁用比较器
    )


def read_raw_from_channel(bus: SMBus, channel: int) -> int:
    """读取指定通道的 16 位有符号原始值。"""
    config = build_config(channel)

    # SMBus 写入顺序是高字节在前
    bus.write_i2c_block_data(ADS1115_ADDR, REG_CONFIG, [(config >> 8) & 0xFF, config & 0xFF])

    # 128SPS 的单次转换时间约 7.8ms，这里留一点裕量
    time.sleep(0.01)

    data = bus.read_i2c_block_data(ADS1115_ADDR, REG_CONVERSION, 2)
    raw = (data[0] << 8) | data[1]

    # 转为 16 位有符号整数
    if raw & 0x8000:
        raw -= 1 << 16

    return raw


def raw_to_voltage(raw: int) -> float:
    """把原始值换算成电压。"""
    # 16位有符号：-32768 ~ 32767 对应 -6.144V ~ +6.144V
    return raw * 6.144 / 32768.0


def voltage_to_airp(voltage: float) -> float:
    """按用户给定公式计算 airp。"""
    return 150 * voltage - 175


def main() -> None:
    print("开始读取 ADS1115 AIN0~AIN3（Ctrl+C 退出）")
    print(f"I2C 总线: /dev/i2c-{I2C_BUS}, 设备地址: 0x{ADS1115_ADDR:02X}")
    print("警告：ADS1115 的输入电压不能超过其 VDD 电压。")
    print("输出格式：INx 原始值 / 电压 / airp")

    with SMBus(I2C_BUS) as bus:
        while True:
            results = []
            for channel in range(4):
                raw = read_raw_from_channel(bus, channel)
                voltage = raw_to_voltage(raw)
                airp = voltage_to_airp(voltage)
                results.append((channel, raw, voltage, airp))

            line = " | ".join(
                f"IN{ch}: raw={raw:6d}, V={voltage:7.4f}, airp={airp:8.2f} kPa"
                for ch, raw, voltage, airp in results
            )
            print(line)
            time.sleep(0.1)


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        print("\n已停止读取。")
