"""脑卒中软体外骨骼下肢控制程序包。

只保留轻量导入：配置相关模块（profiles / config）不依赖 numpy、串口和 NiceGUI，
因此 App 的脚本管理入口可以用系统 python3 直接校验配置。
"""

APP_RECORDING_PROTOCOL = 2
