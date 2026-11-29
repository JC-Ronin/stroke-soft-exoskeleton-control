"""七台 Wi-Fi IMU 汇集服务入口：由 runner 的 imu_ensure 或开机 crontab 后台启动，常驻运行。"""
from exo_control.imu_hub import main

if __name__ == "__main__":
    main()
