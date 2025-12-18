#!/usr/bin/env python3
"""IMU处理节点入口"""
from src.processing.imu_processor import IMUProcessor

def main():
    imu_processor = IMUProcessor()
    imu_processor.run()

if __name__ == "__main__":
    main()