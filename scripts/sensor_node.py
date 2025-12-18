#!/usr/bin/env python3
"""传感器节点入口：启动所有传感器发布者"""
from src.multi_modal_grasping.drivers.sipeed_a075 import SipeedPublisher
from src.multi_modal_grasping.drivers.d435 import D435Publisher
from src.multi_modal_grasping.drivers.in_time_hand import InTimeHandPublisher
from src.multi_modal_grasping.drivers.rm65_arm import RM65ArmPublisher
import threading

def main():
    # 启动Sipeed相机发布者
    sipeed_pub = SipeedPublisher()
    sipeed_thread = threading.Thread(target=sipeed_pub.run)
    sipeed_thread.start()

    # 启动D435相机发布者
    d435_pub = D435Publisher()
    d435_thread = threading.Thread(target=d435_pub.run)
    d435_thread.start()

    # 启动因时灵巧手发布者
    in_time_hand_pub = InTimeHandPublisher()
    in_time_hand_thread = threading.Thread(target=in_time_hand_pub.run)
    in_time_hand_thread.start()

    # 启动RM65机械臂发布者
    rm65_arm_pub = RM65ArmPublisher()
    rm65_arm_thread = threading.Thread(target=rm65_arm_pub.run)
    rm65_arm_thread.start()

    # 等待所有线程结束
    sipeed_thread.join()
    d435_thread.join()
    in_time_hand_thread.join()
    rm65_arm_thread.join()

if __name__ == "__main__":
    main()