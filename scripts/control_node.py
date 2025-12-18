#!/usr/bin/env python3
"""控制节点入口"""
from multi_modal_grasping.control.arm_hand_controller import ArmHandController

def main():
    controller = ArmHandController()
    controller.run()

if __name__ == "__main__":
    main()