#!/usr/bin/env python3
"""数据录制节点入口"""
from src.multi_modal_grasping.data.mcap_recorder import MCAPRecorder

def main():
    recorder = MCAPRecorder()
    recorder.run()

if __name__ == "__main__":
    main()