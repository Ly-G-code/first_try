#!/usr/bin/env python3
"""数据对齐节点入口"""
from src.multi_modal_grasping.processing.data_alignment import DataAligner

def main():
    aligner = DataAligner()
    aligner.run()

if __name__ == "__main__":
    main()