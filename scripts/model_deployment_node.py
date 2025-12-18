#!/usr/bin/env python3
"""模型部署节点入口"""
from multi_modal_grasping.model.deployment import ModelDeployment

def main():
    deployment = ModelDeployment()
    deployment.run()

if __name__ == "__main__":
    main()