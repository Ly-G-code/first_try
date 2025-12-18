# 融合掌心深度信息的多模态多指灵巧手抓取系统
基于ROS1 Noetic + Python3的多模态多指灵巧手抓取系统，整合Sipeed A075深度相机、D435相机、因时灵巧手、RM65机械臂、遥操数据手套的多源数据，支持数据采集、处理、训练与部署。

## 环境要求
- 系统：Ubuntu 20.04 LTS
- ROS：Noetic
- Python：3.8+
- 硬件：Sipeed A075相机、D435相机、因时灵巧手、RM65机械臂、遥操数据手套

## 安装步骤
1. 安装ROS Noetic
   ```bash
   sudo apt update && sudo apt install ros-noetic-desktop-full ros-noetic-cv-bridge ros-noetic-pcl-ros
   sudo rosdep init && rosdep update