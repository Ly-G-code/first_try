from setuptools import setup, find_packages
import os
from glob import glob

package_name = 'multi_modal_grasping'
src_package_name = 'multi_modal_grasping.src.multi_modal_grasping'

setup(
    name=package_name,
    version='1.0.0',
    packages=find_packages(where='src'),
    package_dir={'': 'src'},
    data_files=[
        # ROS包元数据
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        # 启动文件
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch')),
        # 配置文件
        (os.path.join('share', package_name, 'config'), glob('config/**/*.yaml', recursive=True)),
        # 自定义消息
        (os.path.join('share', package_name, 'msg'), glob('msg/*.msg')),
    ],
    install_requires=[
        'setuptools',
        'opencv-python',
        'numpy',
        'scipy',
        'pyrealsense2',
        'mcap-ros1',
        'lerobot',
        'torch',
        'torchvision',
        'pyyaml',
        'matplotlib',
        'pandas'
    ],
    zip_safe=True,
    maintainer='Dev Team',
    maintainer_email='dev@example.com',
    description='Multi-modal dexterous hand grasping system',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            # 传感器节点入口
            'sensor_node = multi_modal_grasping.scripts.sensor_node:main',
            # IMU处理节点入口
            'imu_processing_node = multi_modal_grasping.scripts.imu_processing_node:main',
            # 控制节点入口
            'control_node = multi_modal_grasping.scripts.control_node:main',
            # 数据录制节点入口
            'data_recorder_node = multi_modal_grasping.scripts.data_recorder_node:main',
            # 数据对齐节点入口
            'data_alignment_node = multi_modal_grasping.scripts.data_alignment_node:main',
            # 模型训练节点入口
            'model_training_node = multi_modal_grasping.scripts.model_training_node:main',
            # 模型部署节点入口
            'model_deployment_node = multi_modal_grasping.scripts.model_deployment_node:main',
        ],
    },
)