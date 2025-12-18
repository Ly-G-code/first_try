from setuptools import setup, find_packages
import os
from glob import glob

package_name = 'multi_modal_grasping'

# 获取所有Python包
packages = find_packages(where='src')
# 添加src目录到包路径
package_dir = {'': 'src'}

setup(
    name=package_name,
    version='1.0.0',
    packages=packages,
    package_dir=package_dir,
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
        # 自定义服务
        (os.path.join('share', package_name, 'srv'), glob('srv/*.srv')),
    ],
    install_requires=[
        'setuptools',
        'rospy',
        'sensor_msgs',
        'geometry_msgs',
        'cv_bridge',
        'pcl_ros',
        'opencv-python>=4.8.0',
        'numpy>=1.24.0',
        'scipy>=1.10.0',
        'pyyaml>=6.0.0',
        'pandas>=2.0.0',
        'matplotlib>=3.7.0',
        'open3d>=0.18.0',
        'pyrealsense2>=2.54.1',
        'pyserial>=3.5',
        'mcap-ros1>=0.7.0',
        'lerobot>=0.2.1',
        'torch>=2.0.0',
        'torchvision>=0.15.0',
        'loguru>=0.7.0',
        'tqdm>=4.65.0',
    ],
    zip_safe=True,
    maintainer='Dev Team',
    maintainer_email='dev@example.com',
    description='Multi-modal dexterous hand grasping system with rospy',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            # rospy节点入口（脚本映射）
            'run_sensors = scripts.run_sensors:main',
            'run_imu_processing = scripts.run_imu_processing:main',
            'run_control = scripts.run_control:main',
            'run_data_recording = scripts.run_data_recording:main',
            'run_data_alignment = scripts.run_data_alignment:main',
            'run_model_training = scripts.run_model_training:main',
            'run_model_deployment = scripts.run_model_deployment:main',
        ],
    },
)