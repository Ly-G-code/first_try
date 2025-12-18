"""相机标定工具类：加载标定文件"""
import rospy
import yaml
import os
from multi_modal_grasping.utils.ros_utils import ros_utils

def load_calib_data(calib_path):
    """加载相机标定数据（支持ROS路径）"""
    # 处理ROS路径
    calib_path = os.path.expanduser(calib_path)
    if not os.path.exists(calib_path):
        # 尝试从ROS包中加载
        calib_path = rospy.get_param("~calib_path", f"$(find multi_modal_grasping)/config/calib/{os.path.basename(calib_path)}")
        calib_path = os.path.expandvars(calib_path)
    if not os.path.exists(calib_path):
        rospy.logerr(f"Calibration file not found: {calib_path}")
        return {
            "fx": 615.0,
            "fy": 615.0,
            "cx": 320.0,
            "cy": 240.0,
            "dist_coeffs": [0.0, 0.0, 0.0, 0.0, 0.0]
        }
    # 加载YAML文件
    with open(calib_path, 'r') as f:
        calib_data = yaml.safe_load(f)
    return calib_data