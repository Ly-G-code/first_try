"""安全管理模块：硬件安全限制、碰撞检测"""
import rospy
import numpy as np
from multi_modal_grasping.utils.ros_utils import ros_utils

class SafetyManager:
    def __init__(self):
        # 加载安全参数
        self.torque_limit = ros_utils.load_param("control/torque_limit", 5.0)
        self.joint_limit = ros_utils.load_param("control/joint_limit", [-3.14, 3.14])
        self.grip_force_limit = ros_utils.load_param("control/grip_force_limit", 1.0)
        rospy.loginfo("Safety Manager initialized")

    def check_joint_limit(self, joint_angles):
        """检查关节角度是否在安全范围内"""
        joint_angles = np.array(joint_angles)
        return np.all((joint_angles >= self.joint_limit[0]) & (joint_angles <= self.joint_limit[1]))

    def check_torque_limit(self, torque):
        """检查力矩是否在安全范围内"""
        return np.all(np.array(torque) <= self.torque_limit)

    def check_grip_force_limit(self, grip_force):
        """检查握力是否在安全范围内"""
        return 0.0 <= grip_force <= self.grip_force_limit

    def check_safety(self, joint_angles, grip_force):
        """综合安全检查"""
        joint_check = self.check_joint_limit(joint_angles)
        grip_check = self.check_grip_force_limit(grip_force)
        if not joint_check:
            rospy.logwarn("Joint angles exceed safety limits")
        if not grip_check:
            rospy.logwarn("Grip force exceeds safety limits")
        return joint_check and grip_check

    def collision_detection(self, point_cloud):
        """碰撞检测（示例：点云密度检测）"""
        # 实际需结合机械臂运动学和点云处理
        if len(point_cloud.points) > 10000:
            rospy.logwarn("Potential collision detected: High point cloud density")
            return True
        return False