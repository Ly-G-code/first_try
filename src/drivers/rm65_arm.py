"""RM65机械臂驱动：数据读取与发布、控制"""
import rospy
import socket
import numpy as np
from geometry_msgs.msg import PoseStamped, Pose
from sensor_msgs.msg import JointState
from multi_modal_grasping.utils.ros_utils import ros_utils

# 模拟SDK，实际替换为厂商SDK
class RM65ArmSDK:
    def __init__(self, ip, port):
        self.ip = ip
        self.port = port
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.sock.connect((ip, port))
        self.joint_count = 6

    def get_end_effector_pose(self):
        """获取末端位姿（模拟）"""
        pose = Pose()
        pose.position.x = np.random.uniform(0.2, 0.8)
        pose.position.y = np.random.uniform(-0.3, 0.3)
        pose.position.z = np.random.uniform(0.2, 0.8)
        pose.orientation.x = 0.0
        pose.orientation.y = 0.0
        pose.orientation.z = 0.0
        pose.orientation.w = 1.0
        return pose

    def get_joint_angles(self):
        """获取关节角度（模拟）"""
        return np.random.uniform(-3.14, 3.14, self.joint_count).tolist()

    def set_end_effector_pose(self, pose):
        """设置末端位姿（模拟）"""
        pass

    def set_joint_angles(self, angles):
        """设置关节角度（模拟）"""
        pass

    def stop(self):
        """停止设备"""
        self.sock.close()

class RM65ArmPublisher:
    def __init__(self):
        self.ros_node = ros_utils.init_node("rm65_arm_publisher")
        self.publish_rate = ros_utils.load_param("publish_rate/rm65_arm", 30)
        self.rate = rospy.Rate(self.publish_rate)
        # 硬件参数
        self.ip = ros_utils.load_param("config/hardware/rm65_arm.yaml/ip", "192.168.1.100")
        self.port = ros_utils.load_param("config/hardware/rm65_arm.yaml/port", 8080)
        # 话题名称
        self.pose_topic = ros_utils.load_param("topics/rm65_arm/end_effector_pose", "/multi_modal/rm65/end_effector/pose")
        self.joint_topic = ros_utils.load_param("topics/rm65_arm/joint_states", "/multi_modal/rm65/joint_states")
        # 初始化发布者
        self.pose_pub = rospy.Publisher(self.pose_topic, PoseStamped, queue_size=10)
        self.joint_pub = rospy.Publisher(self.joint_topic, JointState, queue_size=10)
        # 初始化SDK
        self.arm = RM65ArmSDK(self.ip, self.port)
        rospy.loginfo("RM65Arm publisher initialized")

    def publish(self):
        """发布末端位姿和关节状态"""
        pose = self.arm.get_end_effector_pose()
        joint_angles = self.arm.get_joint_angles()
        # 发布末端位姿
        pose_msg = PoseStamped()
        pose_msg.header.stamp = rospy.Time.now()
        pose_msg.header.frame_id = "rm65_base"
        pose_msg.pose = pose
        self.pose_pub.publish(pose_msg)
        # 发布关节状态
        joint_msg = JointState()
        joint_msg.header.stamp = rospy.Time.now()
        joint_msg.name = [f"arm_joint_{i}" for i in range(6)]
        joint_msg.position = joint_angles
        self.joint_pub.publish(joint_msg)

    def run(self):
        while not rospy.is_shutdown():
            self.publish()
            self.rate.sleep()
        self.arm.stop()
        rospy.loginfo("RM65Arm publisher stopped")

class RM65Arm:
    """控制类，供控制模块调用"""
    def __init__(self):
        self.ip = ros_utils.load_param("config/hardware/rm65_arm.yaml/ip", "192.168.1.100")
        self.port = ros_utils.load_param("config/hardware/rm65_arm.yaml/port", 8080)
        self.arm = RM65ArmSDK(self.ip, self.port)

    def get_end_effector_pose(self):
        return self.arm.get_end_effector_pose()

    def set_end_effector_pose(self, pose):
        self.arm.set_end_effector_pose(pose)

    def set_joint_angles(self, angles):
        self.arm.set_joint_angles(angles)

    def stop(self):
        self.arm.stop()