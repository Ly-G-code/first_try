"""因时灵巧手驱动：数据读取与发布、控制"""
import rospy
import serial
import numpy as np
from multi_modal_grasping.utils.ros_utils import ros_utils
from multi_modal_grasping.msg import InTimeHand
from sensor_msgs.msg import JointState

# 模拟SDK，实际替换为厂商SDK
class InTimeHandSDK:
    def __init__(self, port, baudrate):
        self.ser = serial.Serial(port, baudrate, timeout=0.1)
        self.joint_count = 15
        self.tactile_count = 6

    def read_sensor_data(self):
        """读取触觉、关节位置、力矩（模拟）"""
        tactile = np.random.uniform(0, 1, self.tactile_count).tolist()
        joint_pos = np.random.uniform(-3.14, 3.14, self.joint_count).tolist()
        joint_torque = np.random.uniform(0, 5, self.joint_count).tolist()
        return tactile, joint_pos, joint_torque

    def set_joint_angles(self, angles):
        """设置关节角度（模拟）"""
        pass

    def set_grip_force(self, force):
        """设置握力（模拟）"""
        pass

    def get_joint_angles(self):
        """获取关节角度（模拟）"""
        return np.random.uniform(-3.14, 3.14, self.joint_count).tolist()

    def get_joint_torques(self):
        """获取关节力矩（模拟）"""
        return np.random.uniform(0, 5, self.joint_count).tolist()

    def stop(self):
        """停止设备"""
        self.ser.close()

class InTimeHandPublisher:
    def __init__(self):
        self.ros_node = ros_utils.init_node("in_time_hand_publisher")
        self.publish_rate = ros_utils.load_param("publish_rate/in_time_hand", 50)
        self.rate = rospy.Rate(self.publish_rate)
        # 硬件参数
        self.port = ros_utils.load_param("config/hardware/in_time_hand.yaml/port", "/dev/ttyUSB0")
        self.baudrate = ros_utils.load_param("config/hardware/in_time_hand.yaml/baudrate", 115200)
        # 话题名称
        self.sensor_topic = ros_utils.load_param("topics/in_time_hand/sensor_data", "/multi_modal/in_time_hand/sensor_data")
        self.joint_topic = ros_utils.load_param("topics/in_time_hand/joint_states", "/multi_modal/in_time_hand/joint_states")
        # 初始化发布者
        self.sensor_pub = rospy.Publisher(self.sensor_topic, InTimeHand, queue_size=10)
        self.joint_pub = rospy.Publisher(self.joint_topic, JointState, queue_size=10)
        # 初始化SDK
        self.hand = InTimeHandSDK(self.port, self.baudrate)
        rospy.loginfo("InTimeHand publisher initialized")

    def publish(self):
        """发布传感器数据和关节状态"""
        tactile, joint_pos, joint_torque = self.hand.read_sensor_data()
        # 发布自定义消息
        sensor_msg = InTimeHand()
        sensor_msg.header.stamp = rospy.Time.now()
        sensor_msg.tactile_data = tactile
        sensor_msg.joint_position = joint_pos
        sensor_msg.joint_torque = joint_torque
        self.sensor_pub.publish(sensor_msg)
        # 发布关节状态
        joint_msg = JointState()
        joint_msg.header.stamp = rospy.Time.now()
        joint_msg.name = [f"hand_joint_{i}" for i in range(15)]
        joint_msg.position = joint_pos
        joint_msg.effort = joint_torque
        self.joint_pub.publish(joint_msg)

    def run(self):
        while not rospy.is_shutdown():
            self.publish()
            self.rate.sleep()
        self.hand.stop()
        rospy.loginfo("InTimeHand publisher stopped")

class InTimeHand:
    """控制类，供控制模块调用"""
    def __init__(self):
        self.port = ros_utils.load_param("config/hardware/in_time_hand.yaml/port", "/dev/ttyUSB0")
        self.baudrate = ros_utils.load_param("config/hardware/in_time_hand.yaml/baudrate", 115200)
        self.hand = InTimeHandSDK(self.port, self.baudrate)

    def set_joint_angles(self, angles):
        self.hand.set_joint_angles(angles)

    def set_grip_force(self, force):
        self.hand.set_grip_force(force)

    def get_joint_angles(self):
        return self.hand.get_joint_angles()

    def get_joint_torques(self):
        return self.hand.get_joint_torques()

    def stop(self):
        self.hand.stop()