"""遥操数据手套IMU驱动：数据读取与发布"""
import rospy
import bluetooth
import numpy as np
from multi_modal_grasping.utils.ros_utils import ros_utils
from multi_modal_grasping.msg import IMUData

# 模拟SDK，实际替换为厂商SDK
class IMUGlovesSDK:
    def __init__(self):
        self.socket = bluetooth.BluetoothSocket(bluetooth.RFCOMM)
        # 模拟连接
        pass

    def read_imu_data(self):
        """读取IMU数据（欧拉角、加速度、角速度、压力）"""
        roll = np.random.uniform(-3.14, 3.14)
        pitch = np.random.uniform(-3.14, 3.14)
        yaw = np.random.uniform(-3.14, 3.14)
        ax = np.random.uniform(-10, 10)
        ay = np.random.uniform(-10, 10)
        az = np.random.uniform(-10, 10)
        gx = np.random.uniform(-5, 5)
        gy = np.random.uniform(-5, 5)
        gz = np.random.uniform(-5, 5)
        pressure = np.random.uniform(0, 2)
        return roll, pitch, yaw, ax, ay, az, gx, gy, gz, pressure

    def stop(self):
        self.socket.close()

class IMUGlovesPublisher:
    def __init__(self):
        self.ros_node = ros_utils.init_node("imu_gloves_publisher")
        self.publish_rate = ros_utils.load_param("publish_rate/imu", 50)
        self.rate = rospy.Rate(self.publish_rate)
        # 话题名称
        self.imu_topic = ros_utils.load_param("topics/imu/raw", "/multi_modal/imu/raw")
        # 初始化发布者
        self.imu_pub = rospy.Publisher(self.imu_topic, IMUData, queue_size=10)
        # 初始化SDK
        self.imu = IMUGlovesSDK()
        rospy.loginfo("IMU Gloves publisher initialized")

    def publish(self):
        """发布IMU数据"""
        roll, pitch, yaw, ax, ay, az, gx, gy, gz, pressure = self.imu.read_imu_data()
        imu_msg = IMUData()
        imu_msg.header.stamp = rospy.Time.now()
        imu_msg.roll = roll
        imu_msg.pitch = pitch
        imu_msg.yaw = yaw
        imu_msg.ax = ax
        imu_msg.ay = ay
        imu_msg.az = az
        imu_msg.gx = gx
        imu_msg.gy = gy
        imu_msg.gz = gz
        imu_msg.pressure = pressure
        self.imu_pub.publish(imu_msg)

    def run(self):
        while not rospy.is_shutdown():
            self.publish()
            self.rate.sleep()
        self.imu.stop()
        rospy.loginfo("IMU Gloves publisher stopped")