"""IMU数据处理模块：滤波、坐标系转换、控制指令映射"""
import rospy
import numpy as np
from scipy.signal import butter, filtfilt
from multi_modal_grasping.utils.ros_utils import ros_utils
from multi_modal_grasping.msg import IMUData, HandControl

class IMUProcessor:
    def __init__(self):
        # 初始化ROS工具
        self.ros_node = ros_utils.init_node("imu_processing_publisher")
        self.sampling_freq = ros_utils.load_param("publish_rate/imu", 50)
        self.cutoff_freq = ros_utils.load_param("config/hardware/imu.yaml/cutoff_freq", 5)
        self.imu_gain = ros_utils.load_param("control/imu_gain", 0.1)

        # 话题名称
        self.imu_raw_topic = ros_utils.load_param("topics/imu/raw", "/multi_modal/imu/raw")
        self.imu_forwarded_topic = ros_utils.load_param("topics/imu/forwarded", "/multi_modal/imu/forwarded")
        self.hand_control_topic = ros_utils.load_param("topics/imu/hand_control", "/multi_modal/imu/processed/hand_control")

        # 初始化订阅者和发布者
        self.imu_sub = rospy.Subscriber(self.imu_raw_topic, IMUData, self.imu_callback)
        self.imu_forwarded_pub = rospy.Publisher(self.imu_forwarded_topic, IMUData, queue_size=10)
        self.hand_control_pub = rospy.Publisher(self.hand_control_topic, HandControl, queue_size=10)

        # 低通滤波初始化
        self.b, self.a = self._butter_lowpass(self.cutoff_freq, self.sampling_freq)

        # 坐标系转换矩阵（从配置加载）
        self.transform_matrix = np.array(ros_utils.load_param("config/hardware/imu.yaml/transform_matrix", [[1,0,0],[0,1,0],[0,0,1]]))

        # 历史数据缓存（用于滤波）
        self.roll_buffer = []
        self.pitch_buffer = []
        self.yaw_buffer = []
        self.buffer_size = 10  # 缓存大小
        rospy.loginfo("IMU processor initialized")

    def _butter_lowpass(self, cutoff, fs, order=2):
        """设计二阶低通滤波器"""
        nyq = 0.5 * fs
        normal_cutoff = cutoff / nyq
        b, a = butter(order, normal_cutoff, btype="low", analog=False)
        return b, a

    def _lowpass_filter(self, data):
        """应用低通滤波"""
        return filtfilt(self.b, self.a, data)

    def imu_callback(self, msg):
        """IMU数据回调：转发+处理+发布控制指令"""
        # 1. 转发原始IMU数据
        self.imu_forwarded_pub.publish(msg)

        # 2. 提取IMU数据
        roll, pitch, yaw = msg.roll, msg.pitch, msg.yaw
        pressure = msg.pressure
        accel = np.array([msg.ax, msg.ay, msg.az])
        gyro = np.array([msg.gx, msg.gy, msg.gz])

        # 3. 缓存数据并滤波
        self.roll_buffer.append(roll)
        self.pitch_buffer.append(pitch)
        self.yaw_buffer.append(yaw)
        if len(self.roll_buffer) > self.buffer_size:
            self.roll_buffer.pop(0)
            self.pitch_buffer.pop(0)
            self.yaw_buffer.pop(0)
        if len(self.roll_buffer) < self.buffer_size:
            return  # 缓存不足时不处理

        # 应用滤波
        roll_filtered = self._lowpass_filter(np.array(self.roll_buffer))[-1]
        pitch_filtered = self._lowpass_filter(np.array(self.pitch_buffer))[-1]
        yaw_filtered = self._lowpass_filter(np.array(self.yaw_buffer))[-1]

        # 4. 坐标系转换
        pose_filtered = np.array([roll_filtered, pitch_filtered, yaw_filtered])
        pose_transformed = np.dot(self.transform_matrix, pose_filtered)

        # 5. 映射为灵巧手控制指令
        control_msg = HandControl()
        control_msg.header = msg.header
        # 映射为15个关节角度（示例：重复3次以匹配15关节）
        control_msg.joint_angles = (pose_transformed * self.imu_gain).tolist() * 5
        # 压力映射为握力（0~1）
        control_msg.grip_force = np.clip(pressure * 0.5, 0, 1)

        # 6. 发布控制指令
        self.hand_control_pub.publish(control_msg)

    def run(self):
        """主循环"""
        rospy.spin()
        rospy.loginfo("IMU processor stopped")