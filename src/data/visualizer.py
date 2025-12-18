"""数据可视化与标注模块：实时可视化、离线标注"""
import rospy
import cv2
import numpy as np
import open3d as o3d
import matplotlib.pyplot as plt
from multi_modal_grasping.utils.ros_utils import ros_utils
from sensor_msgs.msg import Image, PointCloud2
from multi_modal_grasping.msg import InTimeHand, IMUData, HandControl

class DataVisualizer:
    def __init__(self):
        self.ros_node = ros_utils.init_node("data_visualizer")
        # 订阅话题
        self.rgb_sub = rospy.Subscriber(ros_utils.load_param("topics/sipeed/rgb"), Image, self.rgb_callback)
        self.depth_sub = rospy.Subscriber(ros_utils.load_param("topics/sipeed/depth"), Image, self.depth_callback)
        self.pc2_sub = rospy.Subscriber(ros_utils.load_param("topics/sipeed/point_cloud"), PointCloud2, self.pc2_callback)
        self.imu_sub = rospy.Subscriber(ros_utils.load_param("topics/imu/raw"), IMUData, self.imu_callback)
        self.hand_sub = rospy.Subscriber(ros_utils.load_param("topics/in_time_hand/sensor_data"), InTimeHand, self.hand_callback)
        # 存储最新数据
        self.latest_rgb = None
        self.latest_depth = None
        self.latest_pc2 = None
        self.latest_imu = None
        self.latest_hand = None
        # 初始化可视化窗口
        plt.ion()
        self.fig, self.axes = plt.subplots(2, 2, figsize=(12, 8))
        self.imu_lines = {}
        self.hand_lines = {}
        rospy.loginfo("Data Visualizer initialized")

    def rgb_callback(self, msg):
        """RGB图像回调"""
        self.latest_rgb = ros_utils.imgmsg_to_cv2(msg)

    def depth_callback(self, msg):
        """深度图像回调"""
        self.latest_depth = ros_utils.imgmsg_to_cv2(msg, "16UC1")

    def pc2_callback(self, msg):
        """点云回调"""
        from multi_modal_grasping.processing.point_cloud import point_cloud2_to_open3d
        self.latest_pc2 = point_cloud2_to_open3d(msg)

    def imu_callback(self, msg):
        """IMU数据回调"""
        self.latest_imu = msg

    def hand_callback(self, msg):
        """灵巧手数据回调"""
        self.latest_hand = msg

    def visualize_rgb_depth(self):
        """可视化RGB和深度图"""
        if self.latest_rgb is not None:
            cv2.imshow("RGB Image", self.latest_rgb)
        if self.latest_depth is not None:
            # 深度图归一化显示
            depth_norm = cv2.normalize(self.latest_depth, None, 0, 255, cv2.NORM_MINMAX).astype(np.uint8)
            cv2.imshow("Depth Image", depth_norm)
        cv2.waitKey(1)

    def visualize_imu(self):
        """可视化IMU数据"""
        if self.latest_imu is None:
            return
        # 提取IMU数据
        imu_data = [
            self.latest_imu.roll, self.latest_imu.pitch, self.latest_imu.yaw,
            self.latest_imu.ax, self.latest_imu.ay, self.latest_imu.az
        ]
        labels = ["Roll", "Pitch", "Yaw", "Ax", "Ay", "Az"]
        # 初始化线条
        if not self.imu_lines:
            for i, label in enumerate(labels):
                line, = self.axes[0, 0].plot([], [], label=label)
                self.imu_lines[label] = line
            self.axes[0, 0].legend()
            self.axes[0, 0].set_title("IMU Data")
        # 更新数据
        for i, label in enumerate(labels):
            x = np.append(self.imu_lines[label].get_xdata(), rospy.get_time())
            y = np.append(self.imu_lines[label].get_ydata(), imu_data[i])
            self.imu_lines[label].set_data(x, y)
        # 自动缩放
        self.axes[0, 0].relim()
        self.axes[0, 0].autoscale_view()

    def visualize_hand_data(self):
        """可视化灵巧手数据"""
        if self.latest_hand is None:
            return
        # 提取关节位置
        joint_data = self.latest_hand.joint_position[:6]  # 显示前6个关节
        labels = [f"Joint {i}" for i in range(6)]
        # 初始化线条
        if not self.hand_lines:
            for i, label in enumerate(labels):
                line, = self.axes[0, 1].plot([], [], label=label)
                self.hand_lines[label] = line
            self.axes[0, 1].legend()
            self.axes[0, 1].set_title("Hand Joint Position")
        # 更新数据
        for i, label in enumerate(labels):
            x = np.append(self.hand_lines[label].get_xdata(), rospy.get_time())
            y = np.append(self.hand_lines[label].get_ydata(), joint_data[i])
            self.hand_lines[label].set_data(x, y)
        # 自动缩放
        self.axes[0, 1].relim()
        self.axes[0, 1].autoscale_view()

    def visualize_point_cloud(self):
        """可视化点云"""
        if self.latest_pc2 is not None:
            o3d.visualization.draw_geometries([self.latest_pc2], window_name="Point Cloud", width=640, height=480)

    def run(self):
        """主循环"""
        rate = rospy.Rate(10)
        while not rospy.is_shutdown():
            self.visualize_rgb_depth()
            self.visualize_imu()
            self.visualize_hand_data()
            self.fig.canvas.draw()
            self.fig.canvas.flush_events()
            rate.sleep()
        cv2.destroyAllWindows()
        plt.ioff()
        rospy.loginfo("Data Visualizer stopped")