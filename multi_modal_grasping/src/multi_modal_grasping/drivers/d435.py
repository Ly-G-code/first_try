"""D435相机驱动：多相机数据读取与发布"""
import rospy
import pyrealsense2 as rs
import numpy as np
import cv2
from multi_modal_grasping.utils.ros_utils import ros_utils
from multi_modal_grasping.utils.calib_utils import load_calib_data

class D435Camera:
    """D435相机类（支持多相机）"""
    def __init__(self, serial_number=None):
        self.pipeline = rs.pipeline()
        self.config = rs.config()
        # 配置相机
        if serial_number:
            self.config.enable_device(serial_number)
        self.config.enable_stream(rs.stream.color, 640, 480, rs.format.bgr8, 30)
        self.config.enable_stream(rs.stream.depth, 640, 480, rs.format.z16, 30)
        # 启动管道
        self.profile = self.pipeline.start(self.config)
        # 对齐器（深度图对齐到RGB图）
        self.align = rs.align(rs.stream.color)

    def read(self):
        """读取RGB和深度图"""
        frames = self.pipeline.wait_for_frames()
        aligned_frames = self.align.process(frames)
        color_frame = aligned_frames.get_color_frame()
        depth_frame = aligned_frames.get_depth_frame()
        if not color_frame or not depth_frame:
            return None, None
        # 转换为numpy数组
        rgb = np.asanyarray(color_frame.get_data())
        depth = np.asanyarray(depth_frame.get_data())
        return rgb, depth

    def close(self):
        self.pipeline.stop()

class D435Publisher:
    def __init__(self):
        self.ros_node = ros_utils.init_node("d435_camera_publisher")
        self.publish_rate = ros_utils.load_param("publish_rate/d435", 10)
        self.rate = rospy.Rate(self.publish_rate)
        # 加载标定数据
        self.calib_path = ros_utils.load_param("config/calib/d435.yaml", "config/calib/d435.yaml")
        self.calib_data = load_calib_data(self.calib_path)
        # 获取多相机序列号
        self.camera_count = rospy.get_param("~camera_count", 1)
        self.serial_numbers = rospy.get_param("~serial_numbers", [])
        # 初始化相机和发布者
        self.cameras = []
        self.publishers = {}
        self._init_cameras()
        rospy.loginfo(f"D435 camera publisher initialized (count: {self.camera_count})")

    def _init_cameras(self):
        """初始化多相机和对应的发布者"""
        for i in range(self.camera_count):
            # 初始化相机
            serial = self.serial_numbers[i] if i < len(self.serial_numbers) else None
            camera = D435Camera(serial)
            self.cameras.append(camera)
            # 话题名称（带ID）
            prefix = ros_utils.load_param("topics/d435/rgb").format(id=i)
            depth_prefix = ros_utils.load_param("topics/d435/depth").format(id=i)
            pc2_prefix = ros_utils.load_param("topics/d435/point_cloud").format(id=i)
            # 初始化发布者
            self.publishers[i] = {
                "rgb": rospy.Publisher(prefix, Image, queue_size=10),
                "depth": rospy.Publisher(depth_prefix, Image, queue_size=10),
                "pc2": rospy.Publisher(pc2_prefix, PointCloud2, queue_size=10)
            }

    def publish(self):
        """发布所有相机的数据"""
        for i, camera in enumerate(self.cameras):
            rgb_img, depth_img = camera.read()
            if rgb_img is None or depth_img is None:
                rospy.logwarn(f"Failed to read D435 camera {i} data")
                continue
            # 消息头
            stamp = rospy.Time.now()
            frame_id = f"d435_camera_{i}"
            # 发布RGB
            rgb_msg = ros_utils.cv2_to_imgmsg(rgb_img)
            rgb_msg.header.stamp = stamp
            rgb_msg.header.frame_id = frame_id
            self.publishers[i]["rgb"].publish(rgb_msg)
            # 发布深度
            depth_msg = ros_utils.cv2_to_imgmsg(depth_img, "16UC1")
            depth_msg.header.stamp = stamp
            depth_msg.header.frame_id = frame_id
            self.publishers[i]["depth"].publish(depth_msg)
            # 发布点云
            pc2_msg = ros_utils.depth_to_point_cloud(depth_img, self.calib_data, frame_id, stamp)
            self.publishers[i]["pc2"].publish(pc2_msg)

    def run(self):
        while not rospy.is_shutdown():
            self.publish()
            self.rate.sleep()
        # 关闭所有相机
        for camera in self.cameras:
            camera.close()
        rospy.loginfo("D435 camera publisher stopped")