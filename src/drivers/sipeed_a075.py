"""Sipeed A075相机驱动：封装数据读取与发布逻辑"""
import rospy
import cv2
import numpy as np
from multi_modal_grasping.utils.ros_utils import ros_utils
from multi_modal_grasping.utils.calib_utils import load_calib_data

# 替换为实际SDK导入
# from sipeed_a075_sdk import SipeedCamera as RealSipeedCamera
class SipeedCamera:
    """模拟Sipeed A075相机SDK（实际使用时替换为真实SDK）"""
    def __init__(self):
        self.cap = cv2.VideoCapture(0)  # 模拟相机（替换为真实SDK初始化）
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)

    def read(self):
        """读取RGB和深度图（模拟，实际SDK需修改）"""
        ret, rgb = self.cap.read()
        depth = np.random.randint(0, 1000, (480, 640), dtype=np.uint16)  # 模拟深度图
        return rgb, depth

    def close(self):
        self.cap.release()

class SipeedPublisher:
    def __init__(self):
        # 初始化ROS工具
        self.ros_node = ros_utils.init_node("sipeed_camera_publisher")
        self.publish_rate = ros_utils.load_param("publish_rate/sipeed", 10)
        self.rate = rospy.Rate(self.publish_rate)

        # 加载相机标定数据
        self.calib_path = ros_utils.load_param("config/calib/sipeed_a075.yaml", "config/calib/sipeed_a075.yaml")
        self.calib_data = load_calib_data(self.calib_path)

        # 话题名称
        self.rgb_topic = ros_utils.load_param("topics/sipeed/rgb", "/multi_modal/sipeed/rgb/image_raw")
        self.depth_topic = ros_utils.load_param("topics/sipeed/depth", "/multi_modal/sipeed/depth/image_raw")
        self.pc2_topic = ros_utils.load_param("topics/sipeed/point_cloud", "/multi_modal/sipeed/point_cloud2")

        # 初始化发布者
        self.rgb_pub = rospy.Publisher(self.rgb_topic, Image, queue_size=10)
        self.depth_pub = rospy.Publisher(self.depth_topic, Image, queue_size=10)
        self.pc2_pub = rospy.Publisher(self.pc2_topic, PointCloud2, queue_size=10)

        # 初始化相机
        self.camera = SipeedCamera()
        rospy.loginfo("Sipeed A075 camera publisher initialized")

    def publish(self):
        """发布RGB、深度图、点云"""
        try:
            # 读取相机数据
            rgb_img, depth_img = self.camera.read()
            if rgb_img is None or depth_img is None:
                rospy.logwarn("Failed to read Sipeed camera data")
                return

            # 构建消息头
            stamp = rospy.Time.now()
            frame_id = "sipeed_camera"

            # 发布RGB图像
            rgb_msg = ros_utils.cv2_to_imgmsg(rgb_img)
            rgb_msg.header.stamp = stamp
            rgb_msg.header.frame_id = frame_id
            self.rgb_pub.publish(rgb_msg)

            # 发布深度图像
            depth_msg = ros_utils.cv2_to_imgmsg(depth_img, "16UC1")
            depth_msg.header.stamp = stamp
            depth_msg.header.frame_id = frame_id
            self.depth_pub.publish(depth_msg)

            # 发布点云
            pc2_msg = ros_utils.depth_to_point_cloud(depth_img, self.calib_data, frame_id, stamp)
            self.pc2_pub.publish(pc2_msg)

        except Exception as e:
            rospy.logerr(f"Error publishing Sipeed data: {e}")

    def run(self):
        """主循环"""
        while not rospy.is_shutdown():
            self.publish()
            self.rate.sleep()
        self.camera.close()
        rospy.loginfo("Sipeed A075 camera publisher stopped")