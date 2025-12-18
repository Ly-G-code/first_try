"""ROS工具类：封装消息处理、参数加载、时间同步等通用逻辑"""
import rospy
import cv2
import numpy as np
from sensor_msgs.msg import Image, PointCloud2, PointField
from sensor_msgs import point_cloud2
from cv_bridge import CvBridge, CvBridgeError
import yaml

class ROSUtils:
    _instance = None  # 单例模式，避免重复初始化

    def __init__(self):
        if ROSUtils._instance is not None:
            raise Exception("ROSUtils is a singleton class!")
        ROSUtils._instance = self
        self.bridge = CvBridge()
        self.node_initialized = False

    @staticmethod
    def get_instance():
        if ROSUtils._instance is None:
            ROSUtils()
        return ROSUtils._instance

    def init_node(self, node_name, anonymous=True):
        """初始化ROS节点（全局唯一）"""
        if not self.node_initialized:
            rospy.init_node(node_name, anonymous=anonymous)
            self.node_initialized = True
        return rospy

    def load_param(self, param_name, default=None):
        """加载ROS参数（支持嵌套YAML）"""
        try:
            return rospy.get_param(param_name, default)
        except KeyError:
            rospy.logwarn(f"Parameter {param_name} not found, using default: {default}")
            return default

    def load_yaml(self, file_path):
        """加载YAML配置文件"""
        with open(file_path, 'r') as f:
            return yaml.safe_load(f)

    def cv2_to_imgmsg(self, cv_img, encoding="bgr8"):
        """OpenCV图像转ROS Image消息"""
        try:
            return self.bridge.cv2_to_imgmsg(cv_img, encoding)
        except CvBridgeError as e:
            rospy.logerr(f"CV Bridge error: {e}")
            return None

    def imgmsg_to_cv2(self, img_msg, encoding="bgr8"):
        """ROS Image消息转OpenCV图像"""
        try:
            return self.bridge.imgmsg_to_cv2(img_msg, encoding)
        except CvBridgeError as e:
            rospy.logerr(f"CV Bridge error: {e}")
            return None

    def depth_to_point_cloud(self, depth_img, calib_data, frame_id="camera", stamp=None):
        """深度图转ROS PointCloud2消息（封装通用逻辑）"""
        fx = calib_data["fx"]
        fy = calib_data["fy"]
        cx = calib_data["cx"]
        cy = calib_data["cy"]
        height, width = depth_img.shape
        points = []

        # 遍历深度图生成点云
        for v in range(height):
            for u in range(width):
                z = depth_img[v, u] / 1000.0  # 转换为米（mm→m）
                if z <= 0:  # 过滤无效深度
                    continue
                x = (u - cx) * z / fx
                y = (v - cy) * z / fy
                points.append([x, y, z, 255])  # XYZ + 占位RGBA

        # 构建PointCloud2消息
        header = rospy.Header()
        header.stamp = stamp if stamp else rospy.Time.now()
        header.frame_id = frame_id
        fields = [
            PointField("x", 0, PointField.FLOAT32, 1),
            PointField("y", 4, PointField.FLOAT32, 1),
            PointField("z", 8, PointField.FLOAT32, 1),
            PointField("rgba", 12, PointField.UINT32, 1),
        ]
        return point_cloud2.create_cloud(header, fields, points)

    def get_topic_type_map(self):
        """返回话题类型映射（全局统一）"""
        from sensor_msgs.msg import JointState
        from geometry_msgs.msg import PoseStamped
        from multi_modal_grasping.msg import InTimeHand, IMUData, HandControl
        return {
            self.load_param("topics/sipeed/rgb"): Image,
            self.load_param("topics/sipeed/depth"): Image,
            self.load_param("topics/sipeed/point_cloud"): PointCloud2,
            self.load_param("topics/in_time_hand/sensor_data"): InTimeHand,
            self.load_param("topics/rm65_arm/end_effector_pose"): PoseStamped,
            self.load_param("topics/imu/raw"): IMUData,
            self.load_param("topics/imu/hand_control"): HandControl,
            self.load_param("topics/in_time_hand/joint_states"): JointState,
            self.load_param("topics/rm65_arm/joint_states"): JointState,
        }

# 全局工具实例
ros_utils = ROSUtils.get_instance()