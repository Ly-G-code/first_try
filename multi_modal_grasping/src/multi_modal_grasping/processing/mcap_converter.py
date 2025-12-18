"""MCAP转Lerobot数据集模块"""
import rospy
import os
import numpy as np
from mcap_ros1.reader import read_messages
from lerobot.common.datasets import write_lerobot_dataset
from multi_modal_grasping.utils.ros_utils import ros_utils
from multi_modal_grasping.utils.io_utils import create_dir

class MCAP2LerobotConverter:
    def __init__(self):
        self.ros_node = ros_utils.init_node("mcap_converter_node")
        self.mcap_path = ros_utils.load_param("data/save_path", "~/.ros/multi_modal_data")
        self.output_path = ros_utils.load_param("model/dataset_path", "~/.ros/multi_modal_data/lerobot_dataset")
        create_dir(self.output_path)
        rospy.loginfo("MCAP to Lerobot converter initialized")

    def extract_data(self, mcap_file):
        """从MCAP文件提取多模态数据"""
        data = {
            "rgb": [],
            "depth": [],
            "imu": [],
            "joint_states": [],
            "hand_control": [],
            "timestamps": []
        }
        # 临时存储数据（按时间戳）
        temp_data = {}
        for msg in read_messages(mcap_file):
            timestamp = msg.timestamp / 1e9  # 纳秒转秒
            temp_data[timestamp] = temp_data.get(timestamp, {})
            # 提取RGB
            if msg.topic == ros_utils.load_param("topics/sipeed/rgb"):
                from cv_bridge import CvBridge
                bridge = CvBridge()
                rgb = bridge.imgmsg_to_cv2(msg.message, "bgr8")
                temp_data[timestamp]["rgb"] = rgb
            # 提取深度
            elif msg.topic == ros_utils.load_param("topics/sipeed/depth"):
                from cv_bridge import CvBridge
                bridge = CvBridge()
                depth = bridge.imgmsg_to_cv2(msg.message, "16UC1")
                temp_data[timestamp]["depth"] = depth
            # 提取IMU
            elif msg.topic == ros_utils.load_param("topics/imu/raw"):
                imu = np.array([
                    msg.message.roll, msg.message.pitch, msg.message.yaw,
                    msg.message.ax, msg.message.ay, msg.message.az,
                    msg.message.gx, msg.message.gy, msg.message.gz,
                    msg.message.pressure
                ])
                temp_data[timestamp]["imu"] = imu
            # 提取关节状态
            elif msg.topic == ros_utils.load_param("topics/in_time_hand/joint_states"):
                joint = np.array(msg.message.position)
                temp_data[timestamp]["joint_states"] = joint
            # 提取控制指令
            elif msg.topic == ros_utils.load_param("topics/imu/hand_control"):
                control = np.array(msg.message.joint_angles + [msg.message.grip_force])
                temp_data[timestamp]["hand_control"] = control
        # 整理数据（确保长度一致）
        timestamps = sorted(temp_data.keys())
        for ts in timestamps:
            if all(key in temp_data[ts] for key in ["rgb", "depth", "imu", "joint_states", "hand_control"]):
                data["rgb"].append(temp_data[ts]["rgb"])
                data["depth"].append(temp_data[ts]["depth"])
                data["imu"].append(temp_data[ts]["imu"])
                data["joint_states"].append(temp_data[ts]["joint_states"])
                data["hand_control"].append(temp_data[ts]["hand_control"])
                data["timestamps"].append(ts)
        # 转换为numpy数组
        for key in data:
            data[key] = np.array(data[key])
        return data

    def convert(self):
        """转换所有MCAP文件"""
        mcap_files = [f for f in os.listdir(self.mcap_path) if f.endswith(".mcap")]
        if not mcap_files:
            rospy.logwarn("No MCAP files found in {}".format(self.mcap_path))
            return
        # 合并所有MCAP文件的数据
        all_data = {
            "rgb": [],
            "depth": [],
            "imu": [],
            "joint_states": [],
            "hand_control": [],
            "timestamps": []
        }
        for mcap_file in mcap_files:
            mcap_path = os.path.join(self.mcap_path, mcap_file)
            rospy.loginfo("Extracting data from {}".format(mcap_path))
            data = self.extract_data(mcap_path)
            for key in all_data:
                all_data[key].extend(data[key])
        # 转换为numpy数组
        for key in all_data:
            all_data[key] = np.array(all_data[key])
        # 写入Lerobot数据集
        rospy.loginfo("Writing Lerobot dataset to {}".format(self.output_path))
        write_lerobot_dataset(
            self.output_path,
            observations={
                "rgb": all_data["rgb"],
                "depth": all_data["depth"],
                "imu": all_data["imu"],
                "joint_states": all_data["joint_states"]
            },
            actions=all_data["hand_control"],
            timestamps=all_data["timestamps"]
        )
        rospy.loginfo("MCAP to Lerobot conversion completed")

    def run(self):
        self.convert()