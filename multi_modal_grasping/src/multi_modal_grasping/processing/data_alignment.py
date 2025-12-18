"""数据对齐模块：多传感器时间戳对齐"""
import rospy
import numpy as np
import pandas as pd
from mcap_ros1.reader import read_messages
from multi_modal_grasping.utils.ros_utils import ros_utils
from multi_modal_grasping.utils.io_utils import create_dir

class DataAligner:
    def __init__(self):
        self.ros_node = ros_utils.init_node("data_alignment_node")
        self.mcap_path = ros_utils.load_param("data/save_path", "~/.ros/multi_modal_data")
        self.output_path = ros_utils.load_param("data/save_path", "~/.ros/multi_modal_data/aligned")
        self.time_step = 0.01  # 10ms对齐步长
        self.topics = ros_utils.get_topic_type_map().keys()
        create_dir(self.output_path)
        rospy.loginfo("Data Aligner initialized")

    def load_mcap_data(self, mcap_file):
        """加载MCAP文件中的数据，按话题和时间戳存储"""
        data = {topic: {"timestamps": [], "messages": []} for topic in self.topics}
        for msg in read_messages(mcap_file):
            if msg.topic in data:
                timestamp = msg.timestamp / 1e9  # 纳秒转秒
                data[msg.topic]["timestamps"].append(timestamp)
                data[msg.topic]["messages"].append(msg.message)
        # 转换为numpy数组
        for topic in data:
            data[topic]["timestamps"] = np.array(data[topic]["timestamps"])
        return data

    def align_data(self, data):
        """时间戳对齐：最近邻插值"""
        # 获取全局时间范围
        all_timestamps = []
        for topic in data:
            all_timestamps.extend(data[topic]["timestamps"])
        start_time = np.min(all_timestamps)
        end_time = np.max(all_timestamps)
        # 生成对齐的时间轴
        aligned_timestamps = np.arange(start_time, end_time, self.time_step)
        aligned_data = {"timestamps": aligned_timestamps}
        # 对每个话题进行对齐
        for topic in data:
            if len(data[topic]["timestamps"]) == 0:
                continue
            # 最近邻索引
            indices = np.searchsorted(data[topic]["timestamps"], aligned_timestamps)
            # 处理边界
            indices = np.clip(indices, 1, len(data[topic]["timestamps"]) - 1)
            # 获取对齐后的消息
            aligned_messages = [data[topic]["messages"][i] for i in indices]
            aligned_data[topic] = aligned_messages
        return aligned_data

    def save_aligned_data(self, aligned_data):
        """保存对齐后的数据（示例：保存为CSV，实际可按需求保存）"""
        df = pd.DataFrame(aligned_data["timestamps"], columns=["timestamp"])
        # 提取关键数据（示例：仅提取部分字段）
        for topic in self.topics:
            if topic in aligned_data and len(aligned_data[topic]) > 0:
                # 需根据消息类型提取字段
                df[topic] = [str(msg) for msg in aligned_data[topic]]
        df.to_csv(f"{self.output_path}/aligned_data.csv", index=False)
        rospy.loginfo(f"Aligned data saved to {self.output_path}/aligned_data.csv")

    def run(self):
        """处理所有MCAP文件"""
        import os
        mcap_files = [f for f in os.listdir(self.mcap_path) if f.endswith(".mcap")]
        for mcap_file in mcap_files:
            mcap_path = os.path.join(self.mcap_path, mcap_file)
            rospy.loginfo(f"Processing MCAP file: {mcap_path}")
            data = self.load_mcap_data(mcap_path)
            aligned_data = self.align_data(data)
            self.save_aligned_data(aligned_data)
        rospy.loginfo("Data alignment completed")