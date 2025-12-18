"""MCAP数据录制模块：订阅所有话题并保存为MCAP文件"""
import rospy
import os
from mcap_ros1.writer import Writer
from multi_modal_grasping.utils.ros_utils import ros_utils

class MCAPRecorder:
    def __init__(self):
        # 初始化ROS工具
        self.ros_node = ros_utils.init_node("mcap_recorder")
        self.save_path = ros_utils.load_param("data/save_path", "~/.ros/multi_modal_data")
        self.file_prefix = ros_utils.load_param("data/mcap_file_prefix", "grasping_data")
        self.topics = self._get_all_topics()

        # 创建保存目录
        self.save_path = os.path.expanduser(self.save_path)
        os.makedirs(self.save_path, exist_ok=True)

        # 初始化MCAP文件
        self.file_name = f"{self.file_prefix}_{rospy.Time.now().to_sec()}.mcap"
        self.file_path = os.path.join(self.save_path, self.file_name)
        self.writer = Writer(open(self.file_path, "wb"))
        self.writer.start()

        # 动态订阅所有话题
        self.subscribers = {}
        self._subscribe_topics()

        # 注册关闭回调
        rospy.on_shutdown(self._shutdown)
        rospy.loginfo(f"MCAP Recorder initialized: {self.file_path}")

    def _get_all_topics(self):
        """获取所有需要录制的话题（从参数加载）"""
        topic_type_map = ros_utils.get_topic_type_map()
        return list(topic_type_map.keys())

    def _subscribe_topics(self):
        """动态订阅话题并绑定回调"""
        topic_type_map = ros_utils.get_topic_type_map()
        for topic in self.topics:
            topic_type = topic_type_map.get(topic)
            if topic_type is None:
                rospy.logwarn(f"Unknown topic type for {topic}, skipping")
                continue
            self.subscribers[topic] = rospy.Subscriber(
                topic, topic_type, self._topic_callback, callback_args=topic
            )

    def _topic_callback(self, msg, topic):
        """话题回调：写入MCAP文件"""
        try:
            self.writer.write_message(
                topic=topic,
                msg=msg,
                timestamp=rospy.Time.now().to_nsec()  # 纳秒时间戳
            )
        except Exception as e:
            rospy.logerr(f"Error writing to MCAP: {e}")

    def _shutdown(self):
        """关闭MCAP写入器"""
        self.writer.finish()
        rospy.loginfo(f"MCAP file saved: {self.file_path}")

    def run(self):
        """主循环"""
        rospy.spin()