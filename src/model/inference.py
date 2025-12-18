"""模型推理模块：加载预训练模型并执行推理"""
import rospy
import numpy as np
import torch
from multi_modal_grasping.utils.ros_utils import ros_utils
from multi_modal_grasping.model.imitation_learning import ImitationLearningModel

class ModelInference:
    def __init__(self):
        self.ros_node = ros_utils.init_node("model_inference")
        # 加载模型参数
        self.input_dim = ros_utils.load_param("model/input_dim", 2048)
        self.output_dim = ros_utils.load_param("model/output_dim", 15)
        self.model_path = ros_utils.load_param("model/model_path", "imitation_model_epoch_100.pth")
        # 初始化模型
        self.device = torch.device("cuda" if torch.cuda.is_available() else "cpu")
        self.model = ImitationLearningModel(self.input_dim, self.output_dim).to(self.device)
        # 加载预训练权重
        self.model.load_state_dict(torch.load(self.model_path, map_location=self.device))
        self.model.eval()
        # 订阅输入话题（多模态数据）
        self.input_data = None
        self.sub = rospy.Subscriber("/multi_modal/inference/input", "sensor_msgs/PointCloud2", self.input_callback)  # 示例话题
        # 发布推理结果
        self.pub = rospy.Publisher("/multi_modal/inference/output", "multi_modal_grasping/HandControl", queue_size=10)
        rospy.loginfo(f"Model Inference initialized (model: {self.model_path})")

    def input_callback(self, msg):
        """输入数据回调"""
        # 处理输入数据（示例：转换为numpy数组）
        self.input_data = np.random.rand(self.input_dim)  # 实际需解析msg

    def infer(self):
        """执行推理"""
        if self.input_data is None:
            return None
        # 数据预处理
        input_tensor = torch.tensor(self.input_data, dtype=torch.float32).unsqueeze(0).to(self.device)
        # 推理
        with torch.no_grad():
            output = self.model(input_tensor)
        # 数据后处理
        output_np = output.squeeze().cpu().numpy()
        return output_np

    def run(self):
        """主循环"""
        rate = rospy.Rate(10)
        while not rospy.is_shutdown():
            output = self.infer()
            if output is not None:
                # 发布推理结果
                from multi_modal_grasping.msg import HandControl
                msg = HandControl()
                msg.header.stamp = rospy.Time.now()
                msg.joint_angles = output[:15].tolist()
                msg.grip_force = float(output[-1]) if len(output) > 15 else 0.0
                self.pub.publish(msg)
            rate.sleep()
        rospy.loginfo("Model Inference stopped")