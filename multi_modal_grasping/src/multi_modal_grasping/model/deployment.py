"""模型部署模块：将训练好的模型部署为ROS服务"""
import rospy
import torch
import numpy as np
from rospy import Service, ServiceProxy
from multi_modal_grasping.srv import InferenceService, InferenceServiceResponse
from multi_modal_grasping.utils.ros_utils import ros_utils
from multi_modal_grasping.model.imitation_learning import ImitationLearningModel

class ModelDeployment:
    def __init__(self):
        self.ros_node = ros_utils.init_node("model_deployment")
        # 加载模型参数
        self.input_dim = ros_utils.load_param("model/input_dim", 2048)
        self.output_dim = ros_utils.load_param("model/output_dim", 15)
        self.model_path = ros_utils.load_param("model/model_path", "imitation_model_epoch_100.pth")
        # 初始化模型
        self.device = torch.device("cuda" if torch.cuda.is_available() else "cpu")
        self.model = ImitationLearningModel(self.input_dim, self.output_dim).to(self.device)
        self.model.load_state_dict(torch.load(self.model_path, map_location=self.device))
        self.model.eval()
        # 创建ROS服务
        self.service = Service("/multi_modal/inference/service", InferenceService, self.inference_service)
        rospy.loginfo(f"Model Deployment initialized (service: /multi_modal/inference/service)")

    def inference_service(self, req):
        """推理服务回调"""
        # 解析请求数据
        input_data = np.array(req.input_data)
        # 推理
        input_tensor = torch.tensor(input_data, dtype=torch.float32).unsqueeze(0).to(self.device)
        with torch.no_grad():
            output = self.model(input_tensor)
        output_np = output.squeeze().cpu().numpy()
        # 构建响应
        res = InferenceServiceResponse()
        res.output_data = output_np.tolist()
        return res

    def run(self):
        """主循环"""
        rospy.spin()
        rospy.loginfo("Model Deployment stopped")