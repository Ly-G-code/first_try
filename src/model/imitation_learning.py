"""模仿学习模块：整合数据集加载、模型训练、保存"""
import rospy
import numpy as np
import torch
import torch.nn as nn
import torch.optim as optim
from torch.utils.data import Dataset, DataLoader
import lerobot
from multi_modal_grasping.utils.ros_utils import ros_utils

# 定义模仿学习模型（整合CNN+MLP，支持多模态输入）
class ImitationLearningModel(nn.Module):
    def __init__(self, input_dim, output_dim, hidden_dim=256):
        super().__init__()
        self.mlp = nn.Sequential(
            nn.Linear(input_dim, hidden_dim),
            nn.ReLU(),
            nn.Linear(hidden_dim, hidden_dim),
            nn.ReLU(),
            nn.Linear(hidden_dim, output_dim)
        )

    def forward(self, x):
        return self.mlp(x)

# Lerobot数据集封装
class LerobotDataset(Dataset):
    def __init__(self, dataset_path):
        self.dataset = lerobot.load_dataset(dataset_path)
        self.input_keys = ["rgb", "depth", "imu", "joint_states"]
        self.output_key = "hand_control"

    def __len__(self):
        return len(self.dataset)

    def __getitem__(self, idx):
        """加载多模态输入并拼接"""
        data = self.dataset[idx]
        input_list = []

        # 处理RGB图像（展平）
        if "rgb" in self.input_keys:
            rgb = torch.tensor(data["rgb"], dtype=torch.float32) / 255.0
            input_list.append(rgb.flatten())

        # 处理深度图（归一化+展平）
        if "depth" in self.input_keys:
            depth = torch.tensor(data["depth"], dtype=torch.float32) / 1000.0
            input_list.append(depth.flatten())

        # 处理IMU数据
        if "imu" in self.input_keys:
            imu = torch.tensor(data["imu"], dtype=torch.float32)
            input_list.append(imu)

        # 处理关节状态
        if "joint_states" in self.input_keys:
            joint = torch.tensor(data["joint_states"], dtype=torch.float32)
            input_list.append(joint)

        # 拼接输入
        x = torch.cat(input_list, dim=0)
        # 输出控制指令
        y = torch.tensor(data[self.output_key], dtype=torch.float32)
        return x, y

class ImitationLearner:
    def __init__(self):
        # 初始化ROS工具
        self.ros_node = ros_utils.init_node("imitation_learning_trainer")
        self.device = torch.device("cuda" if torch.cuda.is_available() else "cpu")

        # 加载训练参数
        self.dataset_path = ros_utils.load_param("model/dataset_path", "~/.ros/multi_modal_data/lerobot_dataset")
        self.input_dim = ros_utils.load_param("model/input_dim", 2048)
        self.output_dim = ros_utils.load_param("model/output_dim", 15)
        self.batch_size = ros_utils.load_param("model/batch_size", 32)
        self.lr = ros_utils.load_param("model/lr", 0.0001)
        self.epochs = ros_utils.load_param("model/epochs", 100)

        # 初始化数据集和数据加载器
        self.dataset = LerobotDataset(self.dataset_path)
        self.dataloader = DataLoader(self.dataset, batch_size=self.batch_size, shuffle=True)

        # 初始化模型、损失函数、优化器
        self.model = ImitationLearningModel(self.input_dim, self.output_dim).to(self.device)
        self.criterion = nn.MSELoss()
        self.optimizer = optim.Adam(self.model.parameters(), lr=self.lr)

        rospy.loginfo(f"Imitation Learning initialized (device: {self.device})")

    def train(self):
        """训练主循环"""
        self.model.train()
        for epoch in range(self.epochs):
            total_loss = 0.0
            for batch_idx, (x, y) in enumerate(self.dataloader):
                x, y = x.to(self.device), y.to(self.device)

                # 前向传播
                pred = self.model(x)
                loss = self.criterion(pred, y)

                # 反向传播
                self.optimizer.zero_grad()
                loss.backward()
                self.optimizer.step()

                total_loss += loss.item() * x.size(0)

            # 计算平均损失
            avg_loss = total_loss / len(self.dataset)
            rospy.loginfo(f"Epoch [{epoch+1}/{self.epochs}], Loss: {avg_loss:.6f}")

            # 每10个epoch保存模型
            if (epoch + 1) % 10 == 0:
                model_path = os.path.join(self.dataset_path, f"imitation_model_epoch_{epoch+1}.pth")
                torch.save(self.model.state_dict(), model_path)
                rospy.loginfo(f"Model saved to {model_path}")

        rospy.loginfo("Imitation Learning training completed")

    def run(self):
        """启动训练"""
        self.train()