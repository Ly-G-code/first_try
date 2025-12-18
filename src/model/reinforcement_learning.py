"""强化学习模块：PPO算法训练灵巧手控制"""
import rospy
import numpy as np
import torch
import torch.nn as nn
import torch.optim as optim
from torch.distributions import Categorical
from multi_modal_grasping.utils.ros_utils import ros_utils

# 策略网络
class PolicyNet(nn.Module):
    def __init__(self, input_dim, output_dim, hidden_dim=256):
        super().__init__()
        self.fc1 = nn.Linear(input_dim, hidden_dim)
        self.fc2 = nn.Linear(hidden_dim, hidden_dim)
        self.fc3 = nn.Linear(hidden_dim, output_dim)
        self.relu = nn.ReLU()

    def forward(self, x):
        x = self.relu(self.fc1(x))
        x = self.relu(self.fc2(x))
        x = self.fc3(x)
        return torch.softmax(x, dim=-1)

# 价值网络
class ValueNet(nn.Module):
    def __init__(self, input_dim, hidden_dim=256):
        super().__init__()
        self.fc1 = nn.Linear(input_dim, hidden_dim)
        self.fc2 = nn.Linear(hidden_dim, hidden_dim)
        self.fc3 = nn.Linear(hidden_dim, 1)
        self.relu = nn.ReLU()

    def forward(self, x):
        x = self.relu(self.fc1(x))
        x = self.relu(self.fc2(x))
        x = self.fc3(x)
        return x

class PPO:
    def __init__(self, input_dim, output_dim, lr=3e-4, gamma=0.99, clip_eps=0.2):
        self.policy_net = PolicyNet(input_dim, output_dim)
        self.value_net = ValueNet(input_dim)
        self.policy_optimizer = optim.Adam(self.policy_net.parameters(), lr=lr)
        self.value_optimizer = optim.Adam(self.value_net.parameters(), lr=lr)
        self.gamma = gamma
        self.clip_eps = clip_eps
        self.device = torch.device("cuda" if torch.cuda.is_available() else "cpu")
        self.policy_net.to(self.device)
        self.value_net.to(self.device)

    def select_action(self, state):
        """选择动作"""
        state = torch.tensor(state, dtype=torch.float32).to(self.device)
        probs = self.policy_net(state)
        dist = Categorical(probs)
        action = dist.sample()
        log_prob = dist.log_prob(action)
        return action.item(), log_prob.item()

    def compute_returns(self, rewards, dones):
        """计算折扣回报"""
        returns = []
        R = 0
        for r, done in zip(reversed(rewards), reversed(dones)):
            R = r + self.gamma * R * (1 - done)
            returns.insert(0, R)
        returns = torch.tensor(returns, dtype=torch.float32).to(self.device)
        returns = (returns - returns.mean()) / (returns.std() + 1e-8)
        return returns

    def update(self, states, actions, log_probs, rewards, dones):
        """更新策略和价值网络"""
        states = torch.tensor(states, dtype=torch.float32).to(self.device)
        actions = torch.tensor(actions, dtype=torch.int64).to(self.device)
        old_log_probs = torch.tensor(log_probs, dtype=torch.float32).to(self.device)
        returns = self.compute_returns(rewards, dones)

        # 策略更新
        for _ in range(10):
            probs = self.policy_net(states)
            dist = Categorical(probs)
            new_log_probs = dist.log_prob(actions)
            ratio = torch.exp(new_log_probs - old_log_probs)
            surr1 = ratio * returns
            surr2 = torch.clamp(ratio, 1 - self.clip_eps, 1 + self.clip_eps) * returns
            policy_loss = -torch.min(surr1, surr2).mean()

            self.policy_optimizer.zero_grad()
            policy_loss.backward()
            self.policy_optimizer.step()

        # 价值更新
        for _ in range(10):
            values = self.value_net(states).squeeze()
            value_loss = nn.MSELoss()(values, returns)

            self.value_optimizer.zero_grad()
            value_loss.backward()
            self.value_optimizer.step()

class ReinforcementLearner:
    def __init__(self):
        self.ros_node = ros_utils.init_node("reinforcement_learning_trainer")
        self.input_dim = ros_utils.load_param("model/input_dim", 2048)
        self.output_dim = ros_utils.load_param("model/output_dim", 15)
        self.ppo = PPO(self.input_dim, self.output_dim)
        self.episodes = ros_utils.load_param("model/epochs", 100)
        rospy.loginfo("Reinforcement Learning (PPO) initialized")

    def collect_data(self):
        """收集训练数据（模拟）"""
        states = []
        actions = []
        log_probs = []
        rewards = []
        dones = []
        # 模拟_episode（实际需与环境交互）
        for _ in range(100):
            state = np.random.rand(self.input_dim)
            action, log_prob = self.ppo.select_action(state)
            reward = np.random.uniform(-1, 1)
            done = np.random.choice([0, 1], p=[0.9, 0.1])
            states.append(state)
            actions.append(action)
            log_probs.append(log_prob)
            rewards.append(reward)
            dones.append(done)
            if done:
                break
        return states, actions, log_probs, rewards, dones

    def train(self):
        """训练主循环"""
        for episode in range(self.episodes):
            states, actions, log_probs, rewards, dones = self.collect_data()
            self.ppo.update(states, actions, log_probs, rewards, dones)
            total_reward = sum(rewards)
            rospy.loginfo(f"Episode [{episode+1}/{self.episodes}], Total Reward: {total_reward:.2f}")
            # 保存模型
            if (episode + 1) % 10 == 0:
                torch.save(self.ppo.policy_net.state_dict(), f"ppo_policy_{episode+1}.pth")
                torch.save(self.ppo.value_net.state_dict(), f"ppo_value_{episode+1}.pth")
        rospy.loginfo("Reinforcement Learning training completed")

    def run(self):
        self.train()