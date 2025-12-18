#!/usr/bin/env python3
"""模型训练节点入口"""
from multi_modal_grasping.model.imitation_learning import ImitationLearner
from multi_modal_grasping.model.reinforcement_learning import ReinforcementLearner
import rospy

def main():
    # 选择训练类型（模仿学习/强化学习）
    train_type = rospy.get_param("model/train_type", "imitation")
    if train_type == "imitation":
        learner = ImitationLearner()
        learner.run()
    elif train_type == "reinforcement":
        learner = ReinforcementLearner()
        learner.run()
    else:
        rospy.logerr(f"Unknown train type: {train_type}")

if __name__ == "__main__":
    main()