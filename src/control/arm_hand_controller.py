"""机械臂与灵巧手控制模块：整合控制逻辑与安全机制"""
import rospy
import numpy as np
from multi_modal_grasping.utils.ros_utils import ros_utils
from multi_modal_grasping.msg import HandControl
from sensor_msgs.msg import JointState
from geometry_msgs.msg import PoseStamped
from multi_modal_grasping.control.safety_manager import SafetyManager
from multi_modal_grasping.drivers.in_time_hand import InTimeHand
from multi_modal_grasping.drivers.rm65_arm import RM65Arm

class ArmHandController:
    def __init__(self):
        # 初始化ROS工具
        self.ros_node = ros_utils.init_node("arm_hand_controller")
        self.control_mode = ros_utils.load_param("control/mode", "auto")
        self.rate = rospy.Rate(ros_utils.load_param("publish_rate/in_time_hand", 50))

        # 初始化安全管理器
        self.safety_manager = SafetyManager()

        # 初始化硬件驱动
        self.in_time_hand = InTimeHand()
        self.rm65_arm = RM65Arm()

        # 话题名称
        self.imu_control_topic = ros_utils.load_param("topics/imu/hand_control", "/multi_modal/imu/processed/hand_control")
        self.manual_control_topic = ros_utils.load_param("topics/control/manual", "/multi_modal/control/manual")
        self.hand_joint_state_topic = ros_utils.load_param("topics/in_time_hand/joint_states", "/multi_modal/in_time_hand/joint_states")
        self.arm_pose_topic = ros_utils.load_param("topics/rm65_arm/end_effector_pose", "/multi_modal/rm65/end_effector/pose")

        # 初始化订阅者和发布者
        self.imu_control_sub = rospy.Subscriber(self.imu_control_topic, HandControl, self.imu_control_callback)
        self.manual_control_sub = rospy.Subscriber(self.manual_control_topic, HandControl, self.manual_control_callback)
        self.hand_joint_state_pub = rospy.Publisher(self.hand_joint_state_topic, JointState, queue_size=10)
        self.arm_pose_pub = rospy.Publisher(self.arm_pose_topic, PoseStamped, queue_size=10)

        rospy.loginfo(f"Arm-Hand controller initialized (mode: {self.control_mode})")

    def imu_control_callback(self, msg):
        """自动模式：IMU控制指令回调"""
        if self.control_mode != "auto":
            return
        # 安全检查
        if not self.safety_manager.check_safety(msg.joint_angles, msg.grip_force):
            rospy.logwarn("Safety check failed: IMU control command rejected")
            return
        # 执行控制
        self._control_hand(msg.joint_angles, msg.grip_force)
        self._control_arm(msg.grip_force)

    def manual_control_callback(self, msg):
        """手动模式：手动控制指令回调"""
        if self.control_mode != "manual":
            return
        # 安全检查
        if not self.safety_manager.check_safety(msg.joint_angles, msg.grip_force):
            rospy.logwarn("Safety check failed: Manual control command rejected")
            return
        # 执行控制
        self._control_hand(msg.joint_angles, msg.grip_force)
        self._control_arm_manual(msg.joint_angles[:6])  # 机械臂6关节

    def _control_hand(self, joint_angles, grip_force):
        """控制因时灵巧手"""
        self.in_time_hand.set_joint_angles(joint_angles)
        self.in_time_hand.set_grip_force(grip_force)

    def _control_arm(self, grip_force):
        """自动模式：根据握力控制机械臂末端位姿"""
        current_pose = self.rm65_arm.get_end_effector_pose()
        # 握力越大，机械臂下降越多（示例逻辑）
        current_pose.position.z -= grip_force * 0.01
        self.rm65_arm.set_end_effector_pose(current_pose)

    def _control_arm_manual(self, joint_angles):
        """手动模式：控制机械臂关节角度"""
        self.rm65_arm.set_joint_angles(joint_angles)

    def publish_state(self):
        """发布硬件当前状态"""
        # 发布灵巧手关节状态
        hand_joint_state = JointState()
        hand_joint_state.header.stamp = rospy.Time.now()
        hand_joint_state.name = [f"hand_joint_{i}" for i in range(15)]
        hand_joint_state.position = self.in_time_hand.get_joint_angles()
        hand_joint_state.effort = self.in_time_hand.get_joint_torques()
        self.hand_joint_state_pub.publish(hand_joint_state)

        # 发布机械臂末端位姿
        arm_pose = PoseStamped()
        arm_pose.header.stamp = rospy.Time.now()
        arm_pose.header.frame_id = "rm65_base"
        arm_pose.pose = self.rm65_arm.get_end_effector_pose()
        self.arm_pose_pub.publish(arm_pose)

    def run(self):
        """主循环"""
        while not rospy.is_shutdown():
            self.publish_state()
            self.rate.sleep()
        # 停止硬件
        self.in_time_hand.stop()
        self.rm65_arm.stop()
        rospy.loginfo("Arm-Hand controller stopped")