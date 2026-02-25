#!/usr/bin/env python3
"""
重力补偿节点
订阅关节状态/eyou/joint_states
 -> 计算重力补偿力矩 
 -> 发布到力矩控制话题/eyou/joint_torque_commands
"""

import numpy as np
import pinocchio as pin
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState


class GravityCompNode(Node):
    def __init__(self):
        super().__init__("gravity_comp_node")
        
        # URDF文件路径
        self.urdf_path = "/home/ycn/eyou_ws/src/eyou_display/urdf/eyou_arm.urdf"
        
        # 关节名称（必须与URDF中一致）
        self.joint_names = ["joint_1", "joint_2", "joint_3", "joint_4", "joint_5", "joint_6"]

        # 加载Pinocchio模型
        self.model = pin.buildModelFromUrdf(self.urdf_path)
        self.data = self.model.createData()
        
        # 当前关节位置
        self.current_positions = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
        
        # 订阅关节状态
        self.subscription = self.create_subscription(
            JointState,
            '/eyou/joint_states',
            self.joint_state_callback,
            10
        )
        
        # 发布力矩命令
        self.publisher = self.create_publisher(
            JointState,
            '/eyou/joint_torque_commands',    # /eyou/gravity_torque，若想直接控制机械臂，可发布到/eyou/joint_torque_commands
            10
        )
        
        self.get_logger().info("重力补偿节点启动")
    
    def joint_state_callback(self, msg):
        """处理关节状态消息"""
        # 检查消息是否包含所需关节
        if not set(self.joint_names).issubset(set(msg.name)):
            self.get_logger().warn("关节状态消息中缺少部分关节")
            return
        
        # 提取关节位置（弧度）
        positions = []
        for joint_name in self.joint_names:
            idx = msg.name.index(joint_name)
            positions.append(msg.position[idx])
        
        self.current_positions = positions
        
        # 计算重力补偿力矩
        self.compute_and_publish()
    
    def compute_and_publish(self):
        """计算并发布重力补偿力矩"""
        # 转换为numpy数组
        q = np.array(self.current_positions)
        
        # 计算重力补偿力矩
        tau = pin.computeGeneralizedGravity(self.model, self.data, q)
        
        # 创建力矩消息
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = self.joint_names
        msg.effort = tau.tolist()  # 力矩值（Nm）
        
        # 发布力矩命令
        self.publisher.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = GravityCompNode()
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    
    # 节点退出时发送零力矩
    zero_msg = JointState()
    zero_msg.name = node.joint_names
    zero_msg.effort = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
    node.publisher.publish(zero_msg)
    
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()