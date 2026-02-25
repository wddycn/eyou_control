#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
import numpy as np
import time


class EyouImpedanceHoldController(Node):

    def __init__(self):
        super().__init__('eyou_impedance_node_test')

        # ================= 参数 =================
        self.declare_parameter('K',  [15.0, 20.0, 2.0, 0.0, 0.0])  # 弹簧刚度
        self.declare_parameter('B',  [0.1, 0.1, 0.03, 0.0, 0.0])   # 永久阻尼
        # tau_limit：阻抗力矩的限幅（不含重力补偿），是动态限幅的核心基准
        self.declare_parameter('tau_limit', [1.5, 1.5, 1.0, 0.0, 0.0])  
        self.declare_parameter('command_timeout', 1.0)

        self.K = np.array(self.get_parameter('K').value, dtype=float)
        self.B = np.array(self.get_parameter('B').value, dtype=float)
        self.tau_limit = np.array(self.get_parameter('tau_limit').value, dtype=float)
        self.command_timeout = self.get_parameter('command_timeout').value

        # ================= 状态 =================
        self.joint_index = {}
        self.joint_names = None

        self.q = None
        self.dq = None
        self.qd = None

        self.last_cmd_time = None
        self.gravity_tau = None  # 新增：存储重力补偿力矩

        # ================= 通信 =================
        self.create_subscription(
            JointState,
            '/eyou/joint_states',
            self.joint_state_cb,
            10
        )

        self.create_subscription(
            JointState,
            '/eyou/impedance_command',
            self.command_cb,
            10
        )

        # 新增：订阅重力补偿力矩
        self.create_subscription(
            JointState,
            '/eyou/gravity_torque',
            self.gravity_tau_cb,
            10
        )

        self.torque_pub = self.create_publisher(
            JointState,
            '/eyou/joint_torque_commands',
            10
        )

        # ================= 控制定时器 =================
        self.dt = 0.025  # 40 Hz
        self.create_timer(self.dt, self.control_loop)

        self.get_logger().info('Impedance hold controller started (with gravity compensation).')

    # ============================================================
    # 回调函数
    # ============================================================

    def joint_state_cb(self, msg: JointState):
        self.joint_names = msg.name
        self.q = np.array(msg.position, dtype=float)
        self.dq = np.array(msg.velocity, dtype=float)

        if not self.joint_index:
            for i, name in enumerate(msg.name):
                self.joint_index[name] = i

            self.qd = self.q.copy()  # 启动时锁当前位置

            self.get_logger().info(
                f'Joint mapping established: {self.joint_index}'
            )

    def command_cb(self, msg: JointState):
        if self.q is None:
            return

        for i, name in enumerate(msg.name):
            if name not in self.joint_index:
                continue

            idx = self.joint_index[name]
            self.qd[idx] = msg.position[i]

        self.last_cmd_time = time.time()

    # 新增：重力补偿力矩回调
    def gravity_tau_cb(self, msg: JointState):
        if not self.joint_index:  # 先完成关节映射再存储重力力矩
            return
        
        # 按关节名称匹配重力力矩（防止关节顺序不一致）
        self.gravity_tau = np.zeros_like(self.tau_limit)
        for i, name in enumerate(msg.name):
            if name in self.joint_index:
                idx = self.joint_index[name]
                self.gravity_tau[idx] = msg.effort[i]

    # ============================================================
    # 控制主循环
    # ============================================================

    def control_loop(self):
        # 前置检查：关节状态/重力补偿未初始化时不执行控制
        if self.q is None or self.qd is None or self.gravity_tau is None:
            return

        # -------- 指令超时：仍然保持最后目标 --------
        if self.last_cmd_time is not None:
            if time.time() - self.last_cmd_time > self.command_timeout:
                pass  # 什么都不做，继续保持 qd

        # -------- 核心控制律（新增重力补偿） --------
        e = self.qd - self.q  # 位置误差

        # 1. 计算纯阻抗力矩（弹簧+阻尼）
        impedance_tau = self.K * e - self.B * self.dq  

        # 2. 对阻抗力矩限幅（核心：仅限制阻抗部分，保证重力补偿后总力矩动态合规）
        impedance_tau = np.clip(impedance_tau, -self.tau_limit, self.tau_limit)

        # 3. 总力矩 = 阻抗力矩 + 重力补偿力矩（抵消重力，仅保留阻抗特性）
        total_tau = impedance_tau + self.gravity_tau

        # -------- 发布力矩指令 --------
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = self.joint_names
        msg.effort = total_tau.tolist()

        self.torque_pub.publish(msg)


def main():
    rclpy.init()
    node = EyouImpedanceHoldController()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
