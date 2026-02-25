#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
import numpy as np
import time


class EyouImpedanceController(Node):

    def __init__(self):
        super().__init__('eyou_impedance_node')

        # ================= 参数 =================
        self.declare_parameter('K',  [0.5, 0.5, 0.5, 0.5, 0.5])
        self.declare_parameter('D',  [0.5, 0.5, 0.5, 0.5, 0.5])
        self.declare_parameter('tau_limit', [2.0, 2.0, 2.0, 2.0, 2.0])
        self.declare_parameter('command_timeout', 1)  # s

        self.K = np.array(self.get_parameter('K').value, dtype=float)
        self.D = np.array(self.get_parameter('D').value, dtype=float)
        self.tau_limit = np.array(self.get_parameter('tau_limit').value, dtype=float)
        self.command_timeout = self.get_parameter('command_timeout').value

        # ================= 状态 =================
        self.joint_index = {}
        self.joint_names = None

        self.q = None
        self.dq = None
        self.qd = None
        self.dqd = None
        self.tau_g = None

        self.last_cmd_time = None

        # ================= 通信 =================
        self.create_subscription(
            JointState,
            '/eyou/joint_states',
            self.joint_state_cb,
            10
        )

        self.create_subscription(
            JointState,
            '/eyou/gravity_torque',
            self.gravity_cb,
            10
        )

        self.create_subscription(
            JointState,
            '/eyou/impedance_command',
            self.command_cb,
            10
        )

        self.torque_pub = self.create_publisher(
            JointState,
            '/eyou/joint_torque_commands',
            10
        )

        # ================= 控制定时器 =================
        self.dt = 0.02  # 50 Hz
        self.create_timer(self.dt, self.control_loop)

        self.get_logger().info('Eyou impedance controller started.')

    # ============================================================
    # 回调函数
    # ============================================================

    def joint_state_cb(self, msg: JointState):
        self.joint_names = msg.name
        self.q = np.array(msg.position, dtype=float)
        self.dq = np.array(msg.velocity, dtype=float)

        # 第一次收到 joint_state，初始化一切
        if not self.joint_index:
            for i, name in enumerate(msg.name):
                self.joint_index[name] = i

            self.qd = self.q.copy()
            self.dqd = np.zeros_like(self.q)

            self.get_logger().info(
                f'Joint mapping established: {self.joint_index}'
            )

    def gravity_cb(self, msg: JointState):
        self.tau_g = np.array(msg.effort, dtype=float)

    def command_cb(self, msg: JointState):
        if self.q is None:
            return

        for i, name in enumerate(msg.name):
            if name not in self.joint_index:
                self.get_logger().warn(f'Unknown joint in command: {name}')
                continue

            idx = self.joint_index[name]
            self.qd[idx] = msg.position[i]

            if msg.velocity and i < len(msg.velocity):
                self.dqd[idx] = msg.velocity[i]
            else:
                self.dqd[idx] = 0.0

        self.last_cmd_time = time.time()

    # ============================================================
    # 控制主循环
    # ============================================================

    def control_loop(self):
        if self.q is None or self.qd is None or self.tau_g is None:
            return

        # -------- command 超时保护 --------
        if self.last_cmd_time is not None:
            if time.time() - self.last_cmd_time > self.command_timeout:
                # 超时：目标回到当前位置（只剩重力补偿）
                self.qd = self.q.copy()
                self.dqd = np.zeros_like(self.q)

        # -------- 阻抗控制律 --------
        e = self.qd - self.q
        de = self.dqd - self.dq

        tau_imp = self.K * e + self.D * de
        tau = tau_imp + self.tau_g

        # -------- 力矩限幅 --------
        tau = np.clip(tau, -self.tau_limit, self.tau_limit)

        # -------- 发布 --------
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = self.joint_names
        msg.effort = tau.tolist()

        self.torque_pub.publish(msg)


def main():
    rclpy.init()
    node = EyouImpedanceController()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
