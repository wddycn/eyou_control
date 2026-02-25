#!/usr/bin/env python3
import time

import rclpy
from rclpy.node import Node

from moveit_msgs.msg import DisplayTrajectory
from sensor_msgs.msg import JointState


class MoveItTrajectoryBridge(Node):
    def __init__(self):
        super().__init__("eyou_moveit_bringup")

        # 发布到你的实物机械臂
        self.cmd_pub = self.create_publisher(
            JointState,
            "/eyou/joint_position_commands",
            10,
        )

        # 订阅 MoveIt 规划结果
        self.sub = self.create_subscription(
            DisplayTrajectory,
            "/display_planned_path",
            self.trajectory_callback,
            10,
        )

        self.executing = False
        self.get_logger().info("MoveIt → Real Arm trajectory bridge started.")

    def trajectory_callback(self, msg: DisplayTrajectory):
        if self.executing:
            self.get_logger().warn("Already executing a trajectory, ignore new one.")
            return

        if not msg.trajectory:
            self.get_logger().warn("Empty trajectory.")
            return

        traj = msg.trajectory[0].joint_trajectory
        joint_names = traj.joint_names
        points = traj.points

        if not points:
            self.get_logger().warn("Trajectory has no points.")
            return

        self.get_logger().info(
            f"Received trajectory with {len(points)} points."
        )

        self.executing = True

        start_time = self.get_clock().now()

        for i, pt in enumerate(points):
            # 计算应该执行的时间
            target_time = start_time + rclpy.time.Duration(
                seconds=pt.time_from_start.sec,
                nanoseconds=pt.time_from_start.nanosec,
            )

            # 等待到时间点
            while self.get_clock().now() < target_time:
                time.sleep(0.001)

            # 构造 JointState
            cmd = JointState()
            cmd.header.stamp = self.get_clock().now().to_msg()
            cmd.name = joint_names
            cmd.position = list(pt.positions)

            self.cmd_pub.publish(cmd)

        self.get_logger().info("Trajectory execution finished.")
        self.executing = False


def main():
    rclpy.init()
    node = MoveItTrajectoryBridge()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
