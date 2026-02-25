#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from eyou_interfaces.msg import GetAngles

import eyou_control.eyou_parameter as eyou


class GetAnglesNode(Node):

    def __init__(self):
        super().__init__('get_angles_node')

        self.MOTOR_IDS = [2, 3, 4, 5, 6]

        self.pub = self.create_publisher(
            GetAngles,
            '/get_angles',
            10
        )

        self.timer = self.create_timer(
            0.02,    # 50Hz
            self.timer_callback
        )

        self.get_logger().info("GetAngles broadcaster started.")

    def timer_callback(self):
        angles = eyou.get_current_angles(self.MOTOR_IDS)
        if angles is None:
            self.get_logger().warn("Failed to read angles")
            return

        msg = GetAngles()
        msg.angles = angles

        self.pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = GetAnglesNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
