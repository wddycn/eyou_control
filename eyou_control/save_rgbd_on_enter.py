#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge

import cv2
import os
import threading


class RGBDSaveNode(Node):
    def __init__(self):
        super().__init__('rgbd_save_on_enter')

        self.bridge = CvBridge()

        self.latest_rgb = None
        self.latest_depth = None

        self.rgb_sub = self.create_subscription(
            Image,
            '/camera/color/image_raw',
            self.rgb_callback,
            10
        )

        self.depth_sub = self.create_subscription(
            Image,
            '/camera/depth/image_raw',
            self.depth_callback,
            10
        )

        self.save_dir = '/home/ycn/graspnet-baseline/doc/ycn_test_data'
        os.makedirs(self.save_dir, exist_ok=True)

        # 最多保存 3 次
        self.max_frames = 3
        self.frame_id = 0

        self.get_logger().info('RGB-D save node started.')
        self.get_logger().info('Press ENTER to save a frame (max 3 times).')

        self.keyboard_thread = threading.Thread(
            target=self.wait_for_enter,
            daemon=True
        )
        self.keyboard_thread.start()

    def rgb_callback(self, msg):
        try:
            self.latest_rgb = self.bridge.imgmsg_to_cv2(
                msg, desired_encoding='bgr8'
            )
        except Exception as e:
            self.get_logger().error(f'RGB convert failed: {e}')

    def depth_callback(self, msg):
        try:
            self.latest_depth = self.bridge.imgmsg_to_cv2(
                msg, desired_encoding='passthrough'
            )
        except Exception as e:
            self.get_logger().error(f'Depth convert failed: {e}')

    def wait_for_enter(self):
        while rclpy.ok() and self.frame_id < self.max_frames:
            input()  # 等待回车
            self.save_current_frame()

        # 达到保存次数后，关闭节点
        self.get_logger().info('Saved 3 frames. Shutting down node.')
        rclpy.shutdown()

    def save_current_frame(self):
        if self.latest_rgb is None or self.latest_depth is None:
            self.get_logger().warn('No RGB or Depth frame received yet.')
            return

        self.frame_id += 1

        rgb_path = os.path.join(
            self.save_dir, f'color{self.frame_id}.png'
        )
        depth_path = os.path.join(
            self.save_dir, f'depth{self.frame_id}.png'
        )

        cv2.imwrite(rgb_path, self.latest_rgb)
        cv2.imwrite(depth_path, self.latest_depth)

        self.get_logger().info(
            f'Saved frame {self.frame_id}: '
            f'{rgb_path}, {depth_path}'
        )


def main(args=None):
    rclpy.init(args=args)
    node = RGBDSaveNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node.destroy_node()
            rclpy.shutdown()


if __name__ == '__main__':
    main()
