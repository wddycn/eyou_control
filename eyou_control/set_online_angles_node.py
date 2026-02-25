import rclpy
from rclpy.node import Node

# 你的消息类型
from eyou_interfaces.msg import SetOnlineAngles

# 你的机械臂控制函数（示例）
import eyou_control.eyou_parameter as eyou


class SetOnlineAnglesNode(Node):
    def __init__(self):
        super().__init__('set_online_angles_node')

        self.subscription = self.create_subscription(
            SetOnlineAngles,
            'set_online_angles',
            self.callback,
            10
        )

        self.get_logger().info("Set Online Angles Node started.")

    def callback(self, msg: SetOnlineAngles):
        self.get_logger().info("Received SetOnlineAngles msg")

        # 调用你实际的 Python 控制函数
        # 示例：
        eyou.set_online_angles(
            motor_ids=msg.motor_ids,
            speeds=msg.speeds,
            currents=msg.currents,
            angles=msg.angles,
            accs=msg.accs,
            decs=msg.decs
        )


def main(args=None):
    rclpy.init(args=args)
    node = SetOnlineAnglesNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
