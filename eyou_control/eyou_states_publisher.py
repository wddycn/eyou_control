#!/usr/bin/env python3
import threading
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
import math

from eyou_control.eyou_parameter import CANCommunicator, MotorController


class EyouStatePublisher(Node):
    """仅发布机械臂关节状态的节点，无电机控制/初始化逻辑，退出时自动失能电机"""

    def __init__(self):
        super().__init__('eyou_states_publisher')

        # ---------------- 参数 ----------------
        self.motor_ids = [2, 3, 4, 5, 6]
        self.joint_names = [f'joint_{i}' for i in range(1, 6)]  # 匹配motor_ids的5个关节[1,2,3,4,5]
        self.state_period = 0.05  # 20Hz发布频率

        # ---------------- CAN 通信初始化 ----------------
        self.can_lock = threading.Lock()
        self.can = CANCommunicator(
            channel='can0',
            bustype='socketcan',
            bitrate=1_000_000
        )

        # 仅建立CAN连接，不初始化电机
        if not self.can.connect():
            raise RuntimeError('CAN总线连接失败')
        self.get_logger().info('CAN总线连接成功')

        # 初始化电机控制器（仅用于读取状态 + 退出时失能）
        self.motors = {
            mid: MotorController(mid, self.can)
            for mid in self.motor_ids
        }

        # ---------------- ROS 发布器 ----------------
        self.state_pub = self.create_publisher(
            JointState, 'eyou/joint_states', 10
        )

        # ---------------- 状态发布定时器 ----------------
        self.state_timer = self.create_timer(
            self.state_period, self.publish_joint_state
        )

        self.get_logger().info('机械臂状态发布节点已启动，仅读取并发布关节状态')

    def publish_joint_state(self):
        """读取电机状态并发布为ROS JointState消息"""
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = self.joint_names

        pos, vel, eff = [], [], []

        with self.can_lock:
            for mid in self.motor_ids:
                # 仅读取电机状态，不发送任何控制指令
                state = self.motors[mid].get_motor_state()
                if state is None:
                    self.get_logger().warn(f'电机{mid}状态读取超时')
                    return

                # 转换单位：角度(度->弧度)，转速(rpm)，扭矩(Nm)
                pos.append(math.radians(state.angle_deg))
                vel.append(state.speed_rpm)
                eff.append(state.torque_Nm)

        # 填充并发布消息
        msg.position = pos
        msg.velocity = vel
        msg.effort = eff
        self.state_pub.publish(msg)

    def disable_all_motors(self):
        """新增：失能所有电机"""
        self.get_logger().info('开始失能所有电机...')
        with self.can_lock:
            for mid in self.motor_ids:
                try:
                    if self.motors[mid].disable_motor():
                        self.get_logger().info(f'电机{mid}失能成功')
                    else:
                        self.get_logger().error(f'电机{mid}失能失败')
                except Exception as e:
                    self.get_logger().error(f'失能电机{mid}时发生错误: {str(e)}')

    def destroy_node(self):
        """重写：节点销毁时先失能电机，再清理资源"""
        # 第一步：失能所有电机
        self.disable_all_motors()
        
        # 第二步：关闭CAN连接
        self.get_logger().info('正在关闭状态发布节点...')
        self.can.close()
        
        # 第三步：调用父类销毁方法
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = EyouStatePublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        # 手动Ctrl+C退出时，主动触发电机失能
        node.get_logger().info('接收到键盘中断信号，准备退出...')
        node.disable_all_motors()
    except Exception as e:
        # 异常退出时也确保电机失能
        node.get_logger().error(f'节点运行出错: {str(e)}')
        node.disable_all_motors()
    finally:
        node.destroy_node()
        rclpy.shutdown()
        node.get_logger().info('状态发布节点已完全关闭')


if __name__ == '__main__':
    main()
