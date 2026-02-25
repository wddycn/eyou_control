#!/usr/bin/env python3
import threading
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
import math
from typing import Dict, List

from eyou_control.eyou_parameter import CANCommunicator, MotorController


class EyouPositionSubscription(Node):
    """ROS2 机械臂位置控制订阅节点，接收JointState指令实现位置控制，退出自动失能电机"""

    def __init__(self):
        super().__init__('eyou_position_subscription')

        # ---------------- 核心参数 ----------------
        self.motor_ids = [2, 3, 4, 5, 6]  # 电机ID与关节对应
        self.joint_names = [f'joint_{i}' for i in range(1, 6)]  # joint_1~5对应motor_id 2~6
        self.joint_motor_map: Dict[str, int] = dict(zip(self.joint_names, self.motor_ids))  # 关节名->电机ID映射
        
        # 位置控制默认参数（可通过ROS2参数动态调整）
        self.declare_parameters(
            namespace='',
            parameters=[
                ('default_speed', 5.0),        # 默认速度(RPM)
                ('default_current', 1000),      # 默认电流(十进制)
                ('default_acc', 10),           # 默认加速度(rpm/s)
                ('default_dec', 10),           # 默认减速度(rpm/s)
                ('can_channel', 'can0'),        # CAN通道
                ('can_bitrate', 1000000)        # CAN波特率
            ]
        )
        
        # 获取ROS2参数
        self.default_speed = self.get_parameter('default_speed').value
        self.default_current = self.get_parameter('default_current').value
        self.default_acc = self.get_parameter('default_acc').value
        self.default_dec = self.get_parameter('default_dec').value
        self.can_channel = self.get_parameter('can_channel').value
        self.can_bitrate = self.get_parameter('can_bitrate').value

        # ---------------- CAN 通信初始化 ----------------
        self.can_lock = threading.Lock()
        self.can = CANCommunicator(
            channel=self.can_channel,
            bustype='socketcan',
            bitrate=self.can_bitrate
        )

        # 建立CAN连接
        if not self.can.connect():
            raise RuntimeError(f'CAN总线连接失败 (通道: {self.can_channel}, 波特率: {self.can_bitrate})')
        self.get_logger().info(f'CAN总线连接成功 (通道: {self.can_channel})')

        # 初始化电机控制器（用于位置控制 + 退出时失能）
        self.motors = {
            mid: MotorController(mid, self.can)
            for mid in self.motor_ids
        }

        # ---------------- ROS2 订阅器 ----------------
        self.position_sub = self.create_subscription(
            JointState,
            'eyou/joint_position_commands',  # 订阅的控制指令话题
            self.position_command_callback,
            10  # QoS深度
        )

        # 可选：发布当前控制状态（便于调试）
        self.control_status_pub = self.create_publisher(
            JointState,
            'eyou/joint_control_status',
            10
        )

        self.get_logger().info('=== 机械臂位置控制节点启动成功 ===')
        self.get_logger().info(f'订阅话题: /eyou/joint_position_commands')
        self.get_logger().info(f'控制关节: {self.joint_names} (对应电机ID: {self.motor_ids})')
        self.get_logger().info(f'默认控制参数: 速度={self.default_speed}RPM, 电流={self.default_current}, 加减速={self.default_acc}/{self.default_dec}rpm/s')

    def position_command_callback(self, msg: JointState):
        """处理ROS2 JointState位置指令回调"""
        # 校验指令合法性
        if not msg.name:
            self.get_logger().warn('接收到空的关节名列表，忽略指令')
            return
        
        if len(msg.position) != len(msg.name):
            self.get_logger().warn(f'关节名数量({len(msg.name)})与位置值数量({len(msg.position)})不匹配，忽略指令')
            return
        
        # 过滤有效关节并转换单位（ROS2常用弧度→电机需要角度）
        control_tasks = []
        for idx, (joint_name, pos_rad) in enumerate(zip(msg.name, msg.position)):
            if joint_name in self.joint_motor_map:
                motor_id = self.joint_motor_map[joint_name]
                target_angle = math.degrees(pos_rad)  # 弧度转角度
                # 提取自定义参数（velocity=速度, effort=电流, 额外可扩展加减速）
                custom_speed = msg.velocity[idx] if idx < len(msg.velocity) and msg.velocity[idx] > 0 else self.default_speed
                custom_current = msg.effort[idx] if idx < len(msg.effort) and msg.effort[idx] > 0 else self.default_current
                control_tasks.append({
                    'joint_name': joint_name,
                    'motor_id': motor_id,
                    'target_angle': target_angle,
                    'speed': custom_speed,
                    'current': custom_current,
                    'acc': self.default_acc,
                    'dec': self.default_dec
                })
            else:
                self.get_logger().warn(f'未知关节名: {joint_name}，忽略该关节指令')
        
        if not control_tasks:
            self.get_logger().warn('无有效控制关节，忽略本次指令')
            return

        # 执行位置控制（加CAN锁避免多线程冲突）
        self.get_logger().info(f'执行位置控制 | 共{len(control_tasks)}个关节')
        success_count = 0
        with self.can_lock:
            for task in control_tasks:
                motor = self.motors[task['motor_id']]
                self.get_logger().info(
                    f'关节{task["joint_name"]}(电机{task["motor_id"]}) → 目标位置: {task["target_angle"]:.2f}°, 速度: {task["speed"]}RPM'
                )
                # 调用位置控制API
                success = motor.config_online_position_control_mode(
                    speed=task['speed'],
                    current=task['current'],
                    angle=task['target_angle'],
                    acc=task['acc'],
                    dec=task['dec'],
                    motor_id=task['motor_id']
                )
                if success:
                    success_count += 1
                    self.get_logger().info(f'✅ 关节{task["joint_name"]}位置控制配置成功')
                else:
                    self.get_logger().error(f'❌ 关节{task["joint_name"]}位置控制配置失败')

        # 发布控制状态反馈
        self.publish_control_status(control_tasks, success_count)

    def publish_control_status(self, tasks: list, success_count: int):
        """发布控制执行状态（ROS2话题）"""
        status_msg = JointState()
        status_msg.header.stamp = self.get_clock().now().to_msg()
        status_msg.name = [task['joint_name'] for task in tasks]
        status_msg.position = [task['target_angle'] for task in tasks]  # 目标角度（度）
        # velocity字段存储执行结果：1=成功，0=失败
        status_msg.velocity = [1.0 if i < success_count else 0.0 for i in range(len(tasks))]
        self.control_status_pub.publish(status_msg)

    def disable_all_motors(self):
        """失能所有电机"""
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
        """重写节点销毁逻辑"""
        self.disable_all_motors()
        self.get_logger().info('关闭CAN总线连接...')
        self.can.close()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    # ROS2 QoS配置（适配不同场景）
    rclpy.logging.set_logger_level('eyou_position_subscription', rclpy.logging.LoggingSeverity.INFO)
    
    node = EyouPositionSubscription()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info('接收到键盘中断（Ctrl+C），准备退出...')
    except Exception as e:
        node.get_logger().error(f'节点运行出错: {str(e)}', exc_info=True)
    finally:
        node.destroy_node()
        rclpy.shutdown()
        print('位置控制节点已完全关闭')


if __name__ == '__main__':
    main()
