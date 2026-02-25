#!/usr/bin/env python3
"""
Eyou机械臂驱动节点
力矩模式：
功能：同时实现
     力矩控制订阅eyou/joint_torque_commands
     状态发布eyou/joint_states
     使用单一CAN连接避免冲突
"""

import threading
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
import math
from typing import Dict, List
import time

# 假设的电机控制模块
from eyou_control.eyou_parameter import CANCommunicator, MotorController


class EyouTorqueModeNode(Node):
    """Eyou机械臂力矩控制节点：处理力矩控制和状态发布"""

    def __init__(self):
        super().__init__('eyou_torque_mode_test')

        # ---------------- 核心参数 ----------------
        self.motor_ids = [2, 3, 4, 5, 6]  # 电机ID与关节对应
        self.joint_names = [f'joint_{i}' for i in range(1, 6)]  # joint_1~5对应motor_id 2~6
        self.joint_motor_map: Dict[str, int] = dict(zip(self.joint_names, self.motor_ids))
        
        # 转矩系数: 6 N·m/A (单位转换关键参数)
        self.torque_coefficient = 6.0  # N·m/A
        
        # ROS2参数声明
        self.declare_parameters(
            namespace='',
            parameters=[
                ('torque_topic', 'eyou/joint_torque_commands'),  # 力矩控制话题
                ('state_topic', 'eyou/joint_states'),           # 状态发布话题
                ('state_publish_rate', 50.0),                   # 状态发布频率(Hz)
                ('default_current_limit', 2000),                # 默认电流限制(mA)
                ('can_channel', 'can0'),                        # CAN通道
                ('can_bitrate', 1000000)                        # CAN波特率
            ]
        )
        
        # 获取参数
        self.torque_topic = self.get_parameter('torque_topic').value
        self.state_topic = self.get_parameter('state_topic').value
        self.state_publish_rate = self.get_parameter('state_publish_rate').value
        self.default_current_limit = self.get_parameter('default_current_limit').value
        self.can_channel = self.get_parameter('can_channel').value
        self.can_bitrate = self.get_parameter('can_bitrate').value

        # ---------------- CAN 通信初始化 ----------------
        self.can_lock = threading.Lock()
        self.last_can_operation = 0
        self.min_can_interval = 0.001
        
        # 创建CAN连接
        self.can = CANCommunicator(
            channel=self.can_channel,
            bustype='socketcan',
            bitrate=self.can_bitrate
        )
        
        if not self.can.connect():
            self.get_logger().error(f'CAN总线连接失败 (通道: {self.can_channel})')
            raise RuntimeError('CAN总线连接失败')
        
        self.get_logger().info(f'CAN总线连接成功 (通道: {self.can_channel})')

        # 初始化电机控制器
        self.motors = {}
        for mid in self.motor_ids:
            self.motors[mid] = MotorController(mid, self.can)

        # ---------------- ROS2 发布器和订阅器 ----------------
        # 力矩控制订阅器
        self.torque_sub = self.create_subscription(
            JointState,
            self.torque_topic,
            self.torque_command_callback,
            10
        )
        
        # 状态发布器
        self.state_pub = self.create_publisher(
            JointState,
            self.state_topic,
            10
        )
        
        # 力矩状态发布器（用于调试）
        self.torque_status_pub = self.create_publisher(
            JointState,
            'eyou/joint_torque_status',
            10
        )

        # ---------------- 定时器 ----------------
        # 状态发布定时器
        self.state_timer = self.create_timer(
            1.0 / self.state_publish_rate,
            self.publish_joint_state
        )
        
        # 状态缓存
        self.state_cache = {
            mid: {
                'angle_deg': 0.0,
                'speed_rpm': 0.0,
                'torque_Nm': 0.0,
                'current_mA': 0.0,
                'timestamp': 0.0,
                'is_valid': False
            } for mid in self.motor_ids
        }
        
        self.state_cache_lock = threading.Lock()
        
        # 力矩控制队列
        self.torque_queue = []
        self.torque_queue_lock = threading.Lock()
        self.is_controlling = False
        
        # 启动控制队列处理线程
        self.control_thread = threading.Thread(target=self._process_torque_queue)
        self.control_thread.daemon = True
        self.control_thread.start()

        self.get_logger().info('=== Eyou机械臂力矩控制节点启动成功 ===')
        self.get_logger().info(f'订阅力矩控制话题: {self.torque_topic}')
        self.get_logger().info(f'发布状态话题: {self.state_topic} (频率: {self.state_publish_rate}Hz)')
        self.get_logger().info(f'转矩系数: {self.torque_coefficient} N·m/A')
        self.get_logger().info(f'默认电流限制: {self.default_current_limit} mA')

    def _torque_to_current(self, torque_Nm: float) -> int:
        """
        将扭矩值(N·m)转换为电流值(mA)
        
        公式:
        扭矩(N·m) = 转矩系数(N·m/A) × 电流(A)
        电流(A) = 扭矩(N·m) / 转矩系数(N·m/A)
        电流(mA) = 电流(A) × 1000 = (扭矩 / 转矩系数) × 1000
        
        参数:
            torque_Nm: 目标扭矩，单位N·m
        
        返回:
            current_mA: 对应的电流值，单位mA
        """
        # 计算电流(A)
        current_A = torque_Nm / self.torque_coefficient
        
        # 转换为mA并四舍五入取整
        current_mA = int(round(current_A * 1000))
        
        self.get_logger().debug(
            f'扭矩转换: {torque_Nm:.3f} N·m → {current_A:.3f} A → {current_mA} mA'
        )
        
        return current_mA
    
    def _current_to_torque(self, current_mA: int) -> float:
        """
        将电流值(mA)转换为扭矩值(N·m)
        
        参数:
            current_mA: 电流值，单位mA
        
        返回:
            torque_Nm: 对应的扭矩值，单位N·m
        """
        # 转换为A
        current_A = current_mA / 1000.0
        
        # 计算扭矩
        torque_Nm = current_A * self.torque_coefficient
        
        return torque_Nm
    
    def _clamp_current(self, current_mA: int, motor_id: int = None) -> int:
        """
        钳制电流值在安全范围内
        
        参数:
            current_mA: 目标电流值(mA)
            motor_id: 电机ID（可选，用于日志）
        
        返回:
            钳制后的电流值(mA)
        """
        # 负值限制（根据电机是否支持反转）
        # 这里假设电机支持正负电流
        max_current = self.default_current_limit
        
        clamped_current = max(min(current_mA, max_current), -max_current)
        
        if clamped_current != current_mA and motor_id:
            self.get_logger().warn(
                f'电机{motor_id}电流值{current_mA}mA超出限制，钳制到{clamped_current}mA'
            )
        
        return clamped_current

    def _safe_can_operation(self, operation, *args, **kwargs):
        """安全的CAN操作"""
        current_time = time.time()
        time_since_last_op = current_time - self.last_can_operation
        
        if time_since_last_op < self.min_can_interval:
            time.sleep(self.min_can_interval - time_since_last_op)
        
        with self.can_lock:
            result = operation(*args, **kwargs)
            self.last_can_operation = time.time()
            return result

    def _process_torque_queue(self):
        """后台处理力矩控制队列"""
        while rclpy.ok():
            if not self.torque_queue:
                time.sleep(0.001)
                continue
            
            with self.torque_queue_lock:
                if self.torque_queue:
                    task = self.torque_queue.pop(0)
                    self.is_controlling = True
                else:
                    self.is_controlling = False
                    continue
            
            # 执行力矩控制任务
            try:
                motor = self.motors[task['motor_id']]
                motor_id = task['motor_id']
                
                # 转换扭矩为电流并钳制
                target_torque = task['target_torque']
                current_mA = self._torque_to_current(target_torque)
                clamped_current = self._clamp_current(current_mA, motor_id)
                
                # 如果钳制后的电流为0，可能需要特殊处理
                if clamped_current == 0 and target_torque != 0:
                    self.get_logger().warn(
                        f'电机{motor_id}目标扭矩{target_torque:.3f}N·m转换为电流{current_mA}mA，'
                        f'但被钳制为0，可能扭矩值过小'
                    )
                
                # 调用电流控制API
                success = self._safe_can_operation(
                    motor.config_current_control_mode,
                    current=clamped_current,
                    motor_id=motor_id
                )
                
                if success:
                    self.get_logger().debug(
                        f'✅ {task["joint_name"]}: {target_torque:.3f}N·m → {clamped_current}mA'
                    )
                else:
                    self.get_logger().error(f'❌ {task["joint_name"]}力矩控制失败')
                
                # 发布控制状态
                self._publish_torque_status(task, success, clamped_current)
                
            except Exception as e:
                self.get_logger().error(f'力矩控制任务执行异常: {str(e)}', exc_info=True)
            finally:
                self.is_controlling = False

    def torque_command_callback(self, msg: JointState):
        """处理力矩控制命令"""
        # 校验指令合法性
        if not msg.name:
            self.get_logger().warn('接收到空的关节名列表，忽略指令')
            return
        
        if len(msg.effort) != len(msg.name):
            self.get_logger().warn(
                f'关节名数量({len(msg.name)})与力矩值数量({len(msg.effort)})不匹配'
            )
            return
        
        # 解析控制任务
        control_tasks = []
        for idx, (joint_name, torque_Nm) in enumerate(zip(msg.name, msg.effort)):
            if joint_name in self.joint_motor_map:
                motor_id = self.joint_motor_map[joint_name]
                
                # 检查是否为有效的扭矩值
                if not isinstance(torque_Nm, (int, float)):
                    self.get_logger().warn(f'关节{joint_name}的力矩值无效: {torque_Nm}')
                    continue
                
                # 创建控制任务
                control_tasks.append({
                    'joint_name': joint_name,
                    'motor_id': motor_id,
                    'target_torque': float(torque_Nm),  # 确保是浮点数
                    'timestamp': time.time()
                })
                
                self.get_logger().info(
                    f'力矩控制任务: {joint_name} -> {torque_Nm:.3f}N·m (电机{motor_id})'
                )
            else:
                self.get_logger().warn(f'未知关节名: {joint_name}')
        
        if not control_tasks:
            self.get_logger().warn('无有效力矩控制任务')
            return
        
        # 将控制任务加入队列
        with self.torque_queue_lock:
            for task in control_tasks:
                # 简单去重：如果队列中已经有相同关节的任务，替换它
                found = False
                for i, existing_task in enumerate(self.torque_queue):
                    if existing_task['joint_name'] == task['joint_name']:
                        self.torque_queue[i] = task
                        found = True
                        break
                
                if not found:
                    self.torque_queue.append(task)
        
        self.get_logger().info(f'已加入{len(control_tasks)}个力矩控制任务到队列')

    def _publish_torque_status(self, task, success, actual_current_mA):
        """发布力矩控制状态"""
        status_msg = JointState()
        status_msg.header.stamp = self.get_clock().now().to_msg()
        status_msg.name = [task['joint_name']]
        status_msg.effort = [task['target_torque']]  # 目标扭矩(N·m)
        
        # 使用velocity字段表示实际电流(mA)
        status_msg.velocity = [float(actual_current_mA)]
        
        # 使用position字段表示控制结果(1成功, 0失败)
        status_msg.position = [1.0 if success else 0.0]
        
        self.torque_status_pub.publish(status_msg)

    def _read_motor_state(self, motor_id):
        """读取单个电机状态"""
        try:
            motor = self.motors[motor_id]
            state = self._safe_can_operation(motor.get_motor_state)
            return state
        except Exception as e:
            self.get_logger().warn(f'读取电机{motor_id}状态失败: {str(e)}')
            return None

    def publish_joint_state(self):
        """定时发布关节状态"""
        # 在控制执行期间，使用缓存状态
        if self.is_controlling:
            self._publish_cached_state()
            return
        
        # 读取所有电机状态
        states = {}
        for mid in self.motor_ids:
            state = self._read_motor_state(mid)
            if state is not None:
                states[mid] = state
            else:
                # 如果读取失败，使用缓存
                with self.state_cache_lock:
                    if self.state_cache[mid]['is_valid']:
                        states[mid] = type('State', (), {
                            'angle_deg': self.state_cache[mid]['angle_deg'],
                            'speed_rpm': self.state_cache[mid]['speed_rpm'],
                            'torque_Nm': self.state_cache[mid]['torque_Nm'],
                            'current_mA': self.state_cache[mid]['current_mA']
                        })()
        
        if not states:
            return
        
        # 创建ROS消息
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = self.joint_names
        
        positions = []
        velocities = []
        efforts = []
        
        for mid in self.motor_ids:
            if mid in states:
                state = states[mid]
                positions.append(math.radians(state.angle_deg))
                velocities.append(state.speed_rpm)
                
                # 如果有扭矩值直接使用，否则从电流转换
                if hasattr(state, 'torque_Nm') and state.torque_Nm is not None:
                    torque_Nm = state.torque_Nm
                elif hasattr(state, 'current_mA') and state.current_mA is not None:
                    # 从电流计算扭矩
                    torque_Nm = self._current_to_torque(state.current_mA)
                else:
                    torque_Nm = 0.0
                
                efforts.append(torque_Nm)
                
                # 更新缓存
                with self.state_cache_lock:
                    self.state_cache[mid]['angle_deg'] = state.angle_deg
                    self.state_cache[mid]['speed_rpm'] = state.speed_rpm
                    self.state_cache[mid]['torque_Nm'] = torque_Nm
                    self.state_cache[mid]['current_mA'] = getattr(state, 'current_mA', 0)
                    self.state_cache[mid]['timestamp'] = time.time()
                    self.state_cache[mid]['is_valid'] = True
            else:
                positions.append(0.0)
                velocities.append(0.0)
                efforts.append(0.0)
        
        msg.position = positions
        msg.velocity = velocities
        msg.effort = efforts
        
        self.state_pub.publish(msg)

    def _publish_cached_state(self):
        """发布缓存的关节状态"""
        with self.state_cache_lock:
            current_time = time.time()
            valid_cache = all(
                self.state_cache[mid]['is_valid'] and 
                (current_time - self.state_cache[mid]['timestamp']) < 5.0
                for mid in self.motor_ids
            )
            
            if not valid_cache:
                return
            
            msg = JointState()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.name = self.joint_names
            msg.position = [math.radians(self.state_cache[mid]['angle_deg']) for mid in self.motor_ids]
            msg.velocity = [self.state_cache[mid]['speed_rpm'] for mid in self.motor_ids]
            msg.effort = [self.state_cache[mid]['torque_Nm'] for mid in self.motor_ids]
            
            self.state_pub.publish(msg)

    def disable_all_motors(self):
        """失能所有电机"""
        self.get_logger().info('开始失能所有电机...')
        self.is_controlling = True
        
        with self.can_lock:
            for mid in self.motor_ids:
                try:
                    motor = self.motors[mid]
                    if motor.disable_motor():
                        self.get_logger().info(f'电机{mid}失能成功')
                    else:
                        self.get_logger().error(f'电机{mid}失能失败')
                except Exception as e:
                    self.get_logger().error(f'失能电机{mid}时发生错误: {str(e)}')

    def destroy_node(self):
        """节点销毁逻辑"""
        self.get_logger().info('开始销毁节点...')
        self.disable_all_motors()
        
        self.get_logger().info('关闭CAN总线连接...')
        try:
            self.can.close()
        except Exception as e:
            self.get_logger().error(f'关闭CAN连接时发生错误: {str(e)}')
        
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    rclpy.logging.set_logger_level('eyou_torque_mode_test', rclpy.logging.LoggingSeverity.INFO)
    
    node = EyouTorqueModeNode()
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info('接收到键盘中断（Ctrl+C）')
    except Exception as e:
        node.get_logger().error(f'节点运行出错: {str(e)}')
    finally:
        node.destroy_node()
        rclpy.shutdown()
        print('Eyou力矩控制节点已关闭')


if __name__ == '__main__':
    main()