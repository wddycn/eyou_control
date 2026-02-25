#!/usr/bin/env python3
"""
Eyou机械臂驱动节点
位置模式：
功能：同时实现
     位置控制订阅eyou/joint_position_commands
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

# 假设的电机控制模块，需要根据实际情况调整导入
from eyou_control.eyou_parameter import CANCommunicator, MotorController


class EyouPositionModeNode(Node):
    """Eyou机械臂统一节点：同时处理位置控制和状态发布"""

    def __init__(self):
        super().__init__('eyou_position_mode')

        # ---------------- 核心参数 ----------------
        self.motor_ids = [8, 9, 10, 11, 12, 13]  # 电机ID与关节对应
        self.joint_names = [f'joint_{i}' for i in range(1, 7)]  # joint_1~6对应motor_id 8~13
        self.joint_motor_map: Dict[str, int] = dict(zip(self.joint_names, self.motor_ids))  # 关节名->电机ID映射
        
        # ROS2参数声明
        self.declare_parameters(
            namespace='',
            parameters=[
                ('position_topic', 'eyou/joint_position_commands'),  # 位置控制话题
                ('state_topic', 'joint_states'),                # 状态发布话题
                ('state_publish_rate', 20.0),                        # 状态发布频率(Hz)
                ('default_speed', 5.0),                              # 默认速度(RPM)
                ('default_current', 1000),                           # 默认电流
                ('default_acc', 10),                                 # 默认加速度(rpm/s)
                ('default_dec', 10),                                 # 默认减速度(rpm/s)
                ('can_channel', 'can0'),                             # CAN通道
                ('can_bitrate', 1000000)                             # CAN波特率
            ]
        )
        
        # 获取参数
        self.position_topic = self.get_parameter('position_topic').value
        self.state_topic = self.get_parameter('state_topic').value
        self.state_publish_rate = self.get_parameter('state_publish_rate').value
        self.default_speed = self.get_parameter('default_speed').value
        self.default_current = self.get_parameter('default_current').value
        self.default_acc = self.get_parameter('default_acc').value
        self.default_dec = self.get_parameter('default_dec').value
        self.can_channel = self.get_parameter('can_channel').value
        self.can_bitrate = self.get_parameter('can_bitrate').value

        # ---------------- CAN 通信初始化 ----------------
        self.can_lock = threading.Lock()  # 保护CAN通信的锁
        self.last_can_operation = 0  # 记录上一次CAN操作的时间
        self.min_can_interval = 0.001  # CAN最小操作间隔(秒)，防止冲突
        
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
        # 位置控制订阅器
        self.position_sub = self.create_subscription(
            JointState,
            self.position_topic,
            self.position_command_callback,
            10
        )
        
        # 状态发布器
        self.state_pub = self.create_publisher(
            JointState,
            self.state_topic,
            10
        )
        
        # 控制状态发布器（可选，用于调试）
        self.control_status_pub = self.create_publisher(
            JointState,
            'eyou/joint_control_status',
            10
        )

        # ---------------- 定时器 ----------------
        # 状态发布定时器
        self.state_timer = self.create_timer(
            1.0 / self.state_publish_rate,  # 转换为周期
            self.publish_joint_state
        )
        
        # 状态缓存（避免每次读取都需要锁）
        self.state_cache = {
            mid: {
                'angle_deg': 0.0,
                'speed_rpm': 0.0,
                'torque_Nm': 0.0,
                'timestamp': 0.0,
                'is_valid': False
            } for mid in self.motor_ids
        }
        
        self.state_cache_lock = threading.Lock()
        
        # 控制命令队列（避免长时间占用CAN锁）
        self.control_queue = []
        self.control_queue_lock = threading.Lock()
        self.is_controlling = False  # 标记是否正在执行控制
        
        # 启动控制队列处理线程
        self.control_thread = threading.Thread(target=self._process_control_queue)
        self.control_thread.daemon = True
        self.control_thread.start()

        self.get_logger().info('=== Eyou机械臂统一节点启动成功 ===')
        self.get_logger().info(f'订阅位置控制话题: {self.position_topic}')
        self.get_logger().info(f'发布状态话题: {self.state_topic} (频率: {self.state_publish_rate}Hz)')
        self.get_logger().info(f'控制关节: {self.joint_names} (对应电机ID: {self.motor_ids})')

    def _safe_can_operation(self, operation, *args, **kwargs):
        """安全的CAN操作，避免冲突"""
        current_time = time.time()
        time_since_last_op = current_time - self.last_can_operation
        
        # 确保最小操作间隔
        if time_since_last_op < self.min_can_interval:
            time.sleep(self.min_can_interval - time_since_last_op)
        
        with self.can_lock:
            result = operation(*args, **kwargs)
            self.last_can_operation = time.time()
            return result

    def _process_control_queue(self):
        """后台处理控制命令队列"""
        while rclpy.ok():
            if not self.control_queue:
                time.sleep(0.001)  # 短暂休眠避免CPU占用过高
                continue
            
            with self.control_queue_lock:
                if self.control_queue:
                    task = self.control_queue.pop(0)
                    self.is_controlling = True
                else:
                    self.is_controlling = False
                    continue
            
            # 执行控制任务
            try:
                motor = self.motors[task['motor_id']]
                
                # 使用安全的CAN操作
                success = self._safe_can_operation(
                    motor.config_online_position_control_mode,
                    speed=task['speed'],
                    current=task['current'],
                    angle=task['target_angle'],
                    acc=task['acc'],
                    dec=task['dec'],
                    motor_id=task['motor_id']
                )
                
                if success:
                    self.get_logger().debug(
                        f'✅ 关节{task["joint_name"]}位置控制成功: {task["target_angle"]:.2f}°'
                    )
                else:
                    self.get_logger().error(f'❌ 关节{task["joint_name"]}位置控制失败')
                
                # 发布控制状态
                self._publish_control_status(task, success)
                
            except Exception as e:
                self.get_logger().error(f'控制任务执行异常: {str(e)}')
            finally:
                self.is_controlling = False

    def position_command_callback(self, msg: JointState):
        """处理位置控制命令"""
        # 校验指令合法性
        if not msg.name:
            self.get_logger().warn('接收到空的关节名列表，忽略指令')
            return
        
        if len(msg.position) != len(msg.name):
            self.get_logger().warn(
                f'关节名数量({len(msg.name)})与位置值数量({len(msg.position)})不匹配，忽略指令'
            )
            return
        
        # 解析控制任务
        control_tasks = []
        for idx, (joint_name, pos_rad) in enumerate(zip(msg.name, msg.position)):
            if joint_name in self.joint_motor_map:
                motor_id = self.joint_motor_map[joint_name]
                target_angle = math.degrees(pos_rad)  # 弧度转角度
                
                # 提取自定义参数
                custom_speed = (
                    msg.velocity[idx] 
                    if idx < len(msg.velocity) and msg.velocity[idx] > 0 
                    else self.default_speed
                )
                custom_current = (
                    msg.effort[idx] 
                    if idx < len(msg.effort) and msg.effort[idx] > 0 
                    else self.default_current
                )
                
                control_tasks.append({
                    'joint_name': joint_name,
                    'motor_id': motor_id,
                    'target_angle': target_angle,
                    'speed': custom_speed,
                    'current': custom_current,
                    'acc': self.default_acc,
                    'dec': self.default_dec,
                    'timestamp': time.time()
                })
            else:
                self.get_logger().warn(f'未知关节名: {joint_name}，忽略该关节指令')
        
        if not control_tasks:
            self.get_logger().warn('无有效控制关节，忽略本次指令')
            return
        
        # 将控制任务加入队列
        with self.control_queue_lock:
            # 可以添加去重逻辑：如果同一个关节有未执行的任务，可以替换或跳过
            for task in control_tasks:
                self.control_queue.append(task)
        
        self.get_logger().info(
            f'接收到位置控制命令，共{len(control_tasks)}个关节，已加入队列'
        )

    def _publish_control_status(self, task, success):
        """发布单个控制任务的状态"""
        status_msg = JointState()
        status_msg.header.stamp = self.get_clock().now().to_msg()
        status_msg.name = [task['joint_name']]
        status_msg.position = [task['target_angle']]  # 目标角度（度）
        status_msg.velocity = [1.0 if success else 0.0]  # 执行结果
        self.control_status_pub.publish(status_msg)

    def _read_motor_state(self, motor_id):
        """读取单个电机状态"""
        try:
            motor = self.motors[motor_id]
            # 使用安全的CAN操作
            state = self._safe_can_operation(motor.get_motor_state)
            return state
        except Exception as e:
            self.get_logger().warn(f'读取电机{motor_id}状态失败: {str(e)}')
            return None

    def publish_joint_state(self):
        """定时发布关节状态"""
        # 在控制执行期间，跳过状态读取以避免冲突
        if self.is_controlling:
            self.get_logger().debug('正在执行控制，跳过本次状态读取')
            # 使用缓存的状态发布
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
                            'torque_Nm': self.state_cache[mid]['torque_Nm']
                        })()
        
        if not states:
            self.get_logger().warn('所有电机状态读取失败，跳过本次发布')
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
                efforts.append(state.torque_Nm)
                
                # 更新缓存
                with self.state_cache_lock:
                    self.state_cache[mid]['angle_deg'] = state.angle_deg
                    self.state_cache[mid]['speed_rpm'] = state.speed_rpm
                    self.state_cache[mid]['torque_Nm'] = state.torque_Nm
                    self.state_cache[mid]['timestamp'] = time.time()
                    self.state_cache[mid]['is_valid'] = True
            else:
                # 使用默认值
                positions.append(0.0)
                velocities.append(0.0)
                efforts.append(0.0)
        
        msg.position = positions
        msg.velocity = velocities
        msg.effort = efforts
        
        # 发布状态
        self.state_pub.publish(msg)

    def _publish_cached_state(self):
        """发布缓存的关节状态（当无法读取实时状态时）"""
        with self.state_cache_lock:
            # 检查缓存是否有效（最近5秒内的数据）
            current_time = time.time()
            valid_cache = all(
                self.state_cache[mid]['is_valid'] and 
                (current_time - self.state_cache[mid]['timestamp']) < 5.0
                for mid in self.motor_ids
            )
            
            if not valid_cache:
                self.get_logger().debug('状态缓存无效，跳过发布')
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
        
        # 先停止控制队列处理
        self.is_controlling = True
        
        with self.can_lock:
            for mid in self.motor_ids:
                try:
                    motor = self.motors[mid]
                    # 直接调用CAN操作，不使用安全包装（因为这是退出操作）
                    if motor.disable_motor():
                        self.get_logger().info(f'电机{mid}失能成功')
                    else:
                        self.get_logger().error(f'电机{mid}失能失败')
                except Exception as e:
                    self.get_logger().error(f'失能电机{mid}时发生错误: {str(e)}')

    def destroy_node(self):
        """重写节点销毁逻辑"""
        self.get_logger().info('开始销毁节点...')
        
        # 失能所有电机
        self.disable_all_motors()
        
        # 关闭CAN连接
        self.get_logger().info('关闭CAN总线连接...')
        try:
            self.can.close()
        except Exception as e:
            self.get_logger().error(f'关闭CAN连接时发生错误: {str(e)}')
        
        # 调用父类销毁方法
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    
    # 设置日志级别
    rclpy.logging.set_logger_level('eyou_position_mode', rclpy.logging.LoggingSeverity.INFO)
    
    node = EyouPositionModeNode()
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info('接收到键盘中断（Ctrl+C），准备退出...')
    except Exception as e:
        node.get_logger().error(f'节点运行出错: {str(e)}', exc_info=True)
    finally:
        # 确保节点正确销毁
        node.destroy_node()
        rclpy.shutdown()
        print('Eyou统一节点已完全关闭')


if __name__ == '__main__':
    main()