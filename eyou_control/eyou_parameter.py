import can
import threading
import time
from typing import List, Optional, Union
import math
from dataclasses import dataclass

# 定义一个状态结构体
@dataclass
class MotorState:
    angle_deg: float     # [-180, 180)
    speed_rpm: float     # 有正负
    # current_mA: float
    torque_Nm: float


class CANCommunicator:
    """通用CAN通信类，支持发送、接收CAN数据"""
    
    def __init__(self, 
                 channel: str = 'can0', 
                 bustype: str = 'socketcan', 
                 bitrate: int = 500000,
                 is_extended_id: bool = False):
        """
        初始化CAN通信
        
        :param channel: CAN接口名（如can0、COM3，或适配器通道号）
        :param bustype: CAN总线类型（socketcan/canalystii/seeedstudio等）
        :param bitrate: 波特率（如500000、250000）
        :param is_extended_id: 是否使用扩展帧（29位ID）
        """
        self.channel = channel
        self.bustype = bustype
        self.bitrate = bitrate
        self.is_extended_id = is_extended_id
        self.bus = None
        self.listener_thread = None
        self._is_listening = False  # 监听状态标志
    
    def connect(self) -> bool:
        """连接CAN总线"""
        try:
            self.bus = can.interface.Bus(
                channel=self.channel,
                bustype=self.bustype,
                bitrate=self.bitrate
            )
            # print(f"CAN总线连接成功: {self.channel} ({self.bustype}, {self.bitrate}bps)")
            return True
        except Exception as e:
            print(f"CAN总线连接失败: {e}")
            return False
    
    def send(self, 
             arbitration_id: int, 
             data: Union[List[int], bytes], 
             timeout: float = 1.0) -> bool:
        """
        发送CAN数据
        
        :param arbitration_id: CAN帧ID（十进制/十六进制，如0x006、6）
        :param data: 发送的数据（字节列表或bytes，最多8字节）
        :param timeout: 发送超时时间（秒）
        :return: 发送成功返回True，失败返回False
        """
        if not self.bus:
            print("CAN总线未连接，请先调用connect()")
            return False
        
        # 数据格式校验（最多8字节）
        if len(data) > 8:
            print(f"数据长度超过8字节，自动截断为前8字节")
            data = data[:8]
        
        try:
            # 构造CAN帧
            can_frame = can.Message(
                arbitration_id=arbitration_id,
                data=data,
                is_extended_id=self.is_extended_id
            )
            # 发送帧
            self.bus.send(can_frame, timeout=timeout)
            # print(f"发送成功 | ID: 0x{arbitration_id:X} | 数据: {bytes(data).hex()}")
            return True
        except can.CanError as e:
            print(f"发送失败 | ID: 0x{arbitration_id:X} | 错误: {e}")
            return False
    
    def _listen_loop(self, callback=None):
        """内部监听循环"""
        while self._is_listening:
            try:
                msg = self.bus.recv(timeout=0.1)  # 短超时，避免阻塞退出
                if msg:
                    recv_data = bytes(msg.data).hex()
                    # print(f"接收数据 | ID: 0x{msg.arbitration_id:X} | 数据: {recv_data}")
                    if callback:
                        callback(msg)  # 回调函数处理接收的数据
            except Exception as e:
                if self._is_listening:  # 仅在监听状态时打印错误
                    print(f"监听异常: {e}")
    
    def start_listening(self, callback=None):
        """启动后台监听线程"""
        if not self.bus:
            print("CAN总线未连接，请先调用connect()")
            return
        
        if self._is_listening:
            print("已在监听中，无需重复启动")
            return
        
        self._is_listening = True
        self.listener_thread = threading.Thread(target=self._listen_loop, args=(callback,), daemon=True)
        self.listener_thread.start()
        print("后台监听已启动")
    
    def stop_listening(self):
        """停止后台监听"""
        self._is_listening = False
        if self.listener_thread:
            self.listener_thread.join(timeout=1)
        # print("后台监听已停止")
    
    def send_and_wait_response(self, 
                               arbitration_id: int, 
                               data: Union[List[int], bytes], 
                               response_id: Optional[int] = None,
                               timeout: float = 2.0) -> Optional[can.Message]:
        """
        发送数据并等待指定ID的响应
        
        :param arbitration_id: 发送的CAN ID
        :param data: 发送的数据
        :param response_id: 期望接收的响应ID（None表示接收所有ID）
        :param timeout: 等待响应超时时间（秒）
        :return: 接收到的响应帧，超时返回None
        """
        if not self.bus:
            print("CAN总线未连接，请先调用connect()")
            return None
        
        # 发送数据
        if not self.send(arbitration_id, data):
            return None
        
        # 等待响应
        start_time = time.time()
        while time.time() - start_time < timeout:
            msg = self.bus.recv(timeout=0.1)
            if msg:
                if response_id is None or msg.arbitration_id == response_id:
                    # print(f"收到目标响应 | ID: 0x{msg.arbitration_id:X} | 数据: {bytes(msg.data).hex()}")
                    return msg
        print(f"等待响应超时（{timeout}秒）")
        return None
    
    def close(self):
        """关闭CAN总线连接"""
        self.stop_listening()
        if self.bus:
            self.bus.shutdown()
            # print("CAN总线已关闭")



class MotorController:
    """电机控制类，基于CANCommunicator封装具体电机指令"""
    
    def __init__(self, motor_id: int, can_comm: CANCommunicator):
        """
        初始化电机控制器
        :param motor_id: 电机CAN ID（如0x006）
        :param can_comm: 已初始化的CANCommunicator实例
        """
        self.motor_id = motor_id  # 电机ID（对应006）
        self.can_comm = can_comm  # 复用CAN通信实例
        # 固定指令段定义（可根据协议扩展）
        self.CMD_SET_SPEED = [0x01, 0x09]  # 设置速度的固定指令段（0109）
        self.PULSES_PER_REV = 65536  # 每转脉冲数（协议规定）
        self.CMD_SET_POS = [0x01, 0x0A]  # 设置位置的固定指令段，需按实际协议修改
        self.CMD_SET_ACC = [0x01, 0x0B]  # 设置加速度的固定指令段，需按实际协议修改
        self.CMD_SET_DEC = [0x01, 0x0C]  # 设置减速度的固定指令段，需按实际协议修改     
        self.CMD_SET_CURRENT = [0x01, 0x08]   # 构造电流指令数据段（固定指令头01 08 + 电流4字节 + 00 00）
        self.CMD_SET_MODE = [0x01, 0x0F]  # 设置工作模式的固定指令段（010F）

    def enable_motor(self) -> bool:
        enable_data = [0x01, 0x10, 0x00, 0x00, 0x00, 0x01, 0x00, 0x00]
        # 发完等待电机返回（ID 默认等于 motor_id）
        resp = self.can_comm.send_and_wait_response(
            arbitration_id=self.motor_id,
            data=enable_data,
            response_id=self.motor_id   # 一般返回ID与发送ID一致
        )
        if resp is None:
            return False
        # print("电机使能成功！")
        return True

    
    def disable_motor(self) -> bool:
        """失能电机：发送006#0110000000000000（示例指令，假设最后一位为0）"""
        # 指令数据：01 10 00 00 00 00 00 00
        disable_data = [0x01, 0x10, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00]
        resp = self.can_comm.send_and_wait_response(
            arbitration_id=self.motor_id,
            data=disable_data,
            response_id=self.motor_id   # 一般返回ID与发送ID一致
        )
        if resp is None:
            return False
        print("电机失能成功！")
        return True
    
    def set_working_mode(self, mode: int) -> bool:
        """
        设置电机工作模式（模式1-5对应数据00000001~00000005）
        
        :param mode: 工作模式编号（1-5）
        :return: 发送成功返回True，模式无效返回False
        
        指令格式：电机ID#01 0F 00 00 00 00 00 [模式值]
        示例：模式1 → 数据段：01 0F 00 00 00 01 00 00
        """
        # 校验模式有效性
        if not 1 <= mode <= 5:
            print(f"工作模式无效！仅支持1-5，当前输入：{mode}")
            return False
        # 构造模式数据（仅最后1字节为模式值，其余补0）
        mode_data = [0x00, 0x00, 0x00, mode, 0x00, 0x00]
        # 固定指令头01 0F + 模式数据（填充至8字节）
        data = self.CMD_SET_MODE + mode_data
        # 发送CAN帧
        resp = self.can_comm.send_and_wait_response(
            arbitration_id=self.motor_id,
            data=data,
            response_id=self.motor_id   # 一般返回ID与发送ID一致
        )
        if resp is None:
            return False
        # print("工作模式设置成功！")
        return True

    
    def set_target_speed(self, rpm: float) -> bool:
        """
        设置电机目标速度（精确换算）
        
        :param rpm: 目标速度（单位：RPM）
        :return: 发送成功返回True
        
        换算公式：速度参数 = rpm × 65536 ÷ 60
        示例：10RPM = 10×65536÷60 = 10922.666... ≈ 0x2AAA（取整）
        """
        # 1. 按协议公式计算速度参数（每秒脉冲数）
        speed_param = rpm * self.PULSES_PER_REV / 60
        # 2. 转为整数（协议用整数表示）
        speed_param_int = int(round(speed_param))
        # 3. 拆分为4字节（大端序：高位在前，对应00 00 2A AA）
        speed_bytes = [
            (speed_param_int >> 24) & 0xFF,  # 第3字节：00
            (speed_param_int >> 16) & 0xFF,  # 第4字节：00
            (speed_param_int >> 8) & 0xFF,   # 第5字节：2A（0x2AAA >>8 = 0x2A）
            speed_param_int & 0xFF           # 第6字节：AA（0x2AAA & 0xFF = 0xAA）
        ]
        # 4. 构造完整数据段：01 09 + 00 00 2A AA + 00 00
        data = self.CMD_SET_SPEED + speed_bytes + [0x00, 0x00]
        # 5. 发送CAN帧
        resp = self.can_comm.send_and_wait_response(
            arbitration_id=self.motor_id,
            data=data,
            response_id=self.motor_id   # 一般返回ID与发送ID一致
        )
        if resp is None:
            return False
        # print("目标速度设置成功！")
        return True
    
    def set_target_position(self, angle: float) -> bool:
        """
        设置电机目标位置（角度转脉冲数）
        
        :param angle: 目标角度（单位：°，如180°）
        :return: 发送成功返回True
        
        换算公式：位置参数 = angle / 360 × 65536
        示例：180° = 180/360×65536 = 32768 = 0x00008000
        """
        # 1. 按协议公式计算位置参数（脉冲数）
        pos_param = angle / 360 * 65536
        pos_param_int = int(round(pos_param))
        # 2. 拆分为4字节（大端序：高位在前）
        pos_bytes = [
            (pos_param_int >> 24) & 0xFF,  # 第3字节：00
            (pos_param_int >> 16) & 0xFF,  # 第4字节：00
            (pos_param_int >> 8) & 0xFF,   # 第5字节：80（0x8000 >>8 = 0x80）
            pos_param_int & 0xFF           # 第6字节：00（0x8000 & 0xFF = 0x00）
        ]
        # 3. 构造位置指令数据段（假设固定指令头为01 0A，需根据实际协议调整）
        
        data = self.CMD_SET_POS + pos_bytes + [0x00, 0x00]
        # 4. 发送CAN帧
        resp = self.can_comm.send_and_wait_response(
            arbitration_id=self.motor_id,
            data=data,
            response_id=self.motor_id   # 一般返回ID与发送ID一致
        )
        if resp is None:
            return False
        # print("目标角度设置成功！")
        return True

    def set_acc_speed(self, rpm_per_s: float) -> bool:
        """
        设置电机加速度（rpm/s转脉冲数）
        
        :param rpm_per_s: 加减速值（单位：rpm/s，如2000rpm/s）
        :return: 发送成功返回True
        
        换算公式：加减速参数 = rpm_per_s × 65536 ÷ 60（32位有符号数）
        示例：2000rpm/s = 2000×65536÷60 ≈ 2184533 = 0x00215555
        """
        # 1. 按协议公式计算加减速参数（每秒速度变化脉冲数）
        acc_param = rpm_per_s * 65536 / 60
        acc_param_int = int(round(acc_param))
        # 2. 拆分为4字节（大端序：高位在前，32位有符号数）
        acc_bytes = [
            (acc_param_int >> 24) & 0xFF,  # 第3字节：00（0x00215555 >>24 = 0x00）
            (acc_param_int >> 16) & 0xFF,  # 第4字节：21（0x00215555 >>16 = 0x21）
            (acc_param_int >> 8) & 0xFF,   # 第5字节：55（0x00215555 >>8 = 0x5555 >>8 = 0x55）
            acc_param_int & 0xFF           # 第6字节：55（0x00215555 & 0xFF = 0x55）
        ]
        # 3. 构造加减速指令数据段（假设固定指令头为01 0B/01 0C，需根据实际协议调整）
        # 若需分别设置加/减速，可拆分为两个函数，此处示例合并为一个（或传参区分）
        data = self.CMD_SET_ACC + acc_bytes + [0x00, 0x00]  # 加速度示例
        # 4. 发送CAN帧
        resp = self.can_comm.send_and_wait_response(
            arbitration_id=self.motor_id,
            data=data,
            response_id=self.motor_id   # 一般返回ID与发送ID一致
        )
        if resp is None:
            return False
        # print("目标加速度设置成功！")
        return True
    
    def set_dec_speed(self, rpm_per_s: float) -> bool:
        """
        设置电机减速度（rpm/s转脉冲数）
        
        :param rpm_per_s: 加减速值（单位：rpm/s，如2000rpm/s）
        :return: 发送成功返回True
        
        换算公式：加减速参数 = rpm_per_s × 65536 ÷ 60（32位有符号数）
        示例：2000rpm/s = 2000×65536÷60 ≈ 2184533 = 0x00215555
        """
        # 1. 按协议公式计算加减速参数（每秒速度变化脉冲数）
        acc_param = rpm_per_s * 65536 / 60
        acc_param_int = int(round(acc_param))
        # 2. 拆分为4字节（大端序：高位在前，32位有符号数）
        acc_bytes = [
            (acc_param_int >> 24) & 0xFF,  # 第3字节：00（0x00215555 >>24 = 0x00）
            (acc_param_int >> 16) & 0xFF,  # 第4字节：21（0x00215555 >>16 = 0x21）
            (acc_param_int >> 8) & 0xFF,   # 第5字节：55（0x00215555 >>8 = 0x5555 >>8 = 0x55）
            acc_param_int & 0xFF           # 第6字节：55（0x00215555 & 0xFF = 0x55）
        ]
        # 3. 构造加减速指令数据段（假设固定指令头为01 0B/01 0C，需根据实际协议调整）
        # 若需分别设置加/减速，可拆分为两个函数，此处示例合并为一个（或传参区分）
        data = self.CMD_SET_DEC + acc_bytes + [0x00, 0x00]  # 减速度示例
        # 4. 发送CAN帧
        resp = self.can_comm.send_and_wait_response(
            arbitration_id=self.motor_id,
            data=data,
            response_id=self.motor_id   # 一般返回ID与发送ID一致
        )
        if resp is None:
            return False
        # print("目标减速度设置成功！")
        return True
    
    def set_target_current(self, current: int) -> bool:
        """
        设置电机目标电流（十进制转十六进制）
        
        :param current: 目标电流值（十进制整数）
        :return: 发送成功返回True
        
        指令格式：电机ID#01 08 [电流值4字节] 00 00
        示例：电流值100 → 转为十六进制0x64 → 数据段：01 08 00 00 00 64 00 00
        """
        # 1. 将十进制电流值转为4字节（大端序，高位在前）
        current_bytes = [
            (current >> 24) & 0xFF,  # 第3字节
            (current >> 16) & 0xFF,  # 第4字节
            (current >> 8) & 0xFF,   # 第5字节
            current & 0xFF           # 第6字节
        ]
        # 3. 发送CAN帧
        data = self.CMD_SET_CURRENT + current_bytes + [0x00, 0x00]
        resp = self.can_comm.send_and_wait_response(
            arbitration_id=self.motor_id,
            data=data,
            response_id=self.motor_id   # 一般返回ID与发送ID一致
        )
        if resp is None:
            return False
        # print("目标电流设置成功！")
        return True
    

    def config_position_control_mode(self, speed: float, current: int, angle: float, motor_id: int = None) -> bool:
        """
        配置位置控制模式（模式5）的完整参数流程
        
        :param speed: 目标速度（RPM）
        :param current: 目标电流（十进制）
        :param angle: 目标位置（角度°）
        :param motor_id: 可选，动态指定电机ID（默认使用初始化时的motor_id）
        :return: 全部配置成功返回True，否则返回False
        """
        # 优先使用传入的motor_id，否则用初始化的ID
        target_motor_id = motor_id if motor_id is not None else self.motor_id
        
        try:
            # print(f"开始配置位置控制模式（电机ID: 0x{target_motor_id:X}）...")
            
            # 1. 使能电机
            # print("步骤1：使能电机")
            if not self.enable_motor():
                print("电机使能失败！")
                return False
            
            # 2. 设置工作模式为5（位置控制模式）
            # print("步骤2：设置位置控制模式（模式5）")
            if not self.set_working_mode(mode=5):
                print("工作模式设置失败！")
                return False
            
            # 3. 设置目标速度
            # print(f"步骤3：设置速度为{speed}RPM")
            if not self.set_target_speed(rpm=speed):
                print("速度设置失败！")
                return False
            
            # 4. 设置目标电流
            # print(f"步骤4：设置电流为{current}")
            if not self.set_target_current(current=current):
                print("电流设置失败！")
                return False
            
            # 5. 设置目标位置
            # print(f"步骤5：设置位置为{angle}°")
            if not self.set_target_position(angle=angle):
                print("位置设置失败！")
                return False
            
            # print("位置控制模式参数配置完成！")
            return True
        
        except Exception as e:
            print(f"配置位置控制模式异常：{e}")
            return False
        
    def config_online_position_control_mode(self, speed: float, current: int, angle: float, acc: int, dec: int, motor_id: int = None) -> bool:
        """
        配置轮廓位置控制模式（模式1）的完整参数流程
        
        :param speed: 目标速度（RPM）
        :param current: 目标电流（十进制）
        :param angle: 目标位置（角度°）
        :param motor_id: 可选，动态指定电机ID（默认使用初始化时的motor_id）
        :param acc: 加速度（rpm/s）
        :param dec: 减速度（rpm/s）
        :return: 全部配置成功返回True，否则返回False
        """
        # 优先使用传入的motor_id，否则用初始化的ID
        target_motor_id = motor_id if motor_id is not None else self.motor_id
        
        try:
            # print(f"开始配置位置控制模式（电机ID: 0x{target_motor_id:X}）...")
            
            # 1. 使能电机
            # print("步骤1：使能电机")
            if not self.enable_motor():
                print("电机使能失败！")
                return False
            
            # 2. 设置工作模式为5（位置控制模式）
            # print("步骤2：设置轮廓位置控制模式（模式1）")
            if not self.set_working_mode(mode=1):
                print("工作模式设置失败！")
                return False
            
            # 3. 设置目标速度
            # print(f"步骤3：设置速度为{speed}RPM")
            if not self.set_target_speed(rpm=speed):
                print("速度设置失败！")
                return False
            
            # 4. 设置目标加速度
            # print(f"步骤4：设置加速度为{acc}")
            if not self.set_acc_speed(rpm_per_s=acc):
                print("加速度设置失败！")
                return False

            # 5. 设置目标减速度
            # print(f"步骤5：设置减速度为{dec}")
            if not self.set_dec_speed(rpm_per_s=dec):
                print("减速度设置失败！")
                return False

            # 6. 设置目标电流
            # print(f"步骤6：设置电流为{current}")
            if not self.set_target_current(current=current):
                print("电流设置失败！")
                return False

            # 7. 设置目标位置
            # print(f"步骤7：设置位置为{angle}°")
            if not self.set_target_position(angle=angle):
                print("位置设置失败！")
                return False
            
            # print("轮廓位置控制模式参数配置完成！")
            return True
        
        except Exception as e:
            print(f"配置轮廓位置控制模式异常：{e}")
            return False

        
    def config_current_control_mode(self, current: int, motor_id: int = None) -> bool:
        """
        配置位置控制模式（模式5）的完整参数流程
        
        :param speed: 目标速度（RPM）
        :param current: 目标电流（十进制）
        :param angle: 目标位置（角度°）
        :param motor_id: 可选，动态指定电机ID（默认使用初始化时的motor_id）
        :return: 全部配置成功返回True，否则返回False
        """
        # 优先使用传入的motor_id，否则用初始化的ID
        target_motor_id = motor_id if motor_id is not None else self.motor_id
        
        try:
            # print(f"开始配置电流控制模式（电机ID: 0x{target_motor_id:X}）...")
            
            # 1. 使能电机
            # print("步骤1：使能电机")
            if not self.enable_motor():
                print("电机使能失败！")
                return False
            
            # 2. 设置工作模式为5（位置控制模式）
            # print("步骤2：设置电流控制模式（模式4）")
            if not self.set_working_mode(mode=4):
                print("工作模式设置失败！")
                return False
            
            # 4. 设置目标电流
            # print(f"步骤4：设置电流为{current}")
            if not self.set_target_current(current=current):
                print("电流设置失败！")
                return False
            
            # print("电流控制模式参数配置完成！")
            return True
        
        except Exception as e:
            print(f"配置电流控制模式异常：{e}")
            return False

    def disable_motor_completely(self) -> bool:
        """
        电机完全失能（包含失能指令发送）
        :return: 失能成功返回True，失败返回False
        """
        try:
            # print(f"开始失能电机（ID: 0x{self.motor_id:X}）...")
            
            # 发送失能指令（对应之前定义的disable_motor方法）
            if self.disable_motor():
                # print(f"电机0x{self.motor_id:X}失能成功！")
                return True
            else:
                print(f"电机0x{self.motor_id:X}失能失败！")
                return False
        
        except Exception as e:
            print(f"电机失能异常：{e}")
            return False
        
    def get_current_angle(self, timeout: float = 2.0) -> Optional[float]:
        """
        读取电机当前角度值
        
        :param timeout: 等待响应超时时间（秒）
        :return: 当前角度值（°），失败返回None
        
        指令格式：发送ID#0307000000000000，接收ID#0407[角度值4字节]0000
        角度换算：角度值脉冲数 / 65536 × 360°（1圈=65536脉冲=360°）
        """
        # 构造读取角度指令（03 07 00 00 00 00 00 00）
        read_data = [0x03, 0x07, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00]
        
        try:
            # print(f"读取电机{self.motor_id}当前角度...")
            # 发送读取指令并等待响应
            response = self.can_comm.send_and_wait_response(
                arbitration_id=self.motor_id,
                data=read_data,
                response_id=self.motor_id,
                timeout=timeout
            )
            
            if not response:
                print("读取角度超时，未收到响应")
                return None
            
            # 解析响应数据：04 07 [角度值4字节] 00 00
            response_data = response.data
            if len(response_data) < 6 or response_data[0] != 0x04 or response_data[1] != 0x07:
                print("响应数据格式错误")
                return None
            
            # 提取角度值4字节（第2-5字节），转为十进制脉冲数
            # 提取脉冲数
            angle_pulses = (
                (response_data[2] << 24) |
                (response_data[3] << 16) |
                (response_data[4] << 8)  |
                response_data[5]
            )

            # 换算成原始角度（可能非常大）
            raw_angle = angle_pulses / 65536.0 * 360.0

            # -----【关键部分：限制到 -180° ~ +180°】-----
            angle_mod = (raw_angle + 180.0) % 360.0 - 180.0
            # --------------------------------------------

            current_angle = angle_mod
            
            # print(f"电机{self.motor_id}当前角度：{current_angle:.2f}°（脉冲数：{angle_pulses}）")
            return current_angle
        
        except Exception as e:
            print(f"读取角度异常：{e}")
            return None

    def get_current_current(self, timeout: float = 2.0) -> Optional[float]:
        """
        读取电机当前电流值（单位：mA，区分正负方向）

        协议：
        发送：03 05 00 00 00 00 00 00
        接收：04 05 [电流值 int32] 00 00

        说明：
        - 正值：正向驱动电流
        - 负值：反向/再生电流
        """
        read_data = [0x03, 0x05, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00]

        try:
            response = self.can_comm.send_and_wait_response(
                arbitration_id=self.motor_id,
                data=read_data,
                response_id=self.motor_id,
                timeout=timeout
            )

            if not response:
                print("读取电流超时，未收到响应")
                return None

            data = response.data
            if len(data) < 6 or data[0] != 0x04 or data[1] != 0x05:
                print("电流响应数据格式错误")
                return None

            # ✅ 正确解析：4 字节有符号 int32（补码）
            current_mA = int.from_bytes(
                bytes(data[2:6]),
                byteorder='big',
                signed=True
            )

            return current_mA

        except Exception as e:
            print(f"读取电流异常：{e}")
            return None
        

    def get_current_speed(self, timeout: float = 2.0) -> Optional[float]:
        """
        读取电机当前速度（单位：RPM，区分正负方向）

        协议：
        发送：03 06 00 00 00 00 00 00
        接收：04 06 [速度参数 int32] 00 00

        换算公式：
        rpm = speed_param × 60 ÷ 65536
        """
        read_data = [0x03, 0x06, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00]

        try:
            resp = self.can_comm.send_and_wait_response(
                arbitration_id=self.motor_id,
                data=read_data,
                response_id=self.motor_id,
                timeout=timeout
            )

            if resp is None:
                return None

            data = resp.data
            if len(data) < 6 or data[0] != 0x04 or data[1] != 0x06:
                return None

            # ✅ 正确解析：4 字节有符号 int32（补码）
            speed_param = int.from_bytes(
                bytes(data[2:6]),
                byteorder='big',
                signed=True
            )

            # 脉冲 → rpm
            rpm = speed_param * 60.0 / self.PULSES_PER_REV

            return rpm

        except Exception as e:
            print(f"读取速度异常：{e}")
            return None



    def get_motor_state(self, timeout: float = 2.0) -> Optional[MotorState]:
        """
        读取电机完整状态：
        - 角度（deg，限制到 [-180, 180)）
        - 速度（rpm，有正负）
        - 电流（mA）
        - 力矩（Nm）
        """

        try:
            # ---------- 1. 角度 ----------
            angle = self.get_current_angle(timeout)
            if angle is None:
                return None

            # ---------- 2. 速度 ----------
            speed_rpm = self.get_current_speed(timeout)
            if speed_rpm is None:
                return None

            # ---------- 3. 电流 ----------
            current_mA = self.get_current_current(timeout)
            if current_mA is None:
                return None

            # ---------- 4. 电流 → 力矩 ----------
            # 转矩系数：6 Nm / A
            torque = current_mA * 1e-3 * 6.0   # Nm

            return MotorState(
                angle_deg=angle,
                speed_rpm=speed_rpm,
                # current_mA=current_mA,
                torque_Nm=torque
            )

        except Exception as e:
            print(f"读取电机状态异常：{e}")
            return None








# =======================================================================
#                    一站式工具函数封装（方便在其他地方直接调用）
# =======================================================================

def set_angle(motor_id: int, speed: float, current: int, angle: float, 
                           channel: str = 'can0', bustype: str = 'socketcan', bitrate: int = 1000000) -> bool:
    """
    位置控制模式配置工具函数（一站式调用）
    
    :param motor_id: 电机ID（如0x007）
    :param speed: 目标速度（RPM）
    :param current: 目标电流（十进制）
    :param angle: 目标位置（角度°）
    :param channel: CAN接口（默认can0）
    :param bustype: CAN总线类型（默认socketcan）
    :param bitrate: 波特率（默认500000）
    :return: 配置成功返回True
    """
    # 初始化CAN通信
    can_comm = CANCommunicator(channel=channel, bustype=bustype, bitrate=bitrate)
    if not can_comm.connect():
        return False
    
    # 初始化电机控制器
    motor = MotorController(motor_id=motor_id, can_comm=can_comm)
    
    try:
        # 调用配置函数
        return motor.config_position_control_mode(speed=speed, current=current, angle=angle)
    finally:
        can_comm.close()

def set_online_angle(motor_id: int, speed: float, current: int, acc: int, dec: int, angle: float, 
                           channel: str = 'can0', bustype: str = 'socketcan', bitrate: int = 1000000) -> bool:
    """
    轮廓位置控制模式配置工具函数（一站式调用）
    
    :param motor_id: 电机ID（如0x007）
    :param speed: 目标速度（RPM）
    :param current: 目标电流（十进制）
    :param acc: 加速度（rpm/s）
    :param dec: 减速度（rpm/s）
    :param angle: 目标位置（角度°）
    :param channel: CAN接口（默认can0）
    :param bustype: CAN总线类型（默认socketcan）
    :param bitrate: 波特率（默认500000）
    :return: 配置成功返回True
    """
    # 初始化CAN通信
    can_comm = CANCommunicator(channel=channel, bustype=bustype, bitrate=bitrate)
    if not can_comm.connect():
        return False
    
    # 初始化电机控制器
    motor = MotorController(motor_id=motor_id, can_comm=can_comm)
    
    try:
        # 调用配置函数
        return motor.config_online_position_control_mode(speed=speed, current=current, angle=angle, acc=acc, dec=dec)
    finally:
        can_comm.close()



def set_current(motor_id: int, current: int, 
                           channel: str = 'can0', bustype: str = 'socketcan', bitrate: int = 1000000) -> bool:
    """
    电流控制模式配置工具函数（一站式调用）
    
    :param motor_id: 电机ID（如0x007）
    :param current: 目标电流（十进制）
    :param channel: CAN接口（默认can0）
    :param bustype: CAN总线类型（默认socketcan）
    :param bitrate: 波特率（默认1000000）
    :return: 配置成功返回True
    """
    # 初始化CAN通信
    can_comm = CANCommunicator(channel=channel, bustype=bustype, bitrate=bitrate)
    if not can_comm.connect():
        return False
    
    # 初始化电机控制器
    motor = MotorController(motor_id=motor_id, can_comm=can_comm)
    
    try:
        # 调用配置函数
        return motor.config_current_control_mode(current=current)
    finally:
        can_comm.close()


def set_torque(motor_id: int,
               torque_nm: float,
               channel: str = 'can0',
               bustype: str = 'socketcan',
               bitrate: int = 1000000,
               Kt_out: float = 6.0,
               max_mA: int = 5000,
               min_mA: int = -5000) -> bool:
    """
    力矩控制接口（把目标力矩转换为 mA 后通过 CAN 下发电流控制）
    参数说明：
      motor_id: 电机ID（如 7 或 0x007）
      torque_nm: 目标力矩，单位 Nm（可以为负）
      Kt_out: 输出轴转矩常数，单位 Nm/A（已固定为 6.0，默认）
      max_mA/min_mA: 电流限幅，单位 mA（根据你的驱动器改）
    返回：
      True 表示下发成功（由 motor.config_current_control_mode 返回）
    """
    # 1) 由力矩计算电流（A -> mA）
    # I[A] = torque[Nm] / Kt_out[Nm/A]
    current_A = torque_nm / Kt_out
    current_mA = int(round(current_A * 1000.0))

    # 2) 限幅（防止超出驱动器/电机限制）
    if current_mA > max_mA:
        current_mA = max_mA
    elif current_mA < min_mA:
        current_mA = min_mA

    # 3) 初始化 CAN 通信
    can_comm = CANCommunicator(channel=channel, bustype=bustype, bitrate=bitrate)
    if not can_comm.connect():
        return False

    motor = MotorController(motor_id=motor_id, can_comm=can_comm)

    try:
        # 4) 下发电流（mA）-- 假设 motor.config_current_control_mode 接收十进制 mA 整数
        return motor.config_current_control_mode(current=current_mA)
    finally:
        can_comm.close()




def motor_disable(motor_id: int, 
                         channel: str = 'can0', 
                         bustype: str = 'socketcan', 
                         bitrate: int = 1000000) -> bool:
    """
    一站式电机失能函数（无需提前初始化类）
    
    :param motor_id: 需失能的电机ID（如0x007）
    :param channel: CAN接口（默认can0）
    :param bustype: CAN总线类型（默认socketcan）
    :param bitrate: 波特率（默认500000）
    :return: 失能成功返回True
    """
    # 初始化CAN通信
    can_comm = CANCommunicator(channel=channel, bustype=bustype, bitrate=bitrate)
    if not can_comm.connect():
        return False
    
    # 初始化电机控制器并执行失能
    motor = MotorController(motor_id=motor_id, can_comm=can_comm)
    try:
        return motor.disable_motor_completely()
    finally:
        can_comm.close()


def get_current_angle(motor_id: int, 
                     channel: str = 'can0', 
                     bustype: str = 'socketcan', 
                     bitrate: int = 1000000) -> Optional[float]:
    """
    一站式读取电机角度函数
    
    :param motor_id: 电机ID（如0x002）
    :param channel: CAN接口（默认can0）
    :param bustype: CAN总线类型（默认socketcan）
    :param bitrate: 波特率（默认1000000）
    :param auto_setup: 是否自动配置CAN接口（默认True）
    :return: 当前角度值（°），失败返回None
    """
    
    # 初始化CAN通信
    can_comm = CANCommunicator(channel=channel, bustype=bustype, bitrate=bitrate)
    if not can_comm.connect():
        return False
    
    motor = MotorController(motor_id=motor_id, can_comm=can_comm)
    try:
        return motor.get_current_angle()
    finally:
        can_comm.close()

def get_current_current(motor_id: int, 
                     channel: str = 'can0', 
                     bustype: str = 'socketcan', 
                     bitrate: int = 1000000) -> Optional[float]:
    """
    一站式读取电机电流函数
    
    :param motor_id: 电机ID（如0x002）
    :param channel: CAN接口（默认can0）
    :param bustype: CAN总线类型（默认socketcan）
    :param bitrate: 波特率（默认1000000）
    :param auto_setup: 是否自动配置CAN接口（默认True）
    :return: 当前电流值（°），失败返回None
    """
    # 初始化CAN通信
    can_comm = CANCommunicator(channel=channel, bustype=bustype, bitrate=bitrate)
    if not can_comm.connect():
        return False
    motor = MotorController(motor_id=motor_id, can_comm=can_comm)
    try:
        return motor.get_current_current()
    finally:
        can_comm.close()


def set_angles(
        motor_ids: list,
        speeds: list,
        currents: list,
        angles: list,
        channel: str = 'can0',
        bustype: str = 'socketcan',
        bitrate: int = 1000000) -> bool:
    """
    多电机位置控制模式（一站式调用，可用于任意轴机械臂）
    
    :param motor_ids: 电机ID列表，例如 [1,2,3,4,5]
    :param speeds: 每个电机目标速度（RPM），例如 [30,30,30,30,30]
    :param currents: 每个电机目标电流（十进制），例如 [2000,2000,...]
    :param angles: 每个电机目标角度（°），例如 [10, 20, 30, 40, 50]
    :param channel: CAN通道，默认 can0
    :param bustype: 总线类型（默认 socketcan）
    :param bitrate: CAN 波特率
    :return: 所有电机配置成功返回 True，否则 False
    """

    # 参数长度检查
    n = len(motor_ids)
    if not (len(speeds) == len(currents) == len(angles) == n):
        print("参数数组长度不一致！")
        return False

    # 初始化CAN通信
    can_comm = CANCommunicator(channel=channel, bustype=bustype, bitrate=bitrate)
    if not can_comm.connect():
        return False

    motors = [MotorController(motor_id=motor_ids[i], can_comm=can_comm) for i in range(n)]

    try:
        for i in range(n):
            # print(f"\n=== 配置第 {i+1} 个电机（ID=0x{motor_ids[i]:X}） ===")

            ok = motors[i].config_position_control_mode(
                speed=speeds[i],
                current=currents[i],
                angle=angles[i],
                motor_id=motor_ids[i]
            )

            if not ok:
                print(f"❌ 电机 {motor_ids[i]} 配置失败！")
                return False

        # print("\n🎉 所有电机位置控制模式配置完成！")
        return True

    finally:
        can_comm.close()

def set_online_angles(
        motor_ids: list,
        speeds: list,
        currents: list,
        angles: list,
        accs: list,
        decs: list,
        channel: str = 'can0',
        bustype: str = 'socketcan',
        bitrate: int = 1000000) -> bool:
    """
    多电机轮廓位置控制模式（一站式调用，可用于任意轴机械臂）
    
    :param motor_ids: 电机ID列表，例如 [1,2,3,4,5]
    :param speeds: 每个电机目标速度（RPM），例如 [30,30,30,30,30]
    :param currents: 每个电机目标电流（十进制），例如 [2000,2000,...]
    :param angles: 每个电机目标角度（°），例如 [10, 20, 30, 40, 50]
    :param accs: 每个电机加速度（rpm/s），例如 [2000,2000,...]
    :param decs: 每个电机减速度（rpm/s），例如 [2000,2000,...]
    :param channel: CAN通道，默认 can0
    :param bustype: 总线类型（默认 socketcan）
    :param bitrate: CAN 波特率
    :return: 所有电机配置成功返回 True，否则 False
    """

    # 参数长度检查
    n = len(motor_ids)
    if not (len(speeds) == len(currents) == len(angles) == len(accs) == len(decs) == n):
        print("参数数组长度不一致！")
        return False

    # 初始化CAN通信
    can_comm = CANCommunicator(channel=channel, bustype=bustype, bitrate=bitrate)
    if not can_comm.connect():
        return False
    motors = [MotorController(motor_id=motor_ids[i], can_comm=can_comm) for i in range(n)]
    try:
        for i in range(n):
            # print(f"\n=== 配置第 {i+1} 个电机（ID=0x{motor_ids[i]:X}） ===")

            ok = motors[i].config_online_position_control_mode(
                speed=speeds[i],
                current=currents[i],
                angle=angles[i],
                acc=accs[i],
                dec=decs[i],
                motor_id=motor_ids[i]
            )
            if not ok:
                print(f"❌ 电机 {motor_ids[i]} 配置失败！")
                return False
        # print("\n🎉 所有电机轮廓位置控制模式配置完成！")
        return True
    finally:
        can_comm.close()


def motors_disable(
        motor_ids: list,
        channel: str = 'can0',
        bustype: str = 'socketcan',
        bitrate: int = 1000000) -> bool:
    """
    一站式多电机失能函数（支持任意数量）
    
    :param motor_ids: 电机ID列表，例如 [1,2,3,4,5]
    :param channel: CAN接口（默认can0）
    :param bustype: CAN总线类型（默认socketcan）
    :param bitrate: 波特率（默认1000000）
    :return: 所有电机失能成功返回True，否则False
    """
    # 初始化 CAN 通信
    can_comm = CANCommunicator(channel=channel, bustype=bustype, bitrate=bitrate)
    if not can_comm.connect():
        print("CAN连接失败")
        return False
    try:
        for motor_id in motor_ids:
            # print(f"\n=== 正在失能电机 ID=0x{motor_id:X} ===")

            motor = MotorController(motor_id=motor_id, can_comm=can_comm)

            if not motor.disable_motor_completely():
                print(f"❌ 电机 0x{motor_id:X} 失能失败！")
                return False
        # print("\n🎉 所有电机已成功失能！")
        return True
    finally:
        can_comm.close()

def set_currents(motor_ids: list, currents: list,
                 channel: str = 'can0',
                 bustype: str = 'socketcan',
                 bitrate: int = 1000000) -> bool:
    """
    多电机电流控制模式配置函数（支持任意数量电机）
    
    :param motor_ids: 电机ID列表，例如 [1,2,3,4,5,6]
    :param currents: 对应的电流列表，例如 [200,150,180,220,130,110]
    :param channel: CAN接口（默认can0）
    :param bustype: CAN总线类型（默认socketcan）
    :param bitrate: 波特率（默认1000000）
    :return: 全部配置成功返回True，否则False
    """

    # 输入长度检查
    if len(motor_ids) != len(currents):
        print("❌ motor_ids 和 currents 长度不一致！")
        return False
    # 初始化 CAN 通信（只初始化一次）
    can_comm = CANCommunicator(channel=channel, bustype=bustype, bitrate=bitrate)
    if not can_comm.connect():
        print("CAN 连接失败！")
        return False
    try:
        # 逐个电机设置电流
        for motor_id, current in zip(motor_ids, currents):
            # print(f"\n=== 设置电机 0x{motor_id:X} 电流为 {current} ===")
            motor = MotorController(motor_id=motor_id, can_comm=can_comm)
            if not motor.config_current_control_mode(current=current):
                print(f"❌ 电机 0x{motor_id:X} 设置电流失败！")
                return False
        # print("\n🎉 所有电机电流已成功设置！")
        return True
    finally:
        can_comm.close()

def set_torques(motor_ids: list, torques: list,
                Kt_out: tuple = (7.0, 7.0, 6.5, 6.5, 2.5, 2.5),
                channel: str = 'can0',
                bustype: str = 'socketcan',
                bitrate: int = 1000000,
                max_mA: int = 5000,
                min_mA: int = -5000) -> bool:
    """
    多电机力矩控制模式（自动转换为 mA 并下发到电流控制模式）

    :param motor_ids: 电机 ID 列表，例如 [1,2,3,4,5,6]
    :param torques: 对应目标力矩列表（Nm）
    :param Kt_out: 每个电机的输出轴转矩常数（Nm/A），
                   默认为六轴机械臂的标定值
    """

    # ---------- 参数检查 ----------
    if not (len(motor_ids) == len(torques) == len(Kt_out)):
        print("❌ motor_ids / torques / Kt_out 长度不一致！")
        return False

    # ---------- 初始化 CAN ----------
    can_comm = CANCommunicator(channel=channel, bustype=bustype, bitrate=bitrate)
    if not can_comm.connect():
        print("❌ CAN 连接失败！")
        return False

    try:
        for motor_id, torque_nm, kt in zip(motor_ids, torques, Kt_out):

            if kt <= 0:
                print(f"❌ 电机 0x{motor_id:X} 的 Kt_out 非法：{kt}")
                return False

            # 力矩 → 电流
            current_A = torque_nm / kt
            current_mA = int(round(current_A * 1000))

            # 限幅
            current_mA = max(min(current_mA, max_mA), min_mA)

            motor = MotorController(motor_id=motor_id, can_comm=can_comm)

            if not motor.config_current_control_mode(current=current_mA):
                print(f"❌ 电机 0x{motor_id:X} 力矩设置失败！（{current_mA} mA）")
                return False

        return True

    finally:
        can_comm.close()


def get_current_angles(motor_ids: list,
                       channel: str = 'can0',
                       bustype: str = 'socketcan',
                       bitrate: int = 1000000) -> Optional[List[float]]:
    """
    一站式多电机角度读取函数（支持任意数量电机）
    
    :param motor_ids: 电机ID列表，如 [2,3,4,5,6]
    :param channel: CAN接口（默认can0）
    :param bustype: CAN总线类型（默认socketcan）
    :param bitrate: 波特率（默认1000000）
    :return: 角度数组，例如 [10.5, 23.1, -5.3, ...]
             读取失败返回 None
    """
    # 初始化CAN
    can_comm = CANCommunicator(channel=channel, bustype=bustype, bitrate=bitrate)
    if not can_comm.connect():
        print("CAN连接失败！")
        return None
    angles = []
    try:
        for motor_id in motor_ids:
            # print(f"\n=== 读取电机 0x{motor_id:X} 的角度 ===")

            motor = MotorController(motor_id=motor_id, can_comm=can_comm)
            angle = motor.get_current_angle()

            if angle is None:
                print(f"❌ 读取电机 0x{motor_id:X} 角度失败！")
                return None
            angles.append(angle)
        # print("\n🎉 所有电机角度读取成功")
        return angles
    finally:
        can_comm.close()


def get_current_speed(motor_id: int, 
                     channel: str = 'can0', 
                     bustype: str = 'socketcan', 
                     bitrate: int = 1000000) -> Optional[float]:
    """
    一站式读取电机电流函数
    
    :param motor_id: 电机ID（如0x002）
    :param channel: CAN接口（默认can0）
    :param bustype: CAN总线类型（默认socketcan）
    :param bitrate: 波特率（默认1000000）
    :param auto_setup: 是否自动配置CAN接口（默认True）
    :return: 当前电流值（°），失败返回None
    """
    # 初始化CAN通信
    can_comm = CANCommunicator(channel=channel, bustype=bustype, bitrate=bitrate)
    if not can_comm.connect():
        return False
    motor = MotorController(motor_id=motor_id, can_comm=can_comm)
    try:
        return motor.get_current_speed()
    finally:
        can_comm.close()


def get_motor_state(motor_id: int, 
                     channel: str = 'can0', 
                     bustype: str = 'socketcan', 
                     bitrate: int = 1000000) -> Optional[float]:
    """
    一站式读取电机电流函数
    
    :param motor_id: 电机ID（如0x002）
    :param channel: CAN接口（默认can0）
    :param bustype: CAN总线类型（默认socketcan）
    :param bitrate: 波特率（默认1000000）
    :param auto_setup: 是否自动配置CAN接口（默认True）
    :return: 当前状态值（°），失败返回None
    """
    # 初始化CAN通信
    can_comm = CANCommunicator(channel=channel, bustype=bustype, bitrate=bitrate)
    if not can_comm.connect():
        return False
    motor = MotorController(motor_id=motor_id, can_comm=can_comm)
    try:
        return motor.get_motor_state()
    finally:
        can_comm.close()


def get_current_states(motor_ids: list,
                       channel: str = 'can0',
                       bustype: str = 'socketcan',
                       bitrate: int = 1000000) -> Optional[List[float]]:
    """
    一站式多电机状态读取函数（支持任意数量电机）
    
    :param motor_ids: 电机ID列表，如 [2,3,4,5,6]
    :param channel: CAN接口（默认can0）
    :param bustype: CAN总线类型（默认socketcan）
    :param bitrate: 波特率（默认1000000）
    :return: 角度数组，例如 [10.5, 23.1, -5.3, ...]
             速度数组，例如 [10.5, 23.1, -5.3, ...]
             力矩数组，例如 [1.2, -0.8, 0.0, ...]
             读取失败返回 None
    """
    # 初始化CAN
    can_comm = CANCommunicator(channel=channel, bustype=bustype, bitrate=bitrate)
    if not can_comm.connect():
        print("CAN连接失败！")
        return None
    angles = []
    speeds = []
    torques = []
    try:
        for motor_id in motor_ids:
            # print(f"\n=== 读取电机 0x{motor_id:X} 的角度 ===")

            motor = MotorController(motor_id=motor_id, can_comm=can_comm)
            state = motor.get_motor_state()

            if state is None:
                print(f"❌ 读取电机 0x{motor_id:X} 状态失败！")
                return None
            angles.append(state.angle_deg)
            speeds.append(state.speed_rpm)
            torques.append(state.torque_Nm)
        return angles,speeds,torques
    finally:
        can_comm.close()




# -------------------------- 测试验证 --------------------------
if __name__ == "__main__":
    # 初始化CAN通信
    can_comm = CANCommunicator(channel='can0', bustype='socketcan', bitrate=1000000)
    if not can_comm.connect():
        exit(1)
 
    try:
            # 2. 初始化电机控制器（电机ID=0x006）
            motor = MotorController(motor_id=0x006, can_comm=can_comm)
            # 3. 调用电机指令
            print("使能电机...")
            motor.enable_motor()
            # 4. 设置为模式4
            print("设置电机工作模式为4...")
            motor.set_working_mode(mode=4)
            # 6. 设置电机目标电流值
            print("设置电机电流为2000...")
            motor.set_target_current(current=200)  
    finally:
        can_comm.close()