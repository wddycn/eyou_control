#!/usr/bin/env python3

# 直接导入整个模块
import eyou_parameter as eyou
import time

def motor_control():

    """单电机位置控制模式"""
    # eyou.set_angle(motor_id=2,speed=5,current=2000,angle=0)

    """单电机轮廓位置控制模式"""
    # eyou.set_online_angle(motor_id=5,speed=2,current=2000,angle=90,acc=1000,dec=1000)

    """单电机电流控制模式"""
    # eyou.set_current(motor_id=6,current=200)

    """单电机力矩控制模式"""
    # eyou.set_torque(motor_id=7, torque_nm=5.0)
    
    """单电机失能"""
    # eyou.motor_disable(motor_id=5)

    """读取单电机当前角度值"""
    # angle = eyou.get_current_angle(motor_id=5)
    # print(f"当前角度值: {angle}°")

    """读取单电机当前电流值"""
    # current = eyou.get_current_current(motor_id=5)
    # print(f"当前电流值: {current} mA")

    """读取单电机当前速度值"""
    # speed = eyou.get_current_speed(motor_id=5)
    # print(f"当前速度值: {speed} °/s")

    """多电机角度控制模式"""
    # eyou.set_angles(motor_ids=[2,3,4,5,6], speeds=[5,5,5,5,5], currents=[2000,2000,2000,2000,2000], angles=[0,0,0,0,0])

    """多电机轮廓位置控制模式"""
    # eyou.set_online_angles(motor_ids=[2,3,4,5,6], speeds=[5,5,5,5,5], currents=[1000,1000,1000,1000,1000],
    #                        angles=[0,0,0,0,0], accs=[5,5,5,5,5], decs=[5,5,5,5,5])
    # time.sleep(5)
    # eyou.set_online_angles(motor_ids=[2,3,4,5,6], speeds=[5,5,5,5,5], currents=[2000,2000,2000,2000,2000],
    #                        angles=[0,-30,-90,-90,0], accs=[10,10,10,10,10], decs=[10,10,10,10,10])
    # time.sleep(5)
    # eyou.set_online_angles(motor_ids=[2,3,4,5,6], speeds=[5,5,5,5,5], currents=[2000,2000,2000,2000,2000],
    #                        angles=[0,0,0,0,0], accs=[10,10,10,10,10], decs=[10,10,10,10,10])


    """多电机失能（急停）"""
    # eyou.motors_disable(motor_ids=[2,3,4,5,6])

    """多电机电流控制模式"""
    # eyou.set_currents(motor_ids=[3], currents=[250])

    """多电机力矩控制模式"""
    # eyou.set_torques(motor_ids=[2,3,4,5,6], torques=[-0.0009628860992131074, 1.4276232127927633, -0.0011207408805369544, 0.43525394856142396, -0.0006603118174826026])

    """读取多电机当前角度值"""
    # angles = eyou.get_current_angles([2,3,4,5,6])
    # print(angles)

    """读取单电机当前状态值"""
    # state = eyou.get_motor_state(motor_id=5)
    # print(f"当前状态值: 角度 {state.angle_deg:.3f} °, 速度 {state.speed_rpm:.3f} rpm, 电流 {state.current_mA} mA, 力矩 {state.torque_Nm:.3f} Nm")

    """读取多电机当前状态值"""
    motor_ids = [8, 9, 10, 11, 12, 13]
    angles, speeds, torques = eyou.get_current_states(motor_ids)
    print("Motor  Angle(deg)   Speed(rpm)   Torque(Nm)")
    print("---------------------------------------------")

    for mid, a, s, t in zip(motor_ids, angles, speeds, torques):
        print(f"{mid:5d}  {a:10.3f}  {s:11.3f}  {t:11.3f}")





if __name__ == '__main__':
    # 控制电机
    try:
        motor_control()
    except Exception as e:  # 捕获可能的异常
        print(f"发生错误: {e}")
