#!/usr/bin/env python3
import time
import numpy as np
import pinocchio as pin
import eyou_parameter as eyou

# -------------------------
# 参数
# -------------------------
URDF_PATH = "/home/ycn/eyou_ws/src/eyou_display/urdf/eyou_arm.urdf"
MOTOR_IDS = [8, 9, 10, 11, 12, 13]
RATE_HZ = 50
DT = 1.0 / RATE_HZ

# -------------------------
# Pinocchio 初始化
# -------------------------
model = pin.buildModelFromUrdf(URDF_PATH)
data = model.createData()

# -------------------------
# 阻尼参数（可调！）
# 单位：Nm / (rad/s)
# -------------------------
D = np.array([0.0, 0.0, 0.0, 0.0, 0.0, 0.0])

# -------------------------
# 重力补偿 + 阻尼（Freedrive）
# -------------------------
def run_gravity_compensation():
    print("Freedrive (Gravity + Damping) started. Ctrl+C to stop.")

    while True:
        # 读取状态
        angles_deg, speeds_rpm, _ = eyou.get_current_states(MOTOR_IDS)

        # 转 numpy
        angles_deg = np.asarray(angles_deg, dtype=float)
        speeds_rpm = np.asarray(speeds_rpm, dtype=float)

        # 单位转换
        q = np.radians(angles_deg)
        dq = speeds_rpm * 2 * np.pi / 60.0

        # ========== 3. 重力补偿 ==========
        g_torque = pin.computeGeneralizedGravity(model, data, q)

        # ========== 4. 阻尼耗散 ==========
        tau = g_torque - D * dq

        # ========== 5. 下发力矩 ==========
        eyou.set_torques(MOTOR_IDS, tau.tolist())

        time.sleep(DT)

# -------------------------
# 主入口
# -------------------------
if __name__ == "__main__":
    try:
        run_gravity_compensation()
    except KeyboardInterrupt:
        print("\nStopping Freedrive...")
        eyou.set_torques(MOTOR_IDS, [0.0] * len(MOTOR_IDS))
        print("Done.")
