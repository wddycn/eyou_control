import pinocchio as pin
import numpy as np

URDF_PATH = "/home/ycn/eyou_ws/src/eyou_display/urdf/eyou_arm.urdf"

# ------------------------------------------------------
# 只加载动力学模型（不加载 visual/collision，不使用 RobotWrapper）
# ------------------------------------------------------
model = pin.buildModelFromUrdf(URDF_PATH)
data = model.createData()

# ------------------------------------------------------
# 重力补偿函数
# ------------------------------------------------------
def compute_gravity_torque(q_list):
    """
    使用 RNEA(q, dq, ddq) 在 dq=0, ddq=0 时计算重力补偿
    τ = G(q)
    """
    q = np.array(q_list)
    dq = np.zeros_like(q)
    ddq = np.zeros_like(q)

    # 逆动力学求力矩，与 RobotWrapper 用法一致
    G = pin.rnea(model, data, q, dq, ddq)

    return G.tolist()


# ------------------------------------------------------
# 示例：6 关节
# ------------------------------------------------------
if __name__ == "__main__":
    q = [-3.807, -7.487, -65.231, 2.17, -6.449, 45.132]  # 关节角度（弧度）
    torques = compute_gravity_torque(q)
    print("重力补偿力矩 (Nm) =", torques)
