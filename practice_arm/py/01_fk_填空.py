"""第28课 · 第一次写代码：把所有关节角设成 0，算末端在哪。

运行：
    cd ~/car_ros_book/practice_arm/py
    python3 01_fk.py

预期输出：
    我算的 tool_tcp = [ 0.1261 -0.0037  0.5853]
    应该等于        = [ 0.126  -0.004   0.585 ]

如果两个数一致，说明你抄的关节表是对的，可以进入下一步。
"""

import math

import numpy as np

# ============================================================================
# 1. 数据：从 URDF 里抄出来的关节链
#    每行 = (名字, origin 平移, origin 转角, 转轴)
#    - origin 平移：这个关节相对上一个零件装在哪
#    - origin 转角：装的时候转了多少（URDF 用弧度）
#    - 转轴：绕自己坐标系的哪个轴转；None 表示固定连接，不能转
# ============================================================================
CHAIN = [
    ("joint_base_second",  (0.125242473463226, -0.000193095267904064, 0.2035),
                           (0.0, 0.0, 3.14159265358979),   (0, 0, 1)),
    ("joint_second_third", (-0.00010051, 0.02754, 0.015),
                           (1.5708, 0.0, -3.1416),         (0, 0, -1)),
    ("joint_third_fourth", (0.0, 0.104, 0.0),
                           (-3.14159265358979, 0.0, -3.14159265358979), (0, 0, -1)),
    ("joint_fourth_fifth", (0.0, 0.08852, -0.00096),
                           (0.0, 0.0, 0.0),                (0, 0, -1)),
    ("joint_fifth_sixth",  (-0.00074152, 0.059301, 0.025031),
                           (-1.5708, 0.0, 0.0),            (0, 0, 1)),
    ("sixth_to_tool_tcp",  (0.0, 0.0, 0.115),
                           (0.0, 0.0, 0.0),                None),
]

# 五个关节的角度，单位是弧度。先全部设成 0（也就是"零点姿态"）
Q = [0.0, 0.0, 0.0, 0.0, 0.0]


# ============================================================================
# 2. 两个小工具（先当黑盒用，不用急着看懂）
# ============================================================================
def T_origin(xyz, rpy):
    """把 URDF 的 xyz + rpy 变成一个 4x4 矩阵。"""
    roll, pitch, yaw = rpy
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)

    R = np.array([
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp,     cp * sr,                cp * cr],
    ])
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = xyz
    return T


def T_axis(axis, angle):
    """绕 axis 这个轴转 angle 弧度，变成 4x4 矩阵。"""
    x, y, z = axis
    c, s = math.cos(angle), math.sin(angle)
    C = 1.0 - c

    R = np.array([
        [x * x * C + c,     x * y * C - z * s, x * z * C + y * s],
        [y * x * C + z * s, y * y * C + c,     y * z * C - x * s],
        [z * x * C - y * s, z * y * C + x * s, z * z * C + c],
    ])
    T = np.eye(4)
    T[:3, :3] = R
    return T


# ============================================================================
# 3. 正运动学：把整条链乘起来  ← 【这一段要你自己写】
#
#    每个关节做两步：
#      第一步：先移动到"装在哪"        T = T @ T_origin(xyz, rpy)
#      第二步：再绕自己的轴转 q[i]      T = T @ T_axis(axis, q[i])
#    固定关节（axis 是 None）没有第二步。
# ============================================================================
def fk(q):
    T = np.eye(4)      # 从 base_link 出发
    i = 0              # 第几个关节

    for name, xyz, rpy, axis in CHAIN:

        # TODO 1：乘上"这个关节装在哪"
        # 提示：T = T @ T_origin(...)
        pass

        if axis is not None:
            # TODO 2：乘上"绕轴转了多少"
            # 提示：T = T @ T_axis(...)，角度用 q[i]
            pass

            # TODO 3：这个关节用完了，计数器加一
            # 提示：i = i + 1
            pass

    return T


# ============================================================================
# 4. 主程序
# ============================================================================
T = fk(Q)

if np.allclose(T, np.eye(4)):
    print("T 还是单位矩阵 —— 说明 3 处 TODO 还没补。")
    print("补完再跑一次。")
    raise SystemExit(0)

position = T[:3, 3]
reference = np.array([0.126085, -0.0036621, 0.585321])
print("我算的 tool_tcp =", np.round(position, 4))
print("TF 里的值       =", np.round(reference, 4))
print("误差 (mm)       =", round(float(np.linalg.norm(position - reference)) * 1000, 4))
