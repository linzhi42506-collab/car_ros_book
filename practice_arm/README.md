# 五轴机械臂笛卡尔下降规划器

输入 `base_link` 坐标系下的工具中心点（TCP）目标，输出接近点及逐步下降的关节角序列。C++17 和 Eigen 3 即可运行，无需 ROS、串口或相机。

## 求解过程

1. [运动学模型](include/arm_model.hpp)按关节顺序累乘连杆变换。默认工具偏移为 115 mm。
2. [位置逆解](include/kinematics.hpp)用中心差分计算 3 × 5 雅可比矩阵，以阻尼最小二乘更新关节角。只约束位置，姿态自由。求解器限制每步关节增量，并将各轴限制在 ±89° 内。
3. [路径规划](include/planner.hpp)先求解上方点并检查目标点，再沿 Z 轴逐点续解。下降段不随机重启，防止切换到远离上一姿态的解。若关节变化超过阈值或逆解未收敛，返回失败原因。

## 复现与诊断

在本目录运行 `make check` 验证正解残差、逆解失败报告和关节跳变检查。自定义轨迹可使用下列命令。

```bash
make
./arm_plan --target 0.40 0.00 0.05 --approach 0.06 --step 0.003
python3 tools/view.py out/trajectory.csv --static
```

绘图需要 NumPy 和 Matplotlib。CSV 中 `x,y,z` 是期望位置，`q0…q4` 是关节角（rad），`p5x,p5y,p5z` 是由关节角回算的 TCP 位置（m）。时间列按 20 ms 的回放间隔生成。

| 参数 | 含义 |
| --- | --- |
| `--target X Y Z` | 目标点，单位 m |
| `--approach H --step S` | 上方点高度差、下降步长，单位 m，均取正值 |
| `--start q1 q2 q3 q4 q5` | 逆解初始关节角，单位 rad |
| `--tcp Z` | 末端工具沿局部 Z 轴的偏移，单位 m |
| `--csv PATH` | 轨迹输出文件，默认 `out/trajectory.csv` |

例如 `./arm_plan --target 0.46 0.00 0.058` 会返回退出码 2，报告逆解搜索遇到的最小残差。有限次迭代失败无法证明该点在几何上不可达。失败时不会更新 CSV，请先检查退出码。

离线求解只生成从上方点开始的下降段。车端的接近路径、碰撞检查和轨迹定时由 [MoveIt 集成节点](../arm_view_ws/src/book_arm_viewer/src/visual_pick_node.cpp)处理。
