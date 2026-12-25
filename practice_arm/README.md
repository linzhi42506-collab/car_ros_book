# practice_arm —— 抓取规划练手工程

不依赖 ROS、不连接小车，纯算法 + 命令行 + 三维可视化。
车里那套（ROS1）和这台电脑上的仿真（ROS2 Humble）以后都只需要写一个"执行层适配器"。

## 快速开始

```bash
cd ~/car_ros_book/practice_arm
make                                   # 编译
./arm_plan --target 0.40 0.00 0.05     # 规划到 (0.40, 0, 0.05)
python3 tools/view.py out/trajectory.csv --save out/traj.gif   # 播放
```

其它用法：

```bash
./arm_plan --target 0.46 0.00 0.058        # 复现"够不到"的情况
./arm_plan --target 0.40 0.00 0.05 --approach 0.08 --step 0.002
./arm_plan --target 0.40 0.00 0.05 --start 0 0.5 -0.5 -0.3 0
./arm_plan --demo 300                      # 随机 300 个目标，统计成功率
python3 tools/view.py out/trajectory.csv --static --az 55 --el 25
```

> 如果在无显示器的环境跑 `view.py`，加 `--static` 或 `--save`，否则需要图形界面。

## 目录

```text
practice_arm/
├── include/
│   ├── arm_model.hpp      正运动学：URDF 链 -> base_link 下的位姿
│   ├── kinematics.hpp     数值逆解：阻尼最小二乘 + 关节限位
│   ├── planner.hpp        规划：上方点 -> 直线下降 -> 关节连续性检查
│   └── robot_interface.hpp执行层接口（现在只有打印实现）
├── src/main.cpp           命令行入口
├── tools/view.py          自带投影的三维动画
├── out/                   轨迹 CSV、GIF
└── Makefile
```

## 三层结构

```text
       目标点 (base_link)            关节轨迹                    动作
视觉 ──────────────────> 规划器 ──────────────────> TrajectorySink ──────────> 真机/仿真
        PointStamped          std::vector<Waypoint>      （你要替换的地方）
```

- **规划器**：`planGrasp()`，输入目标点 + 起始关节角，输出带阶段标记的路径；
- **执行层**：`TrajectorySink` 抽象类。现在只有 `ConsoleSink`（打印）；
  以后接 ROS1/ROS2/仿真，各写一个子类，规划代码一行不用改。

## 和真机对得上吗？

对得上，两个数字可以对照：

| 检查项 | 本工程 | 真机 |
|---|---|---|
| 零点 `tool_tcp` | `0.126085 -0.003662 0.585321` | `0.126 -0.004 0.585` |
| 目标 `(0.46, 0, 0.058)` 的差距 | 最近可达点还差 **24.65 mm** | `reach` 报 **23 mm short** |

差 1.6 mm 是因为真机那边有碰撞场景和 MoveIt 的模型细节，属于正常范围。

## 按课练习（别只看，动手改）

### 第27课 正运动学
1. 把 `leArm5()` 里的 `tcp_z` 改成 0.10，重新编译，看零点 `tool_tcp` 的 z 变成多少，解释为什么差 0.015。
2. 在 `fkChain()` 里加一行打印每个连杆的位置，把第 1 关节设成 1.57，验证"第 1 关节只改方位角"。
3. 故意把 `originTransform()` 里的乘法顺序改成 `Rx*Ry*Rz`，看误差变成多少——体会 rpy 顺序的重要性。

### 第28课 逆解
1. 把 `numericalJacobian()` 换成解析雅可比（提示：`J_i = z_i × (p_tcp − p_i)`），对比迭代次数。
2. 把 `damping` 从 `2.5e-5` 调到 `1e-2`，观察收敛速度和成功率的变化。
3. 把 `attempts` 改成 1，只从当前状态解，看 `--demo 300` 的成功率掉到多少。

### 第29课 轨迹
1. 把 `step` 从 0.003 改成 0.02，看 `max_jump` 变大多少，什么时候触发"关节跳变过大"。
2. 让下降路径不垂直，改成从斜上方接近（把 `above` 加一个 x 偏移），观察解的变化。
3. 加一个"抬升"阶段：抓完从 target 再抬回 above，检查关节是否原路返回。

### 第30课 执行层
1. 写一个 `CsvSink`，把轨迹写成 ROS 风格的 `JointTrajectory` YAML。
2. 写一个 `Ros2Sink`（这台电脑有 Humble），把 `Waypoint` 填进
   `trajectory_msgs/msg/JointTrajectory` 并发布，先用 `ros2 topic echo` 验证格式。
3. 写一个 `Ros1Sink` 的骨架（不编译），对照车上的
   `/line_arm_controller/follow_joint_trajectory`。

### 第31课 接视觉
1. 写一个假的视觉源：从 CSV 读一串目标点，逐个调用 `planGrasp()`。
2. 加状态机：`WAIT_TARGET → PLAN → EXECUTE → DONE / FAILED`，每个状态打印一行。
3. 加失败处理：目标不可达时按 `shortfall_mm` 给出"靠近 X mm"的建议（`PlanResult` 里已经有这个数）。

## 接口约定

```cpp
struct Waypoint {
  std::vector<double> q;   // 5 个关节角（弧度），顺序 = model.jointNames()
  Eigen::Vector3d p;       // 该点对应的 TCP 位置
  std::string stage;       // "approach" / "descent"
};
```

关节顺序固定为：

```text
joint_base_second, joint_second_third, joint_third_fourth,
joint_fourth_fifth, joint_fifth_sixth
```

以后接任何执行器，只要按这个顺序填 `positions`，时间戳单调递增即可。

## 已知限制

- 只约束位置，不约束姿态（5 轴臂强行约束姿态会大量无解）；
- 没有碰撞检查——真机上必须先补，否则会撞桌面或自身；
- 数值雅可比比解析慢约 5 倍，练手够用，真机建议换解析；
- `--demo` 的采样框 `x∈[0.25,0.50], y∈±0.15, z∈[0,0.10]` 是按这台臂的经验范围写的。