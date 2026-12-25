# 移动机器人自主导航与视觉抓取

麦克纳姆轮底盘搭载五轴机械臂，导航至指定工位后，用 RealSense D415 定位目标，再规划接近、下降、夹取和抬升动作。车端运行 ROS 1 Noetic，C++ 离线规划器和 ROS 2 Humble 模型用于复现运动学问题。

![由项目 URDF 和离线规划结果生成的机器人模型与五轴机械臂下降轨迹](docs/mobile-manipulator.png)

[任务状态机](arm_view_ws/src/book_arm_viewer/src/task_coordinator23.cpp) · [视觉定位](arm_view_ws/src/book_arm_viewer/src/color_target_node.cpp) · [MoveIt 抓取](arm_view_ws/src/book_arm_viewer/src/visual_pick_node.cpp) · [离线逆解](practice_arm/include/kinematics.hpp) · [光学动捕评测](nav_trajectory/README.md) · [底盘驱动与固件](base_link_diagnostics/README.md)

## 从导航到抓取

### 到站确认与底盘停稳

[导航节点](arm_view_ws/src/book_arm_viewer/launch/book_navigation.launch)使用 AMCL 定位、move_base 下发速度，局部规划支持 TEB 和 DWA。导航返回成功后，[任务协调器](arm_view_ws/src/book_arm_viewer/src/task_coordinator23.cpp)先要求[速度门控节点](arm_view_ws/src/book_arm_viewer/src/base_velocity_gate23.cpp)持续输出零速，再检查里程计。按[当前配置](arm_view_ws/src/book_arm_viewer/config/task23.yaml)，线速度不超过 0.02 m/s、角速度不超过 0.04 rad/s，且反馈连续满足条件 1 秒，机械臂才转入观察姿态。

### 视觉目标筛选与转向搜索

[目标检测](arm_view_ws/src/book_arm_viewer/src/color_target_detection.hpp)用 HSV 分割红色区域，检查局部深度覆盖率及内点比例。视觉节点将目标转换到 `base_link`，在至少 8 帧、跨度至少 0.4 秒的窗口内，要求每个坐标轴上的变化范围不超过 8 mm。任务协调器只接收进入观察阶段后采集的新目标。超时后，底盘可按相对到站朝向的 ±15°、±30° 依次转向搜索。

### 抓取规划与执行前复核

MoveIt 规划接近段。下降段以上一个关节解为初值，逐点检查关节限位、场景碰撞和相邻关节变化，再将下降路径反向用于抬升。执行前再次检查目标位置、起始关节角和计划有效期。若条件已变，节点拒绝执行。任务状态 `DONE_COMMANDS` 表示指令序列结束，物体是否已夹持仍需单独确认。

## 用光学动捕重建实车轨迹

为了独立核对车端里程计和定位结果，[动捕模块](nav_trajectory/README.md)从 XINGYING 的标记点观测逐帧估计车体位姿。一次约 90 Hz 的实车采集中，12,207 帧里有 4,787 帧缺少部分标记点。按编号匹配仍可见的点后，全部帧均能完成刚体拟合。

![实车动捕轨迹、平面速度、可见标记点数量和逐帧拟合残差](docs/mocap-trajectory.png)

在 7,420 个完整帧上模拟相同的四点遮挡，六点与十点拟合结果的平面位置差 P95 为 **1.10 mm**，航向差 P95 为 **0.218°**。这项实验量化了标记点缺失对位姿估计的影响。TEB 与 DWA 的性能对比还需要同步录制的 ROS 数据和同条件重复实验。

## 离线验证抓取规划

在 Ubuntu 22.04 安装 `g++`、`make` 和 `libeigen3-dev` 后，从仓库根目录执行以下命令。

```bash
make -C practice_arm check
make -C practice_arm run
```

[回归测试](practice_arm/tests/check_planner.cpp)直接将每个关节解代回正运动学模型，再与期望直线比较。以下结果来自 GCC 11.4 下的离线计算，仅反映模型内的数值误差。实车定位精度还受标定、传动间隙和深度噪声影响。

| 测试输入 | 观测结果 |
| --- | --- |
| 目标 (0.40, 0, 0.05) m，从上方 60 mm 开始，每步 3 mm | 生成 21 个点，最大位置残差约 0.035 mm，相邻点最大单关节变化 0.0212 rad |
| 目标 (0.46, 0, 0.058) m | 抓取点逆解未收敛，返回搜索中的最小残差约 24.65 mm |
| 将相邻关节变化上限收紧到 0.001 rad | 拒绝该段轨迹，避免继续下发不连续的关节指令 |

[离线规划器](practice_arm/README.md)会输出可视化所需的 CSV。另可用 [STM32 主机测试](base_link_diagnostics/ps2_hold_20261221/check_firmware.py)模拟串口断流、控制任务停滞及手柄输入异常。

## ROS 2 轨迹回放

在配有 ROS 2 Humble、colcon、Eigen 3、robot_state_publisher 和 RViz2 的电脑上，从仓库根目录运行。

```bash
source /opt/ros/humble/setup.bash
cd sim_ws
colcon build
source install/setup.bash
ros2 launch arm_planner plan_demo.launch.py
```

[规划节点](sim_ws/src/arm_planner/src/planner_node.cpp)订阅 `/target_point`，发布 `/joint_states` 和 `/target_marker`。可用 `direct_demo.launch.py` 对比关节空间插值与笛卡尔直线下降的差异。

## 车端集成

- [整车启动配置](arm_view_ws/src/book_arm_viewer/launch/bringup_all.launch)依赖 Noetic、MoveIt、OpenCV 4、RealSense 与厂商底盘及雷达驱动。车端 ARM64 在 `arm_view_ws` 内使用 catkin 构建，ROS 2 工作区单独构建。
- [环境模板](scripts/book_robot_env.bash.example)列出车端工作区依赖。按部署路径配置根目录的 `book_robot_env.bash`，另行准备地图，核对串口、站点和[手眼标定](arm_view_ws/src/book_arm_viewer/src/book_handeye_calibrator.cpp)参数。
- **实车启动脚本会初始化机械臂，自动定位节点也可能驱动底盘旋转。** 离线验证只需运行上述测试和回放命令。

机器人模型、厂商接口和 STM32 工程内的第三方库沿用各自的来源及许可声明。
