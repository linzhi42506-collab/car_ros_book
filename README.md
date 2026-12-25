# car_ros_book

麦克纳姆轮小车和五轴机械臂的学习项目。车端用 ROS 1 完成导航、相机定位和抓取，电脑端用 ROS 2 查看模型、验证轨迹。只想看逆运动学和下降路径时，可以直接运行 C++ 离线示例。

## 在电脑上试一次抓取规划

需要 Make、支持 C++17 的 g++ 和 Eigen 3（Ubuntu 软件包 `libeigen3-dev`）。从仓库根目录执行以下命令，全程无需 ROS 或硬件。

```bash
cd practice_arm
make
./arm_plan --target 0.40 0.00 0.05
```

目标点以米为单位，位于 `base_link` 坐标系。这个示例会打印 21 个轨迹点，将结果保存到 `out/trajectory.csv`。更多参数和轨迹可视化见 [离线规划器说明](practice_arm/README.md)。

## 在 ROS 2 Humble 中查看轨迹

需要 ROS 2 Humble、colcon、Eigen 3、RViz2 和 robot_state_publisher。在新终端中从仓库根目录执行以下命令，最后一步需要图形桌面。

```bash
source /opt/ros/humble/setup.bash
cd sim_ws
colcon build
source install/setup.bash
ros2 launch arm_planner plan_demo.launch.py
```

两个工作区各有一个 `icsrobot_description` 包，分别使用 catkin 和 ament。请在各自的工作区编译，避免从仓库根目录同时扫描两个版本。

## 从哪里读代码

| 关注点 | 入口 |
| --- | --- |
| 机械臂正逆解与下降路径 | [运动学](practice_arm/include/kinematics.hpp)、[规划器](practice_arm/include/planner.hpp) |
| ROS 2 模型和演示 | [模型包](sim_ws/src/icsrobot_description)、[规划节点](sim_ws/src/arm_planner/src/planner_node.cpp) |
| ROS 1 导航及到站抓取 | [整车启动文件](arm_view_ws/src/book_arm_viewer/launch/bringup_all.launch)、[任务协调节点](arm_view_ws/src/book_arm_viewer/src/task_coordinator23.cpp)、[任务参数](arm_view_ws/src/book_arm_viewer/config/task23.yaml) |
| D415 视觉与手眼标定 | [标定程序](arm_view_ws/src/book_arm_viewer/src/book_handeye_calibrator.cpp)、[可打印的 ArUco 标记](marker_print/aruco_id7_40mm_A4.pdf)、[视觉抓取](arm_view_ws/src/book_arm_viewer/src/visual_pick_node.cpp) |
| 底盘串口和停车逻辑 | [Ubuntu 驱动与测试](base_link_diagnostics/ubuntu_guard_20261220)、[STM32 工程与主机测试](base_link_diagnostics/ps2_hold_20261221) |
| 技术笔记与练习 | [整车课程](文档整车)、[C++ 练习](study/README.md)、[里程计数据练习](study/nav_lab/README.md) |

## ROS 1 车端环境

**实车脚本会调用机械臂初始化服务，可能引起运动。** 在电脑上验证算法请使用前两个示例。车端的 [start_task.sh](scripts/start_task.sh) 会调用 [start_all.sh](scripts/start_all.sh)，即使未自动开始任务，初始化仍会执行。

- 车端以 ROS 1 Noetic 和 ARM64 为目标。[构建配置](arm_view_ws/src/book_arm_viewer/CMakeLists.txt) 指向 ARM64 的 OpenCV 4 目录。依赖包括 MoveIt、串口库、导航栈、TEB、底盘与雷达驱动、RealSense 驱动。厂商工作区需单独准备。
- 脚本默认在 `/home/firefly/car_ros_book` 下运行。参考 [车端环境文件](navigation_reading/support/book_robot_env.bash) 核对工作区路径，在车端仓库根目录准备本机的 `book_robot_env.bash`。在已加载依赖的 Noetic 环境下进入 `arm_view_ws`，用 `catkin_make` 构建。
- 现场地图和照片保留在本机。部署时通过 `map_file` 指定地图 YAML 并检查配套图像路径。请针对对应设备核对串口、站点、机械臂关节和相机外参。部分诊断脚本引用原车的局域网地址和 SSH 密钥路径，仓库不包含私钥。
- 在电脑上运行 `python3 -B base_link_diagnostics/ps2_hold_20261221/check_firmware.py` 可进行固件主机模拟测试，需要 GCC。测试结果仅覆盖模拟输入。车端备份、旧版固件和台架原始日志保留在本机。

模型、固件库和示例代码保留各自的来源与许可声明。对外分享前请先核对第三方材料的使用范围，并检查设备配置和技术笔记中的本地信息。
