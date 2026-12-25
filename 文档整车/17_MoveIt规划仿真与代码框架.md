# 第17课：自己配置MoveIt，用C++规划并在RViz执行

第16课完成了模型结构、TF和腕部位姿的读取。这一课把“给一组角度就直接发送”升级为
“给目标 → MoveIt生成路径和时间 → 假控制器执行 → RViz显示”。

本课第一步使用关节目标，先验证规划和执行框架。它还不是“识别物体后自动抓取”。
KDL逆解配置会准备好，但本课的关节目标规划不需要调用逆解。后续再用空间目标替换关节目标。

本课所有ROS源码都由你按文档写入小车。我没有修改小车文件，也没有安装软件或发运动命令。
初稿只做静态核对。2026-10-25后续验证更新：用户输出确认工作空间编译通过，
修复MoveIt及geometric_shapes版本后，SSH只读检查确认当前服务器已加载OMPL和假控制器，
日志出现`MoveGroup context initialization complete`，且`/plan_kinematic_path`、`/compute_ik`、
`/get_planning_scene`、`/query_planner_interface`服务已注册。客户端规划及假执行仍待实测。

## 1. 现在到哪一步了

| 部分 | 已有证据支持的进度 | 还要做什么 |
|---|---|---|
| 雷达与底盘 | 已读取雷达、里程计、TF，已保存地图 | 导航到站与抓取流程的联动 |
| 机械臂底层 | 已写串口、单舵机、整臂报文和姿态转换，夹爪实测动作 | 模型角度与真实关节映射的完整核对 |
| 动作流程 | 已运行固定姿态的流程程序 | 用规划轨迹替换人为填写的姿态 |
| 运动学 | 已查看URDF和腕部TF | 正确的工具坐标、空间目标逆解 |
| 本课 | 开始MoveIt关节轨迹规划与假执行 | 后续接入真实轨迹执行接口 |
| D415视觉 | 相机固定在车上这一结构已明确 | 图像、深度、外参、物体定位与抓取点 |

“程序运行过”与“已完成真实物体抓取”是不同的完成标准。目前还没有证据说明后者完成。

## 2. 先把代码框架想清楚

| 设计问题 | 本课答案 | 因此写什么 |
|---|---|---|
| 想完成什么 | 规划到五个机械臂关节的目标角度 | 一次规划客户端 |
| 输入在哪里 | YAML里的五个弧度值 | 参数读取函数 |
| 谁做算法 | move_group调用OMPL | 配置规划服务器 |
| 输出是什么 | 包含关节位置和时间的轨迹 | MoveGroupInterface::Plan |
| 谁执行 | MoveIt假控制器 | fake controller配置 |
| 哪些状态要保存 | 客户端、目标表、是否执行 | 类的成员变量 |
| 什么时候运行 | 用户启动客户端时运行一次 | main调用run |
| 出错怎么办 | 缺参数、没状态、越界、规划失败分别报错 | 分层检查 |

节点间的实际关系：

```text
我们的C++客户端
  → 发送规划请求给move_group
      → OMPL搜索路径
      → 时间参数化给路径点加时间、速度等信息
  ← 收到Plan对象
  → 可选：请求move_group执行这条Plan
      → 假控制器发布模拟关节状态
      → joint_state_publisher整理成/joint_states
      → robot_state_publisher发布TF
      → RViz显示模型
```

URDF、SRDF、YAML是配置，不是另外三个需要你编写回调的节点。
`MoveGroupInterface`是客户端类；`move_group`是另一个进程中的服务器。调用客户端成员函数，
不等于在自己的进程里运行了整个规划器。

服务器和客户端分开启动：服务器持续运行，客户端完成一次请求后退出。这样反复规划时，
不用每次重开RViz，也不会因为一次性程序退出而关闭整个演示。

## 3. 原厂文件为什么不能直接照搬

此前成功连接旧地址时，已读取到：

```text
/home/firefly/moveit_ws/src/icsrobot_moveit_config
```

当时已有MoveIt核心、C++接口、KDL；缺少OMPL规划插件、MoveIt RViz插件、TRAC-IK。
这分别对应先前日志里的插件找不到错误。`rockchip`图形警告是另一层问题。

原厂配置还有两点需要调整：

1. `line_arm`到`seventh_1_1`，把一个手指也包含在机械臂运动链里。
2. URDF速度为0，旧joint_limits配置也没有给出可用的速度、加速度限制。

因此本课在自己的`book_arm_viewer`包中配置MoveIt，复用现成URDF和原厂SRDF的碰撞排除表。
原厂文件保留。规划组改为`base_link → sixth`，只包含五个机械臂运动关节。

注意：`sixth`是腕部坐标系，还不是夹爪中心TCP。实物是五个机械臂关节加一个夹爪通道；
URDF画了两个手指关节，不表示实物有两个独立夹爪舵机。

## 4. 准备环境和软件包

下文命令均在小车上执行，提示符应类似`firefly@firefly`。
先停止第16课模型查看launch及旧MoveIt演示，避免两个程序同时发布模型关节状态。

加载环境：

```bash
source /opt/ros/noetic/setup.bash
source /home/firefly/car_ros_book/arm_view_ws/devel/setup.bash
rospack find book_arm_viewer
rospack find icsrobot_description
```

预期分别位于：

```text
/home/firefly/car_ros_book/arm_view_ws/src/book_arm_viewer
/home/firefly/car_ros_book/arm_view_ws/src/icsrobot_description
```

本课不用source原厂`moveit_ws`。如果上面的包指向其他工作空间，在本终端限定搜索路径后再检查：

```bash
export ROS_PACKAGE_PATH=/home/firefly/car_ros_book/arm_view_ws/src:/opt/ros/noetic/share
rospack profile
rospack find book_arm_viewer
rospack find icsrobot_description
```

检查依赖：

```bash
rospack find moveit_ros_planning_interface
rospack find moveit_planners_ompl
rospack find moveit_ros_visualization
rospack find moveit_fake_controller_manager
rospack find moveit_kinematics
```

缺少时安装本课所需包：

```bash
sudo apt update
sudo apt install ros-noetic-moveit-ros-planning-interface \
  ros-noetic-moveit-planners-ompl \
  ros-noetic-moveit-ros-visualization \
  ros-noetic-moveit-fake-controller-manager \
  ros-noetic-moveit-kinematics \
  ros-noetic-joint-state-publisher
```

然后重新source上述两个setup。安装如果报依赖冲突或下载失败，先处理安装错误，
不要跳到编译步骤；C++代码无法弥补缺失的动态插件。

### 如果`apt update`出现密钥或`clash-verge`错误

你当前小车的输出已经出现了这两类问题，按下面顺序处理。先更新ROS仓库密钥：

```bash
wget -qO- https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
  | sudo apt-key add -
```

ROS密钥导入返回`OK`后，不用重复导入；仍需通过`apt update`确认仓库签名验证成功。
先前给出的RealSense `public.key`地址未成功取得有效密钥，不再使用这条命令。
当前课程只安装MoveIt，可以先暂停RealSense软件源，不卸载已安装的D415驱动。
你已查到源位于`/etc/apt/sources.list`第52行，先备份：

```bash
sudo cp -n /etc/apt/sources.list /etc/apt/sources.list.before_lesson17
sudo nano +52 /etc/apt/sources.list
```

将对应行改成下面这样，其余行保留：

```text
# deb https://librealsense.intel.com/Debian/apt-repo focal main
```

`Ctrl+O`、回车保存，`Ctrl+X`退出，再执行`sudo apt update`。
视觉课程需要更新驱动时，再核实RealSense官方密钥和源配置后恢复此行。

如果仍显示：

```text
clash-verge : 依赖 libayatana-appindicator3-1
clash-verge : 依赖 libwebkit2gtk-4.1-0
```

ROS和机械臂程序不依赖Clash；你可以卸载小车上的这个包。若小车正依赖它代理上网，
卸载后这条代理连接会停止。当前Focal源未能满足该包依赖，不必为它混入其他Ubuntu发行版的源。
按包名移除，不清除用户配置、不自动清理其他依赖：

```bash
sudo dpkg --remove clash-verge
sudo apt --fix-broken install
sudo apt check
```

`dpkg --remove`如果报错，先处理该错误，不要加`--force`。`apt --fix-broken install`
不要加`-y`，先阅读拟执行动作；若涉及删除ROS包或桌面环境，先保留输出，暂停后续安装。
这里不需要执行`autoremove`或整机`apt upgrade`。

修复后再次安装本课缺少的三个包即可；已安装的两个接口包不必重复安装：

```bash
sudo apt install ros-noetic-moveit-planners-ompl \
  ros-noetic-moveit-ros-visualization \
  ros-noetic-moveit-fake-controller-manager
```

安装完重新加载环境并验证：

```bash
source /opt/ros/noetic/setup.bash
rospack profile
rospack find moveit_planners_ompl
rospack find moveit_ros_visualization
rospack find moveit_fake_controller_manager
```

三个命令都应输出`/opt/ros/noetic/share/...`路径，才继续本课的SRDF和C++步骤。

本课不加载旧RViz工具面板，不需要`rviz_visual_tools`；也不需要安装TRAC-IK。

准备目录、备份现有构建文件：

```bash
cd /home/firefly/car_ros_book/arm_view_ws/src/book_arm_viewer
mkdir -p config launch rviz src
cp -n CMakeLists.txt CMakeLists.txt.before_lesson17
cp -n package.xml package.xml.before_lesson17
```

下面每次`nano 文件名`都在这个包目录执行。保存是`Ctrl+O`、回车；退出是`Ctrl+X`。
复制代码时只复制代码框内的正文，不复制开头或结尾的三个反引号。

## 5. 配置规划组：复制并调整SRDF

URDF描述“零件怎样连接”；SRDF描述“哪些关节一起规划、哪些姿态有名字、哪些碰撞对被排除”。

先复制原厂SRDF到自己的包：

```bash
cp -n /home/firefly/moveit_ws/src/icsrobot_moveit_config/config/icsrobot_description.srdf \
  config/book_arm.srdf
nano config/book_arm.srdf
```

保留文件顶部`<robot name="icsrobot_description">`和下面所有`disable_collisions`行。
把原来的两个`group`、全部`group_state`和原来的`end_effector`段删除，换成以下内容，
放在第一个`disable_collisions`之前：

```xml
  <group name="line_arm">
    <chain base_link="base_link" tip_link="sixth" />
  </group>

  <group name="line_hand">
    <joint name="joint_sixth_seventh_1_1" />
    <joint name="joint_sixth_seventh_2_1" />
  </group>

  <group_state name="home" group="line_arm">
    <joint name="joint_base_second" value="0" />
    <joint name="joint_second_third" value="0" />
    <joint name="joint_third_fourth" value="0" />
    <joint name="joint_fourth_fifth" value="0" />
    <joint name="joint_fifth_sixth" value="0" />
  </group_state>

  <end_effector name="book_hand" parent_link="sixth"
                group="line_hand" parent_group="line_arm" />
```

整个文件最后仍须保留`</robot>`。不要把上面的片段单独作为整个SRDF保存，否则会丢掉碰撞表。
原厂旧姿态包含手指，现在规划组已改变，所以本课先删除旧姿态，只保留五轴home。

`line_hand`只是正确划分模型中的手指，本课不对这个组发规划或执行请求，
也尚未建立两根手指与一个真实夹爪通道的联动关系。

碰撞排除表沿用原厂基线，不表示已经核验了所有姿态。后续加入桌面和物体时要检查碰撞模型；
出现碰撞错误时不要把所有链接之间的碰撞检测都关掉。

## 6. 把MoveIt参数集中写入一个YAML

```bash
nano config/book_moveit.yaml
```

完整内容：

```yaml
robot_description_kinematics:
  line_arm:
    kinematics_solver: kdl_kinematics_plugin/KDLKinematicsPlugin
    kinematics_solver_search_resolution: 0.005
    kinematics_solver_timeout: 0.1
    position_only_ik: true

robot_description_planning:
  joint_limits:
    joint_base_second:
      has_velocity_limits: true
      max_velocity: 0.6
      has_acceleration_limits: true
      max_acceleration: 1.0
    joint_second_third:
      has_velocity_limits: true
      max_velocity: 0.6
      has_acceleration_limits: true
      max_acceleration: 1.0
    joint_third_fourth:
      has_velocity_limits: true
      max_velocity: 0.6
      has_acceleration_limits: true
      max_acceleration: 1.0
    joint_fourth_fifth:
      has_velocity_limits: true
      max_velocity: 0.6
      has_acceleration_limits: true
      max_acceleration: 1.0
    joint_fifth_sixth:
      has_velocity_limits: true
      max_velocity: 0.6
      has_acceleration_limits: true
      max_acceleration: 1.0

move_group:
  default_planning_pipeline: ompl
  planning_pipelines:
    ompl:
      planning_plugin: ompl_interface/OMPLPlanner
      request_adapters: >-
        default_planner_request_adapters/AddTimeParameterization
        default_planner_request_adapters/FixWorkspaceBounds
        default_planner_request_adapters/FixStartStateBounds
        default_planner_request_adapters/FixStartStateCollision
        default_planner_request_adapters/FixStartStatePathConstraints
      start_state_max_bounds_error: 0.1
      planner_configs:
        RRTConnect:
          type: geometric::RRTConnect
          range: 0.0
      line_arm:
        planner_configs: [RRTConnect]
        projection_evaluator: joints(joint_base_second,joint_second_third)
        longest_valid_segment_fraction: 0.005

  allow_trajectory_execution: true
  moveit_manage_controllers: true
  moveit_controller_manager: moveit_fake_controller_manager/MoveItFakeControllerManager
  controller_list:
    - name: fake_line_arm_controller
      type: interpolate
      default: true
      joints:
        - joint_base_second
        - joint_second_third
        - joint_third_fourth
        - joint_fourth_fifth
        - joint_fifth_sixth
  initial:
    - group: line_arm
      pose: home
  trajectory_execution:
    allowed_execution_duration_scaling: 1.2
    allowed_goal_duration_margin: 0.5
    allowed_start_tolerance: 0.01
  planning_scene_monitor:
    publish_planning_scene: true
    publish_geometry_updates: true
    publish_state_updates: true
    publish_transforms_updates: true
```

这三个顶层键分别负责：

- `robot_description_kinematics`：如何求逆解。五轴不能任意满足完整六维位姿，先准备位置逆解配置。
- `robot_description_planning`：MoveIt使用的五个关节运动限值，覆盖旧URDF里不可用的0速度。
- `move_group`：服务器用哪个规划器、哪个执行器、是否发布场景等。

0.6的单位为rad/s，1.0为rad/s²，是本课假执行的配置值，不是测得的舵机性能参数。
手指不参与本课规划，因此没有给手指生成轨迹；后续做夹爪规划时再补对应限值。
本课不接旧Kinect话题，也不加载D415点云参数。

`planning_pipelines`下面是`ompl`参数字典，不能写成`[ompl]`列表。
这一命名空间结构已对照MoveIt 1.1.13的加载代码核对。

## 7. 写持续运行的MoveIt服务器启动文件

```bash
nano launch/book_moveit_fake.launch
```

完整内容：

```xml
<launch>
  <param name="use_sim_time" value="false" />
  <param name="robot_description"
         textfile="$(find icsrobot_description)/urdf/icsrobot_description.urdf" />
  <param name="robot_description_semantic"
         textfile="$(find book_arm_viewer)/config/book_arm.srdf" />
  <rosparam command="load" file="$(find book_arm_viewer)/config/book_moveit.yaml" />

  <node pkg="joint_state_publisher" type="joint_state_publisher"
        name="joint_state_publisher" output="screen">
    <param name="rate" value="30" />
    <rosparam param="source_list">[/move_group/fake_controller_joint_states]</rosparam>
    <rosparam param="zeros">
      joint_sixth_seventh_1_1: -0.0954
      joint_sixth_seventh_2_1: 0.0
    </rosparam>
  </node>

  <node pkg="robot_state_publisher" type="robot_state_publisher"
        name="robot_state_publisher" output="screen" />

  <node pkg="moveit_ros_move_group" type="move_group"
        name="move_group" output="screen" required="true" />
</launch>
```

这个文件只启动服务器和模型状态发布链，不启动旧`arm_command_node`，也不加载旧相机参数。
假控制器提供机械臂状态；`joint_state_publisher`补齐轮子、相机支架等其他模型关节状态。

`use_sim_time=false`表示使用系统时间：本课没有Gazebo，不应等待不存在的`/clock`。
`move_group`是持续运行的必要服务器，所以它退出时关闭该服务器launch是合理的。
后面的“一次性客户端”不加`required=true`。

## 8. 写客户端的目标参数

```bash
nano config/moveit_joint_target.yaml
```

完整内容：

```yaml
execute: false
target:
  joint_base_second: 0.0
  joint_second_third: 0.1745
  joint_third_fourth: 0.0
  joint_fourth_fifth: 0.0
  joint_fifth_sixth: 0.0
```

目标是肩关节约10°，其他机械臂关节为0。这里都是模型弧度，不是舵机位置值1500。
本课不绕过模型映射直接把这些数写到串口。

`execute=false`表示只请求规划。先把服务器、规划、显示验证好，再开启假执行。

## 9. 写C++客户端

```bash
nano src/moveit_joint_plan_demo.cpp
```

完整内容：

```cpp
#include <array>
#include <cmath>
#include <exception>
#include <map>
#include <memory>
#include <string>

#include <ros/ros.h>
#include <tf2_ros/buffer.h>
#include <moveit/move_group_interface/move_group_interface.h>
#include <moveit_msgs/MoveItErrorCodes.h>
#include <trajectory_msgs/JointTrajectory.h>

class MoveItJointPlanDemo
{
public:
  MoveItJointPlanDemo()
    : private_nh_("~"),
      move_group_("line_arm", std::shared_ptr<tf2_ros::Buffer>(),
                  ros::WallDuration(20.0)),
      execute_(false)
  {
    private_nh_.param<bool>("execute", execute_, false);
  }

  bool run()
  {
    if (!loadTarget()) {
      return false;
    }

    move_group_.startStateMonitor(5.0);//用：让 `move_group_` 持续订阅 `/joint_states`，同步机械臂当前关节状态
    moveit::core::RobotStatePtr state = move_group_.getCurrentState(5.0);
    if (!state) {
      ROS_ERROR("No current state. Check /joint_states and the ROS master.");
      return false;
    }
    if (!state->satisfiesBounds()) {
      ROS_ERROR("Current model state is outside joint bounds.");
      return false;
    }

    ROS_INFO("Planning frame: %s", move_group_.getPlanningFrame().c_str());
    ROS_INFO("Arm group: line_arm; wrist link: sixth");
    move_group_.setStartState(*state);
    move_group_.setPlannerId("RRTConnect");
    move_group_.setPlanningTime(5.0);
    move_group_.setNumPlanningAttempts(3);//最多规划3次
    move_group_.setGoalJointTolerance(0.005);//弧度关节容差
    move_group_.setMaxVelocityScalingFactor(0.5);//速度加速度最大占比
    move_group_.setMaxAccelerationScalingFactor(0.5);

    if (!move_group_.setJointValueTarget(target_)) {//指定目标弧度值合法
      ROS_ERROR("Target rejected. Check joint names and radian limits.");
      return false;
    }

    moveit::planning_interface::MoveGroupInterface::Plan plan;//定义一个`plan`对象，专门用来存放**规划出来的整条轨迹
    const moveit::core::MoveItErrorCode result = move_group_.plan(plan);
    if (result.val != moveit_msgs::MoveItErrorCodes::SUCCESS) {//判断结果是否成功
      ROS_ERROR("Planning failed: code=%d", result.val);
      return false;
    }
//**做一层安全校验：防止拿到空轨迹**
    const trajectory_msgs::JointTrajectory &trajectory =
      plan.trajectory_.joint_trajectory;
    if (trajectory.points.empty()) {
      ROS_ERROR("Planning returned an empty trajectory.");
      return false;
    }
    ROS_INFO("Planning succeeded: %zu points, duration %.3f s",
             trajectory.points.size(),
             trajectory.points.back().time_from_start.toSec());
//开关，到底跑不跑
    if (!execute_) {
      ROS_INFO("Plan only. Fake state has not been moved by this client.");
      return true;
    }
//判断是不是假控制器，不是或者没读到退出
    std::string manager;
    if (!private_nh_.getParam("/move_group/moveit_controller_manager", manager) ||
        manager != "moveit_fake_controller_manager/MoveItFakeControllerManager") {
      ROS_ERROR("This lesson executes only with the configured fake manager.");
      return false;
    }

    const moveit::core::MoveItErrorCode executed = move_group_.execute(plan);
    if (executed.val != moveit_msgs::MoveItErrorCodes::SUCCESS) {
      ROS_ERROR("Fake execution failed: code=%d", executed.val);
      return false;
    }
    ROS_INFO("Fake execution succeeded.");
    return true;
  }

private:
  bool loadTarget()
  {
    const std::array<std::string, 5> names = {{
      "joint_base_second",
      "joint_second_third",
      "joint_third_fourth",
      "joint_fourth_fifth",
      "joint_fifth_sixth"
    }};

    for (const std::string &name : names) {
      double value = 0.0;
      if (!private_nh_.getParam("target/" + name, value) ||
          !std::isfinite(value)) {
        ROS_ERROR("Missing or invalid target: %s", name.c_str());
        return false;
      }
      target_[name] = value;
    }
    return true;
  }

  ros::NodeHandle private_nh_;
  moveit::planning_interface::MoveGroupInterface move_group_;
  std::map<std::string, double> target_;
  bool execute_;
};

int main(int argc, char **argv)
{
  ros::init(argc, argv, "moveit_joint_plan_demo");
  ros::AsyncSpinner spinner(1);
  spinner.start();

  try {
    MoveItJointPlanDemo node;
    return node.run() ? 0 : 1;
  } catch (const std::exception &error) {
    ROS_FATAL("MoveIt client error: %s", error.what());
    return 1;
  }
}
```

### 先看运行顺序，不要从头文件开始背

```text
main
  → ros::init：加入ROS
  → spinner.start：后台处理状态和动作结果的回调
  → 创建node
      → 初始化private_nh_、move_group_、execute_
      → move_group_连接服务器，最多等待20秒
      → 构造函数体读取execute参数
  → node.run()
      → loadTarget读五个目标
      → 等待当前关节状态
      → 设置起点、规划器、限值比例
      → 设置目标
      → plan请求服务器并取回轨迹
      → execute为true时才请求假执行
  → 返回成功/失败
  → 局部对象析构，退出进程
```

类里函数写在前面、`main`写在后面，不代表从第一个成员函数开始运行。
这个程序是“一次请求”，所以没有持续等待用户消息的`ros::spin()`。
它仍需要处理MoveIt内部的状态、动作结果回调，因此先启动`AsyncSpinner`后台线程。
主线程等规划结果时，后台线程仍可收消息；并不是我们在后台手写了另一个规划器。

### 类、对象、指针在这里各是什么

- `MoveItJointPlanDemo`是类型；`node`是这个类型的一个对象。
- `move_group_`是对象成员，直接存放客户端对象，用`.`调用成员函数。
- 构造函数冒号后是成员初始化列表，先完成成员构造，再进入花括号里的函数体。
- `RobotStatePtr state`是库定义的共享指针，指向一次取得的模型状态；先判断有效，再用`->`访问。
- `setStartState(*state)`中的`*`是解引用，把它指向的状态对象传给函数。
- `std::shared_ptr<tf2_ros::Buffer>()`构造一个空共享指针，告诉客户端让库内部创建TF缓存。
  这不是让你手动申请或释放内存；本例不需要写`new`、`delete`。
- `std::map<std::string,double>`是一张“关节名字→弧度”的表。它比依靠数组下标猜关节顺序更清晰。

这份程序没有显式的订阅回调，是因为通信细节封装在MoveGroupInterface中。
它仍然通过ROS通信，不能把它理解成一个完全离线的普通数学类。

### 三个容易混淆的函数

```cpp
move_group_.setJointValueTarget(target_); // 设置目标，还没规划
move_group_.plan(plan);                  // 得到轨迹，还没执行
move_group_.execute(plan);               // 把刚才那条轨迹交给执行器
```

本例不用`move()`，因为它会把规划和执行合在一起，初学时不利于观察两个阶段。
`Plan`保存的是多个带时间的关节点，不只是最后一组角度。后续真实执行不能只取最后一个点。

## 10. 修改构建配置

打开：

```bash
nano package.xml
```

在`</package>`之前加入下面尚未存在的项；已有项不要重复：

```xml
<depend>moveit_ros_planning_interface</depend>
<depend>moveit_msgs</depend>
<depend>trajectory_msgs</depend>
<exec_depend>moveit_ros_move_group</exec_depend>
<exec_depend>moveit_planners_ompl</exec_depend>
<exec_depend>moveit_fake_controller_manager</exec_depend>
<exec_depend>moveit_kinematics</exec_depend>
<exec_depend>moveit_ros_visualization</exec_depend>
<exec_depend>joint_state_publisher</exec_depend>
```

前面几课已有`roscpp`、`tf2_ros`、`robot_state_publisher`等依赖，保留。
若某包原来已分别写了`build_depend`与`exec_depend`，不要再重复加同包的`depend`。

然后打开：

```bash
nano CMakeLists.txt
```

在现有`find_package(catkin REQUIRED COMPONENTS ...)`中追加：

```cmake
moveit_ros_planning_interface
moveit_msgs
trajectory_msgs
```

保留原有message_generation、roscpp、serial、tf2_ros等全部组件。
现有`catkin_package(CATKIN_DEPENDS ...)`也追加这三个包，不要新写第二个`catkin_package()`。

在已有可执行目标后增加：

```cmake
add_executable(moveit_joint_plan_demo src/moveit_joint_plan_demo.cpp)
target_compile_features(moveit_joint_plan_demo PRIVATE cxx_std_14)
target_link_libraries(moveit_joint_plan_demo ${catkin_LIBRARIES})
add_dependencies(moveit_joint_plan_demo ${catkin_EXPORTED_TARGETS})
```

本课使用C++14，兼容小车Noetic的MoveIt头文件。它不会把整包其他程序强制改成C++14。
`target_link_libraries`负责链接客户端所用的库，`add_executable`负责告诉编译器要生成哪个程序。

把`moveit_joint_plan_demo`追加到现有`install(TARGETS ...)`列表。
如果现有安装目录列表只包含launch和rviz，把config也补进去，例如：

```cmake
install(DIRECTORY launch rviz config
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
```

这是安装时复制配置目录；`catkin_make`后的devel运行主要仍从源码目录查找它们。

## 11. 写只启动客户端的launch

```bash
nano launch/moveit_joint_plan_demo.launch
```

完整内容：

```xml
<launch>
  <arg name="execute" default="false" />
  <node pkg="book_arm_viewer" type="moveit_joint_plan_demo"
        name="book_moveit_joint_plan" output="screen">
    <rosparam command="load"
              file="$(find book_arm_viewer)/config/moveit_joint_target.yaml" />
    <param name="execute" value="$(arg execute)" />
  </node>
</launch>
```

YAML加载在节点私有命名空间下，所以代码用`NodeHandle("~")`读取。
launch后写入的`execute`参数覆盖YAML里的同名值，方便命令行切换。

这个launch不再包含服务器launch，也不把客户端标成required。
客户端退出是一次请求结束，不是整个服务器会话结束。

## 12. 编译

```bash
source /opt/ros/noetic/setup.bash
cd /home/firefly/car_ros_book/arm_view_ws
catkin_make -j2
```

成功时应看到`Built target moveit_joint_plan_demo`。然后：

```bash
source /home/firefly/car_ros_book/arm_view_ws/devel/setup.bash
```

如果编译失败，先修复首个编译错误，不要用旧可执行文件继续验证新代码。

## 13. 终端A：启动服务器并检查状态

打开一个小车SSH终端，执行：

```bash
source /opt/ros/noetic/setup.bash
source /home/firefly/car_ros_book/arm_view_ws/devel/setup.bash
unset ROS_HOSTNAME
export ROS_IP=127.0.0.1
export ROS_MASTER_URI=http://127.0.0.1:11331
roslaunch book_arm_viewer book_moveit_fake.launch
```

这个终端保持运行。等待日志出现`You can start planning now`一类就绪提示。
本课没有修改串口层，也不会启动真实机械臂的初始化流程。

这里`127.0.0.1`指小车自己，11331是独立ROS Master端口。
只要客户端和RViz都在小车上运行，即使你通过SSH/VNC操作，也可以这样配置。
如果把程序直接运行在你的22.04电脑上，回环地址就指电脑自己，不能照搬这一设置。

终端B也SSH进入小车，执行相同环境配置，然后检查：

```bash
source /opt/ros/noetic/setup.bash
source /home/firefly/car_ros_book/arm_view_ws/devel/setup.bash
unset ROS_HOSTNAME
export ROS_IP=127.0.0.1
export ROS_MASTER_URI=http://127.0.0.1:11331
rosnode list
timeout 5s rostopic echo -n 1 /joint_states
rosparam get /move_group/planning_pipelines/ompl/planning_plugin
rosparam get /robot_description_planning/joint_limits/joint_second_third
```

应看到`/move_group`、关节状态、`ompl_interface/OMPLPlanner`和正数速度/加速度配置。
`timeout`到时返回124本身不代表节点崩溃；关键是等待期间有没有收到数据。

## 14. 在小车VNC桌面打开RViz，从空白界面配置

先连接小车VNC。在VNC里的小车桌面新开终端，而不是在你电脑本机启动ROS2 RViz。
这样图形窗口会出现在小车远程桌面，软件版本也是Noetic的RViz。

在该终端执行：

```bash
source /opt/ros/noetic/setup.bash
source /home/firefly/car_ros_book/arm_view_ws/devel/setup.bash
unset ROS_HOSTNAME
export ROS_IP=127.0.0.1
export ROS_MASTER_URI=http://127.0.0.1:11331
LIBGL_ALWAYS_SOFTWARE=1 rosrun rviz rviz
```

接下来点这些位置：

1. 左侧`Displays → Global Options`展开，在`Fixed Frame`右侧值栏输入`base_link`并回车。
   `Global Status: Ok`是状态，不是把Fixed Frame改成了“OK”；看Fixed Frame这一行的右侧值。
2. 左下`Add`，选择`RobotModel`，确认。`Robot Description`保持`robot_description`。
   如果原来已经有RobotModel，不要重复添加。
3. 再点`Add → TF`，确认。先不需要显示所有坐标系名字。
4. 再点`Add`，选择`By display type`，展开`moveit_rviz_plugin`，选`MotionPlanning`。
   若列表没有它，先确认MoveIt RViz插件已安装，并关闭重开RViz。
5. 展开左侧`MotionPlanning`，将`Planning Scene Topic`设为`/move_group/monitored_planning_scene`，
   `Robot Description`保持`robot_description`。在其`Planning Request`下将`Planning Group`选为`line_arm`。
   对应选项在不同RViz版本里也可能出现在下方MotionPlanning面板的`Planning`页。
6. 检查`Planned Path → Trajectory Topic`为`/move_group/display_planned_path`。
   需要预览循环时把`Planned Path → Loop Animation`打开。
7. 若下方没有规划控制面板，在菜单`Panels`里勾选`MotionPlanning`。

此时看到整车模型是正常的：URDF描述整车，MoveIt只对`line_arm`组规划。
RViz中的网格并不会自动成为MoveIt里的桌面碰撞物体。

先保存界面：菜单`File → Save Config As`，保存到：

```text
/home/firefly/car_ros_book/arm_view_ws/src/book_arm_viewer/rviz/moveit17.rviz
```

本课不加载旧配置，因此不会再要求旧的RvizVisualToolsGui面板。
以后服务器启动后，可以在同样环境的VNC终端恢复界面：

```bash
LIBGL_ALWAYS_SOFTWARE=1 rosrun rviz rviz \
  -d /home/firefly/car_ros_book/arm_view_ws/src/book_arm_viewer/rviz/moveit17.rviz
```

## 15. 终端B：第一次只规划

终端A和RViz保持运行。在已设置好本课环境的终端B执行：

```bash
roslaunch book_arm_viewer moveit_joint_plan_demo.launch execute:=false
```

成功日志类似：

```text
Planning frame: base_link
Arm group: line_arm; wrist link: sixth
Planning succeeded: ... points, duration ... s
Plan only. Fake state has not been moved by this client.
```

客户端随后正常退出；服务器和RViz应继续运行。
RViz里Planned Path可预览轨迹，但模拟的“当前状态”尚未因这次规划而改变。
如果看见预览模型在动，不代表已经调用执行。

如果终端报告成功而看不到预览，检查MotionPlanning的`Planned Path`是否启用、
轨迹话题是否正确，并在RViz已打开的情况下重新运行这个客户端。不要重开第二个服务器。

## 16. 请求假控制器执行刚规划的轨迹

仍在终端B执行：

```bash
roslaunch book_arm_viewer moveit_joint_plan_demo.launch execute:=true
```

程序会先重新规划，再执行这次得到的Plan。成功时日志有：

```text
Fake execution succeeded.
```

RViz里的当前机械臂状态应移动到目标。夹爪保持本课初始值，因为它不属于五轴机械臂规划组。
真实舵机不动是本课预期：假控制器只生成模型关节状态，没有打开`/dev/learm`。

如需看返回运动，编辑`config/moveit_joint_target.yaml`，把肩关节目标改成`0.0`，
再运行上述客户端。修改YAML后不用重新编译。

## 17. 排错先找是哪一层

### 添加MotionPlanning后RViz卡住或退出

2026-10-25只读检查确认：MoveIt显示插件已升级到1.1.16，但RViz仍是1.14.20，
interactive_markers仍是1.12.0。对MotionPlanning动态库执行`ldd -r`，发现多个
rviz::Property及BoolProperty、FloatProperty等接口出现undefined symbol。
这说明新插件与旧RViz之间存在二进制接口不兼容，是已确认需要修复的加载故障。
未取得退出堆栈，不能据此断言具体退出信号或排除其他问题。

当时小车可用内存约12GB，MoveGroup正常运行，RViz日志已使用llvmpipe软件渲染。
本次无需先改URDF、C++或图形参数。升级模拟只更新以下2个包，无新增和删除：

```bash
sudo apt-get --only-upgrade install ros-noetic-rviz ros-noetic-interactive-markers
```

关闭旧RViz，升级后先验证：

```bash
source /opt/ros/noetic/setup.bash
ldd -r /opt/ros/noetic/lib/libmoveit_motion_planning_rviz_plugin.so 2>&1 \
  | grep -E 'not found|undefined symbol'
```

无输出表示本次检查没有发现缺库或未解析接口。MoveIt服务器保持运行，
在VNC桌面的终端重新设置本课ROS环境，启动RViz再添加MotionPlanning：

```bash
source /opt/ros/noetic/setup.bash
source /home/firefly/car_ros_book/arm_view_ws/devel/setup.bash
unset ROS_HOSTNAME
export ROS_IP=127.0.0.1
export ROS_MASTER_URI=http://127.0.0.1:11331
LIBGL_ALWAYS_SOFTWARE=1 rosrun rviz rviz
```

这是已安装软件包更新，不需要为此重新编写本课程序；实际界面恢复仍需用户验证。
如果仍退出，保留启动它的终端输出以判断下一层原因，不仅看窗口消失这一现象。

### OMPL已安装，但报缺少libmoveit_planning_interface.so.1.1.16

2026-10-25通过SSH核对发现：旧镜像中的MoveIt核心、运动学和规划接口等为1.1.13，
后安装的OMPL、假控制器及RViz插件为1.1.16。新插件请求1.1.16版共享库，而系统只有
1.1.13版核心库，因此插件虽然能被发现，却不能被动态加载。这是安装版本问题，不是规划参数问题。

此前只补缺失插件的安装步骤没有覆盖这类旧镜像的版本一致性检查，本节补充处理。
当时已模拟以下升级命令：仅9个已安装MoveIt包升级，0个新增、0个删除。
本次检查未实际执行升级；命令由你在小车上运行，软件源状态变化可能导致结果变化。

停止本课MoveIt和RViz会话后，执行：

```bash
sudo apt-get --only-upgrade install \
  ros-noetic-moveit-core \
  ros-noetic-moveit-kinematics \
  ros-noetic-moveit-ros-manipulation \
  ros-noetic-moveit-ros-move-group \
  ros-noetic-moveit-ros-occupancy-map-monitor \
  ros-noetic-moveit-ros-perception \
  ros-noetic-moveit-ros-planning \
  ros-noetic-moveit-ros-planning-interface \
  ros-noetic-moveit-ros-warehouse \
  ros-noetic-moveit-fake-controller-manager \
  ros-noetic-moveit-planners-ompl \
  ros-noetic-moveit-ros-robot-interaction \
  ros-noetic-moveit-ros-visualization
```

检查升级摘要应与上述范围一致后确认。不要执行整机upgrade或autoremove；
模拟输出提到可自动清理ros-noetic-librealsense2，不是本课要做的操作。
不要用软链接把1.1.13库冒充1.1.16，版本名称改动不能修复二进制接口不匹配。
moveit_msgs有自己的版本序列，不要求它变成1.1.16。

#### 升级后仍缺libgeometric_shapes.so.0.7.7

后续实机输出确认9个MoveIt包升级已完成，但几何库仍是0.7.5，新MoveIt需要0.7.7。
通过SSH检查全部`/opt/ros/noetic/lib/libmoveit*.so`直接及传递依赖，当前找到的缺失项
只有`libgeometric_shapes.so.0.7.7`。软件源有对应新版；模拟仅升级一个包，无新增或删除。
执行：

```bash
sudo apt-get --only-upgrade install ros-noetic-geometric-shapes
```

这是碰撞几何处理所需的库，与下面使用的OMPL规划器是不同组件。
它有独立版本号，不要求与MoveIt的1.1.16相同。升级后继续下面的动态库检查和重新编译。

安装成功后，在小车终端验证动态库（必须先source ROS环境）：

```bash
source /opt/ros/noetic/setup.bash
ldd /opt/ros/noetic/lib/libmoveit_ompl_planner_plugin.so | grep 'not found'
```

无输出表示该检查没有发现缺失依赖；grep此时退出码1是“没有匹配”，不是安装失败。
如果仍有not found，先处理缺失库，不继续启动。

重新配置并编译你的工作空间，使客户端链接到更新后的库：

```bash
cd /home/firefly/car_ros_book/arm_view_ws
catkin_make --force-cmake -j2
source devel/setup.bash
unset ROS_HOSTNAME
export ROS_IP=127.0.0.1
export ROS_MASTER_URI=http://127.0.0.1:11331
roslaunch book_arm_viewer book_moveit_fake.launch
```

等待服务器就绪后，再按本课终端B步骤请求execute:=false规划。
实机这次启动在Octomap提示之后仍进行了约20秒初始化；该提示不代表进程卡死。
后续已确认规划服务注册，不应因这一行提示立即重启服务器。
`No 3D sensor plugin(s) defined`与未指定Octomap分辨率在本课没有接入深度点云时不构成本次失败原因。
KDL根链接惯量警告也不是这次插件无法加载的原因。

### 2026-10-25实机文件检查：本次编译错误

已通过SSH读取你的小车源码。本次没有修改小车源文件；将以下修正后的内容通过标准输入
交给小车C++编译器做`-fsyntax-only`检查，返回0，未生成或运行机械臂程序。
这证明修正后的源码通过语法和头文件类型检查，不等于完整链接、规划及执行已经验证。

`src/moveit_joint_plan_demo.cpp`中需要修正：

| 当时行号 | 当前内容/问题 | 正确写法 |
|---|---|---|
| 19 | move_gravate_nh_ | move_group_ |
| 23 | paam<bool> | param<bool> |
| 32 | startStartMonitor | startStateMonitor |
| 33之前 | 缺少state声明与赋值 | 补getCurrentState这一行，见下文 |
| 140 | 多出三个Markdown反引号 | 删除这一整行 |

获取状态这一段应为：

```cpp
move_group_.startStateMonitor(5.0);
moveit::core::RobotStatePtr state = move_group_.getCurrentState(5.0);
if (!state) {
  ROS_ERROR("No current state. Check /joint_states and the ROS master.");
  return false;
}
```

构造列表写错成员名后，真正的move_group_没得到构造参数，因此还会连带报告
MoveGroupInterface没有无参数构造函数；修复move_group_名称即可，不必自己补默认构造函数。
缺少state声明也会在后面多次报错，补一处声明即可处理这些连带错误。

另外发现`config/book_arm.srdf`第1行是三个反引号紧接XML声明。删除行首的三个反引号，
让第1行直接以`<?xml version="1.0" ?>`开始。去掉后已能通过XML解析检查。
SRDF不参与C++编译，所以这个问题可能要等服务器启动时才暴露。

CMakeLists.txt的find_package已加入MoveIt相关三项，但catkin_package的CATKIN_DEPENDS遗漏了它们。
在现有CATKIN_DEPENDS末尾追加`moveit_ros_planning_interface moveit_msgs trajectory_msgs`。
当前链接已能从find_package取到库，这处遗漏不是本次语法错误的直接原因，但应补齐导出的依赖声明。

文件里的部分注释已显示为问号，不影响C++编译；这些注释原本的中文内容无法从问号恢复，
后续可按本课解释重新用UTF-8编辑器录入。

| 现象 | 先检查 |
|---|---|
| OMPLPlanner不存在 | OMPL包是否安装；不是改客户端函数名 |
| 出现TRAC-IK错误 | 是否仍在启动原厂launch；本课配置用KDL |
| MotionPlanning插件不存在 | RViz插件安装和重新启动 |
| 客户端等待服务器后超时 | 终端A是否启动成功；两个终端的ROS_MASTER_URI是否一致 |
| 没有当前状态 | /joint_states发布者、joint_state_publisher、use_sim_time |
| Group line_arm不存在 | book_arm.srdf是否正确加载，有没有运行旧服务器 |
| 目标被拒绝 | 拼写是否准确、单位是否弧度、是否越过±1.57 |
| 轨迹无有效时间、速度限制为0 | book_moveit.yaml是否加载到正确的robot_description_planning路径 |
| 起点或目标碰撞 | 看move_group中具体碰撞链接；检查模型、姿态及原厂排除表，不要全部关闭碰撞检测 |
| 模型跳动或执行后立即回原位 | 是否同时运行旧arm_command_node或其他/joint_states发布器 |
| 客户端退出 | 本课一次请求完成后正常退出；看日志和退出码，不要求常驻 |
| RViz不显示窗口 | 应从VNC桌面终端启动；纯SSH终端通常没有图形会话环境 |

查看关节状态发布者可用：

```bash
rostopic info /joint_states
```

本课应由`/joint_state_publisher`统一发布；不要让第16课的假状态程序同时参与。

## 18. 这节课结束时，你应能解释什么

1. 为什么需要SRDF：指定规划组，URDF本身不替你决定规划哪几个关节。
2. 为什么需要服务器：客户端只表达目标，OMPL和执行器由move_group组织调用。
3. 为什么先等状态：规划需要起点，launch标签的先后不保证节点已经就绪。
4. 为什么分plan和execute：先拿到轨迹，再决定是否交给执行器。
5. 为什么类中保存客户端：同一次任务中的状态查询、规划、执行都使用这个连接对象。
6. 为什么目前没有真实抓取：还缺空间目标、夹爪TCP、实物映射和真实轨迹执行等环节。

下一阶段先把关节目标换成腕部空间位置目标，验证逆解与模型坐标，再定义夹爪工具坐标。
通过后才接真实轨迹执行：按照`joint_names`和`time_from_start`逐段处理，复用既有串口层，
不能只发送规划终点，也不能把发出的命令伪装成测得的真实关节反馈。
随后接D415坐标转换、目标识别、抓取点，最后由导航到站触发抓取。

本课整理时，新地址10.240.132.125未完成SSH握手，旧地址也已无法连接。
我这边可访问电脑的无线地址仍是192.168.31.48/24，发往新地址的路由走Meta虚拟网卡；
因此不能把你已打开的SSH会话当成我这里已成功连接的证据。我没有改网络或关闭你的会话。
上述原厂文件结论来自此前成功的只读检查；当前环境变化、安装结果和实际规划仍需按文档验证。
