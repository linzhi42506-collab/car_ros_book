# 第07篇：从写死动作改成 ROS 命令驱动

本课开始真正进入 ROS1 小车开发主线。仍然只控制 RViz 模型，未连接真实机械臂。
目标是让节点启动后等待命令；以后视觉抓取节点就可以用同一种方式发送目标。

## 1. 本课完成后的结构

```text
rostopic pub /book_arm/target
        ↓ ArmTarget 消息
arm_command_node 的 targetCallback()
        ↓ 保存起点、目标和时间
update_timer_ 每 0.05 秒调用 updateCallback()
        ↓ 插值
/joint_states
        ↓
robot_state_publisher → TF → RViz
```

这次有两个回调：

- `targetCallback()`：收到目标时执行一次，检查参数并开始一段运动，然后立刻返回。
- `updateCallback()`：由 ROS 定时器周期调用，计算中间位置并发布状态。

不能在消息回调里直接调用会阻塞数秒的 movej；否则节点不能及时处理其它消息。

## 2. 新增和修改了哪些文件

在 `arm_view_ws/src/book_arm_viewer/` 下：

| 文件 | 用途 |
|---|---|
| `msg/ArmTarget.msg` | 定义五个关节角度和运动时间 |
| `src/arm_command_node.cpp` | 订阅目标、定时插值、发布关节状态 |
| `CMakeLists.txt` | 生成消息、编译新 C++ 节点、链接 ROS 库 |
| `package.xml` | 声明消息生成和运行依赖 |
| `launch/view.launch` | 程序模式默认启动 `arm_command_node` |

旧的 `src/sim_movej.cpp` 保留，可以通过 `program_node:=sim_movej` 继续运行自动演示。

## 3. 在小车上编译

在 VNC 小车桌面终端执行；先停止上一版 RViz：

```bash
source /opt/ros/noetic/setup.bash
cd /home/firefly/car_ros_book/arm_view_ws
catkin_make -j2
source devel/setup.bash
```

`add_message_files()` 会根据 `ArmTarget.msg` 生成 C++ 头文件，
`add_executable()` 会把 `arm_command_node.cpp` 编译成节点。

看到以下两类结果才算成功：

```text
Built target arm_command_node
Generating ... ArmTarget.h
```

如果只改了 `.cpp`，也必须重新执行 `catkin_make`；如果改了 `.msg`，更必须重新生成消息。

## 4. 启动命令模式

在同一终端设置本课独立 ROS Master：

```bash
unset ROS_HOSTNAME
export ROS_IP=127.0.0.1
export ROS_MASTER_URI=http://127.0.0.1:11311

roslaunch book_arm_viewer view.launch \
  use_gui:=false \
  rviz_config:=/home/firefly/car_ros_book/arm_view_ws/src/book_arm_viewer/rviz/saved.rviz
```

这次启动后模型不会自动转动。日志应出现：

```text
命令模式已启动，等待 /book_arm/target
```

启动终端保持打开；再开一个 VNC 终端发送目标。

## 5. 查看消息定义

新终端重新设置 ROS 环境后执行：

```bash
source /opt/ros/noetic/setup.bash
source /home/firefly/car_ros_book/arm_view_ws/devel/setup.bash
export ROS_MASTER_URI=http://127.0.0.1:11311
export ROS_IP=127.0.0.1

rosmsg show book_arm_viewer/ArmTarget
rostopic info /book_arm/target
```

`rosmsg show` 应显示六个字段：五个角度和 `duration`。
`rostopic info` 在还没有发布者时也可以显示话题类型；节点是订阅者。

## 6. 发送第一次目标

把下面整条命令粘贴为一行：

```bash
rostopic pub --once /book_arm/target book_arm_viewer/ArmTarget "{base_deg: 10.0, shoulder_deg: 0.0, elbow_deg: 0.0, wrist_pitch_deg: 0.0, wrist_roll_deg: 0.0, duration: 5.0}"
```

预期：底座从零位用约 5 秒转到 10°，其它四个手臂关节不动。
终端启动日志应出现“收到目标”和随后“模型已到达目标”。

## 7. 发送第二次目标

目标消息是一次运动命令，不是持续控制流。再次发送：

```bash
rostopic pub --once /book_arm/target book_arm_viewer/ArmTarget "{base_deg: 0.0, shoulder_deg: 10.0, elbow_deg: 0.0, wrist_pitch_deg: 0.0, wrist_roll_deg: 0.0, duration: 4.0}"
```

节点从当前姿态开始，所以底座会回零，肩关节转到 10°。

可以一次改变多个关节：

```bash
rostopic pub --once /book_arm/target book_arm_viewer/ArmTarget "{base_deg: -10.0, shoulder_deg: 10.0, elbow_deg: -10.0, wrist_pitch_deg: 0.0, wrist_roll_deg: 0.0, duration: 6.0}"
```

## 8. 读 C++ 关键位置

### 构造函数里建立接口

```cpp
state_publisher_ = nh_.advertise<sensor_msgs::JointState>("/joint_states", 1);
target_subscriber_ = nh_.subscribe(
  "/book_arm/target", 10, &ArmCommandNode::targetCallback, this);
update_timer_ = nh_.createTimer(
  ros::Duration(0.05), &ArmCommandNode::updateCallback, this);
```

- `advertise`：声明发布状态。
- `subscribe`：声明订阅目标。
- `&ArmCommandNode::targetCallback`：取成员函数地址。
- `this`：告诉 ROS 回调要在哪个对象上执行；它指向当前 `ArmCommandNode` 对象。
- `createTimer`：每 0.05 秒调用一次成员回调，即每秒约 20 次。

`this` 是理解 ROS C++ 类节点的关键：ROS 保存回调入口，事件发生时再对当前对象调用它。

### 消息回调的指针

```cpp
void targetCallback(const book_arm_viewer::ArmTargetConstPtr &msg)
```

`msg` 是 ROS 管理的只读共享指针。访问字段用 `msg->base_deg`，不是 `msg.base_deg`。
回调只负责接收和检查，不直接长期占用执行线程。

### 定时器回调

```cpp
void updateCallback(const ros::TimerEvent &)
```

定时器会传入事件信息，本课不需要它，所以参数没有名字。函数读取类成员：
`moving_`、`start_positions_`、`target_positions_` 和 `motion_start_`。
每次只更新一小段，再发布 `/joint_states`。

## 9. 观察通信链

保持两个终端运行：启动节点的终端和发送命令的终端。另开第三个终端：

```bash
source /opt/ros/noetic/setup.bash
source /home/firefly/car_ros_book/arm_view_ws/devel/setup.bash
export ROS_MASTER_URI=http://127.0.0.1:11311
export ROS_IP=127.0.0.1

rosnode info /book_arm_program
rostopic info /book_arm/target
rostopic hz /joint_states
```

你应看到：节点订阅 `/book_arm/target`，发布 `/joint_states`；频率约 20 Hz。
这里完全没有 `/learm/ctr`，因此不会给真实舵机发命令。

## 10. 本课完成标准

- 能说出启动节点、目标消息、目标回调、定时器回调和 `/joint_states` 的关系。
- 能用 `rostopic pub --once` 让模型运动。
- 能解释 `msg->field`、成员回调地址和 `this` 的作用。
- 能看出消息命令和状态话题不是同一个接口。

完成后，下一步才进入串口协议的“离线生成和打印”：先验证字节，不打开 `/dev/learm`，
再做真实机械臂单关节动作。

## 11. 补充：发了一个角度之后，究竟发生了什么

假设模型底座当前 0 度，你发布 base_deg=10、其它关节为0、duration=5。

1. `rostopic pub` 临时成为一个 ROS 发布节点，把一条 ArmTarget 消息发到
   `/book_arm/target`。话题是消息通道，不是函数或真实设备。
2. 我们的 `book_arm_program` 节点已经订阅这个话题；`ros::spin()` 处理消息到达事件，
   调用 `targetCallback()`。
3. 回调将 10 度转换为约 0.1745 弧度，检查模型限位，记录起点0、终点0.1745、
   时间5秒，把 moving_ 设为true，然后返回。它不会在这里等待5秒。
4. 定时器约每0.05秒调用 `updateCallback()`，计算该时刻的模型关节值。
   1秒时约2度，2.5秒时约5度，5秒时约10度。实际更新时间受系统调度影响。
5. `publishState()` 将各关节的名字和当前计算值发布到 `/joint_states`，位置单位为弧度。
6. `robot_state_publisher` 结合 URDF 的关节轴、连杆尺寸，计算各连杆的 TF。
7. RViz 根据 TF 摆放各连杆网格，你就看到机械臂模型运动。
8. 到达目标后 moving_ 变为false，节点持续发布最后姿态，等待新命令；没有自动回零。

每条消息的五个角度都是完整的绝对目标。某关节填0表示让它去模型零位，不是保持不动，
也不是在原有角度上增加0。运动中收到新的合法命令，本示例会用最近一次更新的位置作为
新起点，替换原目标；没有排队执行多段轨迹的功能。

这一课实际上是在学习“命令接口 + 状态更新 + 可视化”，不是物理仿真。
没有模拟负载、重力或碰撞，也没有从真实舵机读取位置。

main() 很短，是因为对象创建时注册了订阅器和定时器，后续工作由 spin 触发回调。
不同节点通常是不同进程，不是一个进程中直接跨对象调用函数。ROS Master 帮助节点发现
通信端点，通常不会代替节点转发每条话题消息。

## 12. 下一步接近实物：先做协议层

新增一个普通 C++ 报文生成函数，输入舵机编号、控制板位置数值、运动时间，输出字节数组。
先打印十六进制，与旧驱动和控制板资料核对。目标是理解：

```text
关节目标 -> 编号/方向/零位换算 -> 串口报文 -> 控制板 -> 舵机
```

下一课不打开串口、不发送实物动作。关节的正反方向、实际限位、控制板协议和停止方式
核对后，再单独测试真实机械臂。模型插值和控制板自身的运动时间如何配合也要明确，
不能机械地把每条 /joint_states 都送到串口。

后面 D415 给出物体位置，还需外参变换、夹爪抓取姿态和逆运动学才能生成这些关节目标。
激光雷达用于导航到附近，停车后再进行局部视觉抓取。

## 13. 为什么同一个 CPP 里既订阅又发布

ROS1 和 ROS2 都允许一个节点拥有多个发布器、订阅器、服务和定时器。
入门教程通常拆成 talker.cpp 和 listener.cpp，是为了分别演示发送和接收，
并不是规定节点必须二选一。一个节点的角色取决于它相对于哪个话题。

本课实际有两段话题通信：

```text
rostopic pub 临时节点 -- /book_arm/target --> book_arm_program
book_arm_program -- /joint_states --> robot_state_publisher
robot_state_publisher -- /tf、/tf_static --> RViz
```

上面应逐段理解：book_arm_program 在 /book_arm/target 上是订阅者，
在 /joint_states 上是发布者；robot_state_publisher 也同时订阅关节状态和发布 TF。
书写时所有箭头连在一起，是多个进程通信，不是在一个 CPP 中依次调用其他程序函数。

CPP 是源文件，不等于运行中的节点。编译目标生成可执行程序，运行程序才创建节点。
同一可执行程序也可以用不同节点名启动多个实例；一个可执行程序还可以由多个 CPP
共同编译。不能简单按 CPP 文件数量判断节点数量。

当前节点的两个角色由下面两句建立：

```cpp
state_publisher_ = nh_.advertise<sensor_msgs::JointState>("/joint_states", 1);
target_subscriber_ = nh_.subscribe(
  "/book_arm/target", 10, &ArmCommandNode::targetCallback, this);
```

它没有把收到的目标原样转发，而是校验并保存目标，由定时器生成连续状态。
目标消息角度用度，发布状态角度用弧度，消息类型也不同。
以后视觉或任务节点代替 rostopic pub 发命令；硬件驱动则负责通信和状态反馈。
