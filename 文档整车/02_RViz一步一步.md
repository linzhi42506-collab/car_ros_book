# 第一课：自己配置机械臂模型查看器

本课只看模型。工程中没有串口节点、MoveIt 或真实关节命令。
URDF 和 meshes 从现有小车复制，保持原始内容。两个 package.xml、CMakeLists.txt、
view.launch 和 model.rviz 为本次新建。

## 0. 先分清在哪个终端操作

- 电脑终端：通常显示 `robo@rob`。本机文件在 `/home/robo/car_ros_book`。
- SSH 终端：显示 `firefly@firefly`，命令在小车执行，但图形窗口不一定能显示。
- 本课需要图形窗口，以下启动命令请在 **VNC 小车桌面里新开的终端** 执行，
  通常显示 `firefly@firefly`。不要加 sudo，不要在电脑 ROS2 终端直接运行 ROS1 命令。
- 停止以前模型查看器时，在它原来的启动终端按 Ctrl+C。不要停止你需要保留的其他任务。

小车端已经准备同一份纯模型工程：`/home/firefly/car_ros_book/arm_view_ws`。
不会更改原来的 fyrobot_ws 或 fyrobot_moveit_ws。

## 1. 认识目录

VNC 小车终端：

```bash
cd /home/firefly/car_ros_book/arm_view_ws
ls src
```

应看到 `icsrobot_description`、`book_arm_viewer` 两个目录。

```text
src/
├── icsrobot_description/       现有 URDF、STL，保留原包名以解析 package:// 路径
│   ├── package.xml
│   ├── CMakeLists.txt
│   ├── urdf/icsrobot_description.urdf
│   └── meshes/
└── book_arm_viewer/            我们自己的查看器
    ├── package.xml
    ├── CMakeLists.txt
    ├── launch/view.launch
    └── rviz/model.rviz         已提供的参考配置；你再保存自己的 saved.rviz
```

## 2. 配置本终端的 ROS1 环境

VNC 小车终端，把整段粘贴进去：

```bash
source /opt/ros/noetic/setup.bash
export ROS_PACKAGE_PATH=/home/firefly/car_ros_book/arm_view_ws/src:/opt/ros/noetic/share
unset ROS_HOSTNAME
export ROS_IP=127.0.0.1
export ROS_MASTER_URI=http://127.0.0.1:11331
```

这是独立的模型实验，使用 11331 端口。机器人网络 IP 换了也不影响 VNC 内本地查看。
这里的 127.0.0.1 只适用于小车本地查看，电脑上的独立 RViz 不能用它连接小车。

本课包中没有需要编译的 C++，直接让 ROS 搜索 src 下的两个包即可，暂时不用 catkin_make。
这些 export 只影响当前终端；每新开一个实验终端，都重新执行这一段。

检查包路径：

```bash
rospack find book_arm_viewer
rospack find icsrobot_description
```

两条输出都应以 `/home/firefly/car_ros_book/arm_view_ws/src/` 开头。

## 3. 看看启动文件怎么写

```bash
sed -n '1,200p' src/book_arm_viewer/launch/view.launch
```

重点看三处：

```xml
<param name="robot_description"
       textfile="$(find icsrobot_description)/urdf/icsrobot_description.urdf" />
```

将模型加载到 robot_description 参数。`$(find 包名)` 会被换成包所在目录。

```xml
<node pkg="joint_state_publisher_gui" type="joint_state_publisher_gui"
      name="book_joint_sliders" output="screen" />
```

启动滑块，发布模型用的 /joint_states。

```xml
<node pkg="robot_state_publisher" type="robot_state_publisher"
      name="book_robot_state_publisher" output="screen" />
```

根据模型与关节状态计算各连杆的 TF。

完整文件已写好，无需重新输入。想练习编辑时可执行下面命令，打开后按 Ctrl+X 退出；
先不要修改关节几何或编号。

```bash
nano src/book_arm_viewer/launch/view.launch
```

## 4. 从空白 RViz 开始

```bash
roslaunch book_arm_viewer view.launch load_config:=false
```

此终端会持续输出日志，这是正常的，不要关闭它。应出现 RViz 和滑块窗口。
这条命令没有加载提供的 model.rviz，我们要亲手配置。

## 5. 设置固定坐标系

RViz 左侧 Displays → 展开 Global Options → 点击 Fixed Frame 右边的值。
填写 `base_link`，回车。这里是模型的车身根坐标系，不填写 map。

## 6. 添加整车和机械臂模型

1. 点左下角 Add。
2. 在 By display type 中选择 rviz → RobotModel，点 OK。
3. 展开左侧新出现的 RobotModel。
4. 将 Robot Description 设为 `robot_description`。
5. 确认 Visual Enabled 勾选、Alpha 为 1。

应看到整车和机械臂。若太小，把鼠标移到模型区域，用滚轮缩放；左键拖动旋转视角。
若模型没有出现，先展开 RobotModel → Status 阅读错误，而不是继续拖滑块。

## 7. 添加坐标轴显示

1. 左下角 Add → rviz → TF → OK。
2. 展开 TF，将 Marker Scale 改为 `0.15`。
3. 可以取消 Show Names，避免文字遮住小机械臂。
4. 看完坐标轴后可取消 TF 左边的勾，保留 RobotModel 显示。

可选：Add → Grid；Cell Size 设 `0.1`，每格代表 10 cm。

## 8. 一次拖一个关节

切到 Joint State Publisher 滑块窗口。先点一次 Center，仅复位仿真模型。
依次小幅拖动：

```text
joint_base_second          底座
joint_second_third         肩
joint_third_fourth         肘
joint_fourth_fifth         腕部俯仰
joint_fifth_sixth          腕部旋转
joint_sixth_seventh_1_1    一个夹指的模型关节
```

观察哪个连杆在动。数值单位为弧度，约 0.1745 rad = 10 度。
这是模型实验，不是在核对实物零位。URDF 中另一夹指独立建模，没有 mimic 联动，
所以暂时只动一侧夹指是现有模型的表现，后续再整理夹爪模型。

## 9. 保存你自己的 RViz 配置

在 RViz 菜单 File → Save Config As（通常也可 Ctrl+Shift+S）。
输入完整文件名：

```text
/home/firefly/car_ros_book/arm_view_ws/src/book_arm_viewer/rviz/saved.rviz
```

点击保存。这个文件记录显示项、固定坐标系、相机视角和窗口布局，
不保存地图、不保存实物关节位置，也不保存滑块当前姿态。

## 10. 关闭并验证恢复

回到启动 roslaunch 的终端，按 Ctrl+C，等待相关窗口关闭。
仍在同一个终端，执行：

```bash
roslaunch book_arm_viewer view.launch rviz_config:=/home/firefly/car_ros_book/arm_view_ws/src/book_arm_viewer/rviz/saved.rviz
```

验证 RobotModel、base_link 和视角都恢复，拖滑块仍能动。
如果只是想先看已经准备好的参考配置，可执行：

```bash
roslaunch book_arm_viewer view.launch
```

## 11. 看一眼 ROS 通信，理解为什么模型会动

保持查看器运行，在 VNC 新开第二个终端，重复第 2 步的环境配置，再运行：

```bash
rosnode list
rostopic echo -n 1 /joint_states
```

模型查看器的应用节点只有 book_joint_sliders、book_robot_state_publisher、book_rviz，
此外还有 ROS 自带的 rosout。/joint_states 的 name 是关节名，position 是对应的弧度值。

## 暂时不要做的操作

不要启动 learm.launch、demo_real.launch 或 listen_arm_move_node 来“试试”。
本课的目标只是完成自己能理解、能保存和重新打开的模型查看器。
真实控制将在关节编号、实际位置、限位和停止方式核对后单独实现。
