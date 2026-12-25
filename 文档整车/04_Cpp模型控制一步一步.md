# 第三课：把 Python 模型控制换成 C++

本课已在电脑和小车的 car_ros_book 工程中实现。只控制 RViz 模型，没有串口代码。
Python 文件保留作学习对照；程序模式不再启动它。

## 修改哪些文件，为什么

以下路径相对于 `arm_view_ws/src/book_arm_viewer/`。

| 文件 | 改动 | 原因 |
|---|---|---|
| src/sim_movej.cpp | 新增 C++ 源码 | 以 C++ 实现模型关节状态发布和 movej |
| package.xml | 新增 roscpp、sensor_msgs 的编译依赖和 roscpp 运行依赖，去掉 rospy | C++ ROS 节点需要这些库 |
| CMakeLists.txt | 新增可执行程序、头文件路径和链接库 | CPP 不能像 Python 一样直接运行，要先编译 |
| launch/view.launch | type 从 sim_movej.py 改成 sim_movej | 告诉 roslaunch 启动编译结果 |

URDF、STL、RViz 配置没有更改。不是改文件后缀就能把 Python 变成 C++。
小车的三个旧配置已保留为同目录的 `.before_cpp` 文件。

## 1. 在哪里执行命令

在 VNC 小车桌面打开终端，提示符通常是 `firefly@firefly`。
电脑目录是 `/home/robo/car_ros_book`，小车目录是 `/home/firefly/car_ros_book`。
下面编译和运行都在小车。电脑是 Ubuntu22.04/ROS2，不能直接使用本课 Noetic 命令。

如果上一课查看器还在运行，到它的启动终端按 Ctrl+C，防止两个节点同时发布模型状态。

## 2. 打开源码

```bash
cd /home/firefly/car_ros_book/arm_view_ws
nano src/book_arm_viewer/src/sim_movej.cpp
```

先读代码即可。nano 中 Ctrl+W 搜索，Ctrl+X 退出。

### 先从 main() 读起

```cpp
ros::init(argc, argv, "book_sim_movej");
SimArm arm;
arm.hold(3.0);
arm.movej({{20.0, 0.0, 0.0, 0.0, 0.0}}, 4.0);
arm.hold(2.0);
arm.movej({{0.0, 0.0, 0.0, 0.0, 0.0}}, 4.0);
```

- ros::init 初始化 C++ ROS 节点。
- SimArm 是自己定义的类，arm 是它的对象，构造函数创建 ROS 发布器。
- hold 发布并保持当前模型姿态，参数单位为秒。
- movej 五个角度依次为底座、肩、肘、腕俯仰、腕旋转，单位为度；最后的 4.0 是秒。
- 双大括号用于初始化 std::array<double, 5>。这不是设备自带 SDK，是我们自己定义的模型 API。

### 然后读 movej()

```cpp
void movej(const std::array<double, 5> &degrees, const double duration)
```

void 表示不返回值；array 固定有五个 double；const 引用避免复制输入且不修改输入。

这个函数按顺序做四件事：

1. 检查时间必须大于 0。
2. `角度 × pi / 180` 转换为 ROS 使用的弧度，并检查模型限位。
3. 按经过的时间计算插值比例。
4. 约每秒 20 次发布中间姿态，直到目标位置。

```cpp
positions_[arm_names_[i]] = starts[i] + fraction * (targets[i] - starts[i]);
```

fraction 从 0 逐渐到 1。0 是起点，0.5 是中间，1 是终点。
这只是线性关节插值，没有加速度规划，也没有物理或碰撞仿真。

### 最后读 publish()

```cpp
sensor_msgs::JointState msg;
msg.header.stamp = ros::Time::now();
msg.name.push_back(item.first);
msg.position.push_back(item.second);
publisher_.publish(msg);
```

JointState 中 name 是关节名称，position 是对应弧度位置。
最终发布到 /joint_states，robot_state_publisher 据此更新 TF，RViz 随之变化。

程序保留其它八个可动关节为零位，总计发布十三个关节，保持整车 TF 完整。
本例五个手臂模型关节限位写成 [-1.57, 1.57]，对应当前提供的 URDF。
这是教学模型限位，不代表已经核对过的真实舵机安全范围；以后若换模型，需要一起更新。

## 3. 理解 CMakeLists.txt

```bash
nano src/book_arm_viewer/CMakeLists.txt
```

```cmake
find_package(catkin REQUIRED COMPONENTS roscpp sensor_msgs)
```

寻找 C++ ROS 和关节消息依赖。

```cmake
include_directories(${catkin_INCLUDE_DIRS})
```

让编译器找到 ros/ros.h 等头文件。

```cmake
add_executable(sim_movej src/sim_movej.cpp)
```

把这个 CPP 编译为名字叫 sim_movej 的可执行程序。

```cmake
target_link_libraries(sim_movej ${catkin_LIBRARIES})
```

将可执行程序连接到 ROS 库。只有头文件还不够。

## 4. 编译

退出 nano，在同一终端运行：

```bash
source /opt/ros/noetic/setup.bash
cd /home/firefly/car_ros_book/arm_view_ws
catkin_make -j2
```

看到 `Built target sim_movej`，且命令正常结束，就是编译成功。
如果有 error，停在这里看错误，不要继续运行旧二进制。

编译结果在：

```text
/home/firefly/car_ros_book/arm_view_ws/devel/lib/book_arm_viewer/sim_movej
```

CPP 是源代码，devel/lib 下的文件才是实际运行的机器程序。

## 5. 加载新编译的工作空间

```bash
source /home/firefly/car_ros_book/arm_view_ws/devel/setup.bash
unset ROS_HOSTNAME
export ROS_IP=127.0.0.1
export ROS_MASTER_URI=http://127.0.0.1:11331
```

此前只有模型和 Python 时可以直接指定 ROS_PACKAGE_PATH；现在还需要找到工作空间中的
编译产物，所以使用编译生成的 devel/setup.bash。每新开一个终端都重新 source。

## 6. 运行 C++ 模型演示

```bash
roslaunch book_arm_viewer view.launch use_gui:=false rviz_config:=/home/firefly/car_ros_book/arm_view_ws/src/book_arm_viewer/rviz/saved.rviz
```

use_gui:=false 表示程序模式，本次启动 C++ 的 sim_movej。
模型先保持 3 秒，底座 4 秒转到 20 度，停 2 秒，再 4 秒回零；最后保持。
若 RViz 打开慢而错过动作，等窗口打开后 Ctrl+C，再执行启动命令观察。

若不想使用以前的 saved.rviz，可使用我们提供的 model.rviz：

```bash
roslaunch book_arm_viewer view.launch use_gui:=false
```

## 7. 第一次亲手修改

先 Ctrl+C 停止模型，再编辑：

```bash
nano /home/firefly/car_ros_book/arm_view_ws/src/book_arm_viewer/src/sim_movej.cpp
```

Ctrl+W 搜索 `arm.movej`。把 main() 中第一条动作：

```cpp
arm.movej({{20.0, 0.0, 0.0, 0.0, 0.0}}, 4.0);
```

改成：

```cpp
arm.movej({{10.0, 0.0, 0.0, 0.0, 0.0}}, 6.0);
```

后面的回零保持不变。Ctrl+O、回车保存，Ctrl+X 退出。
再运行：

```bash
cd /home/firefly/car_ros_book/arm_view_ws
catkin_make -j2
source devel/setup.bash
roslaunch book_arm_viewer view.launch use_gui:=false rviz_config:=/home/firefly/car_ros_book/arm_view_ws/src/book_arm_viewer/rviz/saved.rviz
```

底座现在应在 6 秒内转到 10 度。C++ 修改后必须重新编译；仅保存 CPP 不会更新运行程序。

## 8. 再试肩关节

同样先停止、编辑，把第一条动作改成：

```cpp
arm.movej({{0.0, 10.0, 0.0, 0.0, 0.0}}, 6.0);
```

编译后启动，观察肩关节变化。不要修改每个关节名称来切换动作，改目标数组即可。

完成本课即可掌握：CPP → CMake 编译 → launch 启动 → 发布关节状态 → TF → RViz。
下一课再用 C++ 编写串口报文生成层，先输出并核对字节，不立即连接真实运动。
