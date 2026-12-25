# 第09篇：C++ 离线生成机械臂控制报文

第07课的“同一个节点既订阅又发布”解释补在第07篇第13节。本课进入抓取主线的协议层。
本例只生成并打印字节，没有串口库、ROS 发布器或设备写入，运行不会驱动实物。

## 1. 这一层在整个系统里做什么

当前模型链路：目标角度 -> 模型节点插值 -> JointState -> TF -> RViz。
以后实物链路：目标角度 -> 关节编号/方向/零位换算 -> 协议报文 -> 串口 -> 控制板。

本课先实现“位置数值 -> 报文”。不直接把模型每一帧状态都发送给舵机，也不假定
旧程序的角度换算已经适合实物。1500 只是编码例子，不是已验证的实物安全零位。

主机发送报文的格式参考已复制的 learm_serial.cpp 和 listen_arm_move_node.cpp。
当前只复现源码中确实使用的六路报文，不扩展尚未核对的单舵机协议。
duration_ms 的毫秒解释沿用旧程序和这类控制板的常见约定，接实物前仍须对照控制板资料。

## 2. 本次新增/修改

- 新增 `src/arm_packet_demo.cpp`，内含 buildSixServoPacket() 和 main()。
- CMakeLists.txt 增加 arm_packet_demo 编译目标和安装条目。
- 不改 package.xml、消息、URDF、RViz 和命令节点代码。

新增的核心 CMake 行：

```cmake
add_executable(arm_packet_demo src/arm_packet_demo.cpp)
target_compile_features(arm_packet_demo PRIVATE cxx_std_11)
```

这个程序只使用标准 C++，因此不需要链接 roscpp，也不调用 ros::init。
它是工作空间里的辅助程序，并不是每个可执行程序都必须是 ROS 节点。

## 3. 先在电脑查看和运行，无需小车

电脑普通终端（robo@rob）：

```bash
cd /home/robo/car_ros_book/arm_view_ws/src/book_arm_viewer
nano src/arm_packet_demo.cpp
```

看完按 Ctrl+X 退出。电脑有 g++ 时可直接编译：

```bash
g++ -std=c++11 -Wall -Wextra -pedantic src/arm_packet_demo.cpp -o /tmp/car_book_arm_packet_demo
/tmp/car_book_arm_packet_demo
```

无须 source ROS，不用启动 RViz，不需要 ROS Master。

## 4. 输出是什么

```text
离线报文，共 25 字节；未发送到设备
55 55 17 03 06 D0 07 01 DC 05 02 DC 05 03 DC 05 04 DC 05 05 DC 05 06 DC 05
```

按字段拆开看：

| 字节 | 根据旧源码的含义 |
|---|---|
| 55 55 | 固定帧头 |
| 17 | 十六进制23，旧六路报文的长度字段；总长度再加2个帧头字节是25 |
| 03 | 位置控制命令 |
| 06 | 六个舵机 |
| D0 07 | 时间字段，低字节先放；0x07D0 = 2000 |
| 01 DC 05 | 舵机1，目标0x05DC = 1500 |
| 02 DC 05 | 舵机2，目标1500 |
| …… | 直到舵机6 |

0x 前缀表示十六进制数。0x55 的十进制是85，0x17 的十进制是23。
终端为便于阅读显示两个十六进制字符；以后串口实际发送的是一个字节，
不是发送字符串 "55" 这两个字符。

## 5. C++ 函数怎么读

```cpp
std::vector<std::uint8_t> buildSixServoPacket(
  const std::array<int, 6> &positions, int duration_ms)
```

- 返回值 vector<uint8_t>：装了一串字节的数组，长度可增长。
- uint8_t：8位无符号整数，存一个字节。
- array<int, 6>：六个位置数值，按控制板编号1~6排序。
- const 引用：读取已有数组，不复制，不通过此参数修改它。
- duration_ms：时间字段。

这里输入顺序不是模型中“底座到腕部”的顺序。旧程序把底座映射到编号6，夹爪编号1。
下一步核对实物映射时必须分清它们。

```cpp
packet.push_back(0x55);
```

在报文末尾追加一个字节。

```cpp
duration_ms & 0xFF
(duration_ms >> 8) & 0xFF
```

第一行取低8位，第二行右移8位后再取低8位，得到原数的高字节。
例如2000 = 0x07D0，低字节D0，高字节07，按D0 07顺序装入报文。

```cpp
static_cast<std::uint8_t>(...)
```

明确转换为单字节整数。main() 打印时再转成 unsigned int，避免流把 uint8_t
当字符显示。setw(2) 和 setfill('0') 只控制打印格式，不改变报文内容。

## 6. 在小车运行的步骤

电脑普通终端先备份小车 CMake 文件，再复制新增源码与编译配置。
本节只改我们自己包里的 CMakeLists.txt；已有源码改动请先保留，不能覆盖不相关文件。

```bash
ssh firefly@10.75.110.125 'cp -n /home/firefly/car_ros_book/arm_view_ws/src/book_arm_viewer/CMakeLists.txt /home/firefly/car_ros_book/arm_view_ws/src/book_arm_viewer/CMakeLists.txt.before_lesson09'

scp /home/robo/car_ros_book/arm_view_ws/src/book_arm_viewer/src/arm_packet_demo.cpp firefly@10.75.110.125:/home/firefly/car_ros_book/arm_view_ws/src/book_arm_viewer/src/
```

小车 SSH 或 VNC 终端打开 CMake 文件：

```bash
nano /home/firefly/car_ros_book/arm_view_ws/src/book_arm_viewer/CMakeLists.txt
```

在已有编译目标后添加（如果已存在就不要重复添加）：

```cmake
add_executable(arm_packet_demo src/arm_packet_demo.cpp)
target_compile_features(arm_packet_demo PRIVATE cxx_std_11)
```

在现有 install(TARGETS ...) 的目标列表里再加 arm_packet_demo。示例：

```cmake
install(TARGETS sim_movej arm_command_node arm_packet_demo RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
```

Ctrl+O、回车保存，Ctrl+X 退出。然后小车终端：

```bash
source /opt/ros/noetic/setup.bash
cd /home/firefly/car_ros_book/arm_view_ws
catkin_make -j2
source devel/setup.bash
rosrun book_arm_viewer arm_packet_demo
```

rosrun 能运行包中的普通程序，不要求这个程序创建 ROS 节点。
输出应与电脑的25字节例子一致。这里不启动 learm.launch，不需要任何串口设备。

## 7. 接下来怎样接近抓取

确认报文生成后，下一步先核对控制板型号/协议、舵机编号、实际零位、方向、
可用行程、供电和停止方法。然后做单关节小动作验证，建立真实关节映射。
旧驱动没有读取实际位置的代码，不能把发送成功当成舵机已到位。

再完成固定位置的张爪、接近、闭合、抬起、放置，之后才接 D415 的坐标标定与目标识别。
