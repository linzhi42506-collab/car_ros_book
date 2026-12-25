# 第12课：自己的C++节点接入真实机械臂串口

本课的ROS工程代码由你自己输入。此次只创建学习文档，没有改工程、上传小车或运行硬件。

这一课分两部分：先连接真实串口，再扩展单关节动作。
你已完成第一部分并确认端口被占用，现在从第13节继续，实现真实发送。
不再做重复打印练习，也不用重新配置RViz。

## 1. 已知条件和本步边界

已知：/dev/learm当前指向ttyUSB1，当前用户有权限；旧启动文件使用9600波特率。
控制板总开关已由你确认；照片给出了当前姿态，但没有给出控制板当前保存的位置数值。

本步程序只打开和关闭串口，没有ser.write、动作组或归零命令。
“打开成功”证明系统允许程序访问串口，不证明控制板已响应，也不证明舵机位置正确。
串口打开可能改变USB转串口控制线状态，某些控制板可能复位，因此本步也在人在设备旁时运行。

开关断电后承重关节可能失去保持力，要注意支撑机械臂；不把Ctrl+C当成实物急停。
本课不会要求你在通电时拆接线或手扳关节。

## 2. 本步文件清单

全部相对小车包目录：

```text
/home/firefly/car_ros_book/arm_view_ws/src/book_arm_viewer
```

| 文件 | 操作 |
|---|---|
| src/arm_serial_probe.cpp | 新增：打开串口的C++节点 |
| launch/serial_probe.launch | 新增：给新节点配置参数 |
| package.xml | 增加serial依赖 |
| CMakeLists.txt | 查找serial库，编译链接新节点 |

不改旧驱动learm_serial.cpp，也不改第10课的消息、协议和接收节点。

## 3. 先确认串口没有被占用

小车SSH或VNC终端（firefly@firefly）：

```bash
sudo fuser -v /dev/learm
```

如果仍提示找不到fuser，先执行：

```bash
sudo apt install psmisc
```

再检查。fuser无输出且无报错通常表示没有发现占用；如果列出PID，先查看：

```bash
ps -p 这里替换为实际PID -o pid,args
```

不要原样输入“这里替换为实际PID”；也不要用fuser -k。
若是你之前启动的旧驱动，回到它的启动终端Ctrl+C停止，再重新检查。
不能同时运行fy_arm_node和本课新节点来使用同一个串口。

## 4. 检查serial库并备份配置

```bash
source /opt/ros/noetic/setup.bash
source /home/firefly/car_ros_book/arm_view_ws/devel/setup.bash
rospack find serial
```

能输出目录就说明ROS能找到它，不用安装。若确实package serial not found，再执行：

```bash
sudo apt install ros-noetic-serial
```

serial是C++串口库，不是Python的pyserial。

```bash
cd /home/firefly/car_ros_book/arm_view_ws/src/book_arm_viewer
cp -n CMakeLists.txt CMakeLists.txt.before_lesson12
cp -n package.xml package.xml.before_lesson12
```

## 5. 新建C++节点

```bash
nano src/arm_serial_probe.cpp
```

输入完整代码：

```cpp
#include <exception>
#include <stdexcept>
#include <string>

#include <ros/ros.h>
#include <serial/serial.h>

class ArmSerialProbe
{
public:
  ArmSerialProbe() : private_nh_("~")
  {
    std::string port;
    int baud;
    private_nh_.param<std::string>("port", port, "/dev/learm");
    private_nh_.param<int>("baud", baud, 9600);
    if (baud != 9600) {
      throw std::invalid_argument("本课只使用已确认的9600波特率");
    }

    serial_port_.setPort(port);
    serial_port_.setBaudrate(baud);
    serial_port_.setBytesize(serial::eightbits);
    serial_port_.setParity(serial::parity_none);
    serial_port_.setStopbits(serial::stopbits_one);
    serial_port_.setFlowcontrol(serial::flowcontrol_none);
    serial::Timeout timeout = serial::Timeout::simpleTimeout(1000);
    serial_port_.setTimeout(timeout);
    serial_port_.open();

    if (!serial_port_.isOpen()) {
      throw std::runtime_error("串口没有成功打开");
    }
    ROS_INFO("串口已打开：%s，%d；本节点不发送动作数据", port.c_str(), baud);
  }

  ~ArmSerialProbe()
  {
    // 析构时释放串口，不向控制板发送任何停止或动作报文。
    try {
      if (serial_port_.isOpen()) {
        serial_port_.close();
      }
    } catch (const std::exception &error) {
      ROS_WARN("关闭串口时出错：%s", error.what());
    }
  }

private:
  ros::NodeHandle private_nh_;
  serial::Serial serial_port_;
};

int main(int argc, char **argv)
{
  ros::init(argc, argv, "arm_serial_probe");
  try {
    ArmSerialProbe node;
    ros::spin();
  } catch (const std::exception &error) {
    ROS_FATAL("串口连接失败：%s", error.what());
    return 1;
  }
  return 0;
}
```

Ctrl+O、回车保存，Ctrl+X退出。

### 新语法和ROS框架

- `ArmSerialProbe() : private_nh_("~")` 是构造函数的初始化列表，在构造函数体执行前
  创建私有NodeHandle。`~` 表示参数放在这个节点自己的命名空间下。
- `param("port", port, "/dev/learm")` 从ROS参数读取值；未配置时使用第三个参数的默认值。
- `serial::Serial serial_port_` 是串口对象，类对象里持有它，节点运行期间保持其生命周期。
- `~ArmSerialProbe()` 中的波浪号是C++析构函数语法，和上面字符串"~"含义不同。
- Ctrl+C让spin返回，node离开作用域时析构，关闭串口。关闭串口不等于停止舵机。
- 8位数据、无校验、1位停止位、无流控，与旧驱动使用该库的默认设置一致。
- 本节点没有发布器/订阅器。不是每个ROS节点都必须发布或订阅话题，当前只是参数化设备连接。

## 6. 修改package.xml

```bash
nano package.xml
```

在已有依赖旁、`</package>`之前新增一次：

```xml
<depend>serial</depend>
```

depend同时声明构建、导出和运行依赖。已有roscpp等依赖保持原样。

## 7. 修改CMakeLists.txt

```bash
nano CMakeLists.txt
```

把现有的find_package行增加serial：

```cmake
find_package(catkin REQUIRED COMPONENTS message_generation roscpp sensor_msgs serial)
```

把catkin_package行也增加serial：

```cmake
catkin_package(CATKIN_DEPENDS message_runtime roscpp sensor_msgs serial)
```

已有`include_directories(${catkin_INCLUDE_DIRS})`保留。
在其它编译目标后新增：

```cmake
add_executable(arm_serial_probe src/arm_serial_probe.cpp)
target_compile_features(arm_serial_probe PRIVATE cxx_std_11)
target_link_libraries(arm_serial_probe ${catkin_LIBRARIES})
```

它没有引用本包生成的消息头，不需要添加消息生成依赖。
在现有install(TARGETS ...)的列表中追加arm_serial_probe，保留所有原目标，例如：

```cmake
install(TARGETS sim_movej arm_command_node arm_packet_demo packet_preview_node arm_serial_probe RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
```

不要照抄旧文档覆盖整个CMake，否则可能丢掉第10课的ServoTarget消息和packet_preview_node目标。

## 8. 新建启动文件

```bash
nano launch/serial_probe.launch
```

完整内容：

```xml
<launch>
  <arg name="port" default="/dev/learm" />
  <arg name="baud" default="9600" />
  <node pkg="book_arm_viewer" type="arm_serial_probe"
        name="book_arm_serial_probe" output="screen" required="true">
    <param name="port" value="$(arg port)" />
    <param name="baud" type="int" value="$(arg baud)" />
  </node>
</launch>
```

launch里的node name会覆盖CPP初始化时的节点名，因此实际节点叫book_arm_serial_probe。
param放在node标签内部，所以能由C++的私有NodeHandle读取。
本launch没有include旧驱动、RViz或任何自动演示程序。

## 9. 编译

```bash
source /opt/ros/noetic/setup.bash
cd /home/firefly/car_ros_book/arm_view_ws
catkin_make -j2
source devel/setup.bash
```

先确认编译无error且有`Built target arm_serial_probe`，再运行。本文代码尚未在小车编译验证，
实际编译结果以你的输出为准。

## 10. 打开串口

人在设备旁，观察当前姿态，并确认原驱动没有占用串口。小车终端运行：

```bash
unset ROS_HOSTNAME
export ROS_IP=127.0.0.1
export ROS_MASTER_URI=http://127.0.0.1:11331
roslaunch book_arm_viewer serial_probe.launch
```

独立Master不存在时roslaunch会启动它；已经存在则共用。
预期日志：

```text
串口已打开：/dev/learm，9600；本节点不发送动作数据
```

这不等于机械臂已回复。代码没有read，也没有write。

新开一个小车终端，查看：

```bash
sudo fuser -v /dev/learm
```

这次应看到我们的程序占用了设备。在启动终端Ctrl+C退出后，再检查占用应消失。

若提示找不到设备，重新检查/dev/learm链接；Permission denied就查权限；serial库找不到
则检查rospack find serial。不要改成sudo roslaunch来绕过问题。

## 11. 接下来仍在本课内扩展单路动作

第一部分已经完成：你确认节点能打开串口，占用检查也能看到它。
下面直接增加单路10字节报文发送，做一次编号和动作的对应确认。
旧软件映射中ID=1是夹爪，但你描述的物理关节编号不是控制板ID；两者不要混用。
1500是控制板位置数值，不代表当前姿态、0度或已标定的归零位置。

## 12. 串口接口的源码依据（本课答疑）

这些接口属于第三方 C++ 库 wjwwood/serial，不是 ROS 核心接口，也不是机械臂专用运动函数。
`#include <serial/serial.h>` 引入声明，`serial::Serial serial_port_;` 创建对象；
`serial_port_` 是本课自己取的变量名，旧驱动同类对象叫 `ser`。

上游原始头文件：
https://github.com/wjwwood/serial/blob/master/include/serial/serial.h

本机保存的旧驱动 `/home/robo/car_ros_book/learm_serial.cpp` 第98—102行原文：

```cpp
ser.setPort(port);
ser.setBaudrate(baud);
serial::Timeout to = serial::Timeout::simpleTimeout(1000);
ser.setTimeout(to);
ser.open();
```

小车原文件路径是 `/home/firefly/fyrobot_ws/src/learm_ctr/src/learm_serial.cpp`。
旧驱动没有显式写出下面四项；本课根据库接口补充，值与库的构造函数默认值一致：

```cpp
serial_port_.setBytesize(serial::eightbits);          // 8位数据
serial_port_.setParity(serial::parity_none);          // 无校验
serial_port_.setStopbits(serial::stopbits_one);       // 1位停止位
serial_port_.setFlowcontrol(serial::flowcontrol_none); // 无流控
```

源码位置（上游 master 分支可能随更新移动行号）：

| 接口/依据 | serial.h行号 | 含义 |
|---|---|---|
| Serial构造函数默认参数 | 180—186 | 默认9600、8N1、无流控 |
| open | 191—205 | 打开已配置的串口 |
| setPort | 404—413 | 设置串口设备路径 |
| setBaudrate | 493—498 | 设置波特率 |
| setBytesize | 513—520 | 设置数据位数 |
| setParity | 531—539 | 设置校验方式 |
| setStopbits | 550—558 | 设置停止位 |
| setFlowcontrol | 571—578 | 设置流控 |
| Timeout::simpleTimeout | 103—114 | 创建读写超时配置，单位毫秒 |
| setTimeout | 455—461 | 应用超时配置 |

`simpleTimeout` 的原始注释：

> A long that defines the time in milliseconds until a timeout occurs after a call to read or write is made.

因此1000表示读写超时配置为1000毫秒，不是机械臂动作时间，也不能理解成保证open在1秒后超时。

在小车上自行查看已安装版本（只读，不打开设备）：

```bash
less -N /opt/ros/noetic/include/serial/serial.h
```

在less里输入 `/setBaudrate` 后回车搜索，按n找下一处，按q退出。
也可依次搜索 `setBytesize`、`simpleTimeout`、`class Serial`。
如果此路径不存在且通过apt安装，执行以下命令查实际安装路径：

```bash
dpkg -L ros-noetic-serial | grep '/serial/serial.h$'
```

如果是源码工作空间提供的serial包，先执行 `rospack find serial`，
再到返回的包目录查看 `include/serial/serial.h`。
本次核对了上游源码和本地旧驱动副本，没有读取小车当前安装的头文件。

## 13. 第二部分：从“打开串口”到“真实发送”

本次新增链路：

```text
rostopic pub（你给目标）
  → /book_arm/servo_target（ServoMove消息）
  → ArmSerialDriver::targetCallback（ROS回调）
  → buildSingleServoPacket（普通C++函数，生成10字节）
  → serial_port_.write（交给串口）
  → 控制板解析报文并驱动舵机
```

本步不用打开RViz。之前的仿真节点没有接入这条链路，所以实物动作后，RViz模型不会自动同步。
保留原来的arm_serial_probe作为连接示例，另建arm_serial_driver负责控制。
启动新节点本身不发运动报文；收到你发布的目标才发送。

以下文件均位于小车包目录：

```text
/home/firefly/car_ros_book/arm_view_ws/src/book_arm_viewer
```

| 文件 | 本次修改 | 作用 |
|---|---|---|
| msg/ServoMove.msg | 新增 | 一个舵机的编号、目标、耗时 |
| src/arm_protocol.hpp | 末尾追加函数 | 生成单舵机报文，保留原六舵机函数 |
| src/arm_serial_driver.cpp | 新增 | 订阅目标并写串口 |
| CMakeLists.txt | 增加消息和目标 | 生成消息头，编译、链接节点 |
| launch/serial_driver.launch | 新增 | 指定串口参数，启动节点 |

package.xml上一部分已加入serial依赖，此次不必再改。URDF、RViz、原厂驱动都不改。

### 先停止占用串口的probe节点

回到运行serial_probe.launch的终端，按Ctrl+C。两个节点不能一起操作这个端口。
后面所有命令都在小车SSH终端执行，不是在自己电脑的ROS2终端执行。

```bash
cd /home/firefly/car_ros_book/arm_view_ws/src/book_arm_viewer
cp -n CMakeLists.txt CMakeLists.txt.before_single_servo
cp -n src/arm_protocol.hpp src/arm_protocol.hpp.before_single_servo
```

编辑文件都采用：输入nano命令 → 粘贴代码 → Ctrl+O → 回车 → Ctrl+X。

## 14. 新建单舵机ROS消息

```bash
nano msg/ServoMove.msg
```

完整内容：

```text
# 控制板舵机编号，本项目使用1~6。
uint8 id
# 控制板位置数值，沿用原协议500~2500，不是角度。
uint16 position
# 控制板执行本次运动的时间，单位毫秒。
uint16 duration_ms
```

旧ServoTarget是一次指定六路；这里ServoMove只指定一路，不会给另外五路写入新目标。
这两个名字区分的是六路和单路，不是发送方与接收方。
ROS编译后自动生成`book_arm_viewer/ServoMove.h`，不要自己新建这个头文件。

## 15. 给协议头文件追加单路函数

```bash
nano src/arm_protocol.hpp
```

保留原有include、`#pragma once`和`buildSixServoPacket`。在文件最末尾、原函数结束的
右花括号之后追加下面整个函数；不要放进原函数里面。

```cpp
inline std::vector<std::uint8_t> buildSingleServoPacket(
  int id, int position, int duration_ms)
{
  if (id < 1 || id > 6) {
    throw std::invalid_argument("舵机编号须为1~6");
  }
  if (position < 500 || position > 2500) {
    throw std::invalid_argument("位置数值须为500~2500");
  }
  if (duration_ms < 1 || duration_ms > 65535) {
    throw std::invalid_argument("动作时间须为1~65535毫秒");
  }

  const std::vector<std::uint8_t> packet = {
    0x55, 0x55,  // 帧头
    0x08,        // 长度：3×舵机数+5；本次只有1个舵机
    0x03,        // 舵机运动命令
    0x01,        // 本次控制1个舵机
    static_cast<std::uint8_t>(duration_ms & 0xFF),
    static_cast<std::uint8_t>((duration_ms >> 8) & 0xFF),
    static_cast<std::uint8_t>(id),
    static_cast<std::uint8_t>(position & 0xFF),
    static_cast<std::uint8_t>((position >> 8) & 0xFF)
  };
  return packet;
}
```

这里用到的vector、cstdint、stdexcept头文件，第10课已经放在这个.hpp开头。
函数接收普通整数，返回字节数组，与ROS、串口无关，所以其他程序也能复用。

长度字段0x08不包含前面两个0x55，因此整个报文是10字节。
不能把六路报文的舵机数量改成1就继续发25字节；长度、内容也必须对应调整。
协议依据是实验指导书PDF第227页的CMD_SERVO_MOVE，波特率见第226页。

例如ID=1、position=1500、duration_ms=1000，编码结果应为：

```text
55 55 08 03 01 E8 03 01 DC 05
```

500~2500来自旧程序的位置范围，暂时只做协议输入检查；后面会为每个关节建立自己的角度映射。

## 16. 新建真实控制节点

```bash
nano src/arm_serial_driver.cpp
```

完整内容：

```cpp
#include <cstddef>
#include <cstdint>
#include <exception>
#include <stdexcept>
#include <string>
#include <vector>

#include <ros/ros.h>
#include <serial/serial.h>
#include <book_arm_viewer/ServoMove.h>

#include "arm_protocol.hpp"

class ArmSerialDriver
{
public:
  ArmSerialDriver() : private_nh_("~")
  {
    std::string port;
    int baud;
    private_nh_.param<std::string>("port", port, "/dev/learm");
    private_nh_.param<int>("baud", baud, 9600);
    if (baud != 9600) {
      throw std::invalid_argument("本课使用已确认的9600波特率");
    }

    serial_port_.setPort(port);
    serial_port_.setBaudrate(baud);
    serial_port_.setBytesize(serial::eightbits);
    serial_port_.setParity(serial::parity_none);
    serial_port_.setStopbits(serial::stopbits_one);
    serial_port_.setFlowcontrol(serial::flowcontrol_none);
    serial::Timeout timeout = serial::Timeout::simpleTimeout(1000);
    serial_port_.setTimeout(timeout);
    serial_port_.open();
    if (!serial_port_.isOpen()) {
      throw std::runtime_error("串口没有成功打开");
    }

    target_sub_ = nh_.subscribe(
      "/book_arm/servo_target", 1,
      &ArmSerialDriver::targetCallback, this);

    ROS_INFO("串口已打开：%s，%d；等待 /book_arm/servo_target",
             port.c_str(), baud);
  }

  ~ArmSerialDriver()
  {
    try {
      if (serial_port_.isOpen()) {
        serial_port_.close();
      }
    } catch (const std::exception &error) {
      ROS_WARN("关闭串口时出错：%s", error.what());
    }
  }

private:
  void targetCallback(const book_arm_viewer::ServoMoveConstPtr &msg)
  {
    std::vector<std::uint8_t> packet;
    try {
      packet = buildSingleServoPacket(
        msg->id, msg->position, msg->duration_ms);
    } catch (const std::invalid_argument &error) {
      ROS_WARN("拒绝本次目标：%s", error.what());
      return;
    }

    try {
      // 这一行才是真正的串口发送，不是ROS话题发布。
      const std::size_t written = serial_port_.write(packet);
      if (written != packet.size()) {
        ROS_ERROR_STREAM("串口仅写入 " << written << "/" << packet.size()
                         << " 字节，退出节点；不自动重发");
        ros::shutdown();
        return;
      }

      ROS_INFO("已写入%zu字节：ID=%u，position=%u，duration_ms=%u",
               written,
               static_cast<unsigned int>(msg->id),
               static_cast<unsigned int>(msg->position),
               static_cast<unsigned int>(msg->duration_ms));
    } catch (const std::exception &error) {
      ROS_ERROR("串口写入失败，退出节点：%s", error.what());
      ros::shutdown();
    }
  }

  ros::NodeHandle nh_;
  ros::NodeHandle private_nh_;
  serial::Serial serial_port_;
  ros::Subscriber target_sub_;
};

int main(int argc, char **argv)
{
  ros::init(argc, argv, "arm_serial_driver");
  try {
    ArmSerialDriver node;
    ros::spin();
  } catch (const std::exception &error) {
    ROS_FATAL("驱动运行失败：%s", error.what());
    return 1;
  }
  return 0;
}
```

这份代码在probe基础上增加了消息头、订阅器和回调。串口配置沿用你已经运行成功的部分。
节点不在回调中等待整个动作时间；duration_ms随报文传给控制板，由控制板执行运动。

### 这次要理解的ROS和C++关系

`ArmSerialDriver node;`创建一个对象，构造函数打开串口并注册订阅。
`ros::spin()`持续处理回调；没有消息时不会反复发送报文。

```cpp
target_sub_ = nh_.subscribe(
  "/book_arm/servo_target", 1,
  &ArmSerialDriver::targetCallback, this);
```

- `nh_`负责建立普通ROS连接，`private_nh_`负责读取本节点参数。
- `1`是等待处理的订阅消息队列长度，不是控制舵机数量。
- `&ArmSerialDriver::targetCallback`提供成员函数的地址，让ROS知道有消息后调用哪个函数。
- `this`指向当前这个ArmSerialDriver对象，让ROS知道在“哪一个对象”上调用这个函数。
- `target_sub_`保存订阅对象；把它做成成员变量，订阅才能跟随整个node对象持续存在。

`ServoMoveConstPtr`是ROS生成的只读消息共享指针类型，`msg->position`访问消息中的字段。
这里不用手动new或delete，也没有使用auto；明确类型更便于你对照看。

回调先调用普通编码函数，再调用串口对象的write。前者只算数据，后者才把数据交给设备。
因此“一个CPP接收ROS命令，同时发送串口数据”完全成立；串口发送不是ROS Publisher。

`written`是实际写入的字节数。日志“已写入10字节”只表示串口库写入成功；本程序没有
读取控制板应答或舵机位置，所以不会声称“已到位”。partial write时退出，不盲目重发残缺报文。

## 17. 修改CMakeLists.txt

```bash
nano CMakeLists.txt
```

第一处：找到原来的`add_message_files`，在同一个列表里加入ServoMove.msg。
已有两种消息要保留，改完应该类似：

```cmake
add_message_files(
  FILES
  ArmTarget.msg
  ServoTarget.msg
  ServoMove.msg
)
```

不要另外复制第二套generate_messages或catkin_package。原有generate_messages保持原样。

第二处：在其他可执行目标后追加：

```cmake
add_executable(arm_serial_driver src/arm_serial_driver.cpp)
target_compile_features(arm_serial_driver PRIVATE cxx_std_11)
target_link_libraries(arm_serial_driver ${catkin_LIBRARIES})
add_dependencies(arm_serial_driver
  ${${PROJECT_NAME}_EXPORTED_TARGETS}
  ${catkin_EXPORTED_TARGETS}
)
```

这次包含本包生成的ServoMove.h，所以需要add_dependencies：先生成消息头，再编译CPP。
上一部分的probe没有引用自定义消息头，因此两者在这里不同。

第三处：在已有`install(TARGETS ...)`目标列表中追加arm_serial_driver。
如果你的目标列表与前几课一致，完整这一段可以写成：

```cmake
install(TARGETS
  sim_movej
  arm_command_node
  arm_packet_demo
  packet_preview_node
  arm_serial_probe
  arm_serial_driver
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)
```

如还有其他目标也要保留。已有安装launch、rviz、msg目录的install(DIRECTORY ...)保留。
find_package和catkin_package上一部分已经增加serial，这次无需再增加依赖。

## 18. 新建启动文件

```bash
nano launch/serial_driver.launch
```

完整内容：

```xml
<launch>
  <arg name="port" default="/dev/learm" />
  <arg name="baud" default="9600" />
  <node pkg="book_arm_viewer" type="arm_serial_driver"
        name="book_arm_serial_driver" output="screen" required="true">
    <param name="port" value="$(arg port)" />
    <param name="baud" type="int" value="$(arg baud)" />
  </node>
</launch>
```

type对应CMake的可执行文件名，name是运行中的ROS节点名，两者可以不同。
此文件不启动probe、旧fy_arm_node或自动动作程序。

## 19. 编译并启动驱动（终端A）

```bash
source /opt/ros/noetic/setup.bash
cd /home/firefly/car_ros_book/arm_view_ws
catkin_make -j2
```

编译成功后继续；失败就先处理编译错误，不运行旧的可执行文件。

```bash
source devel/setup.bash
unset ROS_HOSTNAME
export ROS_IP=127.0.0.1
export ROS_MASTER_URI=http://127.0.0.1:11331
roslaunch book_arm_viewer serial_driver.launch
```

预期出现：

```text
串口已打开：/dev/learm，9600；等待 /book_arm/servo_target
```

这个终端保持运行。无需VNC或RViz，SSH即可完成本步。

## 20. 发布一个单舵机目标（终端B）

新开一个SSH连接小车，先设置同一套环境：

```bash
source /opt/ros/noetic/setup.bash
source /home/firefly/car_ros_book/arm_view_ws/devel/setup.bash
unset ROS_HOSTNAME
export ROS_IP=127.0.0.1
export ROS_MASTER_URI=http://127.0.0.1:11331
rosmsg show book_arm_viewer/ServoMove
rostopic info /book_arm/servo_target
```

消息应包含id、position、duration_ms；话题订阅者应有/book_arm_serial_driver。
127.0.0.1在这里指小车自己，因为两个终端都是SSH登录小车后执行命令。

下面这条是实际动作命令：按照旧软件映射控制ID=1（夹爪），目标1500，耗时1000毫秒。
1500只是本次选定的目标值，不是角度或“回零”。实物接线是否沿用旧映射，通过这次观察确认。

```bash
rostopic pub -1 /book_arm/servo_target book_arm_viewer/ServoMove \
  '{id: 1, position: 1500, duration_ms: 1000}'
```

`-1`表示发布一条消息，不用-r持续循环。工具显示“latching ... for 3.0 seconds”是短暂
保留发布连接供订阅者接收，不是控制板重复执行3秒。

终端A应打印：

```text
已写入10字节：ID=1，position=1500，duration_ms=1000
```

观察实际哪个关节动作，记下一行“ID1对应什么”。如果已经处于1500，它可能没有可见动作；
需要区分时，把同一命令中的position改成1600，再发送一次即可，不安排多轮多角度测试。
若实际动的是别的关节，就记录真实对应关系，不按照软件表强行解释。

本次只需要确认消息能到回调、10字节能写入、实物动作能对应。不要求现在把六个关节全标定。
连续给同一舵机发送新目标时，本程序不会等待上次运动完成；动作覆盖方式由控制板决定。

## 21. 怎么判断问题在哪一层

| 现象 | 优先检查 |
|---|---|
| ServoMove.h找不到 | 消息是否加入add_message_files；是否写了add_dependencies并重新编译 |
| rosmsg找不到ServoMove | 编译是否成功；终端是否source了本工作空间的devel/setup.bash |
| 话题没有订阅者 | 驱动是否还在运行；两个终端ROS_MASTER_URI是否都是11331 |
| 串口打不开 | probe或旧驱动是否仍占用；/dev/learm是否还存在 |
| 提示拒绝目标 | ID范围、position范围、duration_ms是否符合编码函数检查 |
| 写入10字节但实物不动 | 目标可能等于当前位置；也需核对控制板供电、端口、协议及ID；写入日志不是应答 |
| 实物动但RViz不动 | 正常，本步没有实物状态反馈或模型同步节点 |

需要退出时在终端A按Ctrl+C，程序释放串口；退出不会取消已经发送给控制板的运动。

## 22. 做完这一步，下一步是什么

本步完成标志是：你用自己写的ROS订阅节点，成功让一个实物舵机响应目标。
这时你已经打通“ROS消息→回调→协议→串口→实物”，不再只是模型演示。

接下来建立关节配置表：控制板ID、对应URDF关节名、方向、角度与控制值的关系、使用范围。
然后写角度转换函数，让上层继续使用角度，串口驱动处理原始位置数值；再接入多关节目标。
这些是后续将视觉物体位置转换为机械臂抓取动作的基础，不需要先全面补完C++语法。

目前旧代码提供的映射仅供对照：

| 控制板ID | 原URDF关节名 | 原软件含义 |
|---|---|---|
| 1 | joint_sixth_seventh_1_1 | 夹爪 |
| 2 | joint_fifth_sixth | 腕部旋转 |
| 3 | joint_fourth_fifth | 腕部俯仰 |
| 4 | joint_third_fourth | 肘部 |
| 5 | joint_second_third | 肩部 |
| 6 | joint_base_second | 底座旋转 |

本次只更新了学习文档，没有替你创建小车上的ROS文件，没有运行实物动作。
以上新增驱动尚未在小车编译或验证；以你实际编译和运行结果为准。

## 23. 编译排错：单路报文函数的分号、括号和名字（2026-10-22）

本次日志中首个错误为`0x55,0x55;`。花括号初始化列表中元素之间用逗号，不能用分号。
后面的return和右花括号错误可能是连带错误，也可能存在多余的右花括号。
另一个已确认的拼写问题是`buildSingleServoPaket`，应为`buildSingleServoPacket`。

小车SSH终端执行：

```bash
cd /home/firefly/car_ros_book/arm_view_ws/src/book_arm_viewer
cp -n src/arm_protocol.hpp src/arm_protocol.hpp.before_syntax_fix
nano src/arm_protocol.hpp
```

保留文件开头的include和第一个六舵机函数；从单舵机函数的`inline`行开始到文件末尾，
替换为第15节给出的完整单路函数。它应是文件最后一个函数，函数名必须写为
`buildSingleServoPacket`。这个头文件原设计没有namespace包裹，函数外不要再留多余的`};`。

特别核对以下结构：

```cpp
const std::vector<std::uint8_t> packet = {
  // 各元素用逗号隔开；最后一个元素后也允许逗号。
};             // 这里结束vector初始化。
return packet; // 仍然在函数内部。
}              // 这里才结束函数。
```

上面是结构说明，不是完整替换代码；完整内容见第15节。
日志粘贴可能吞掉尖括号，但真实文件中仍需保留`std::vector<std::uint8_t>`和
`static_cast<std::uint8_t>(...)`里的`< >`。

Ctrl+O、回车保存，Ctrl+X退出。检查函数定义和调用的拼写：

```bash
rg -n 'buildSingleServo' src/arm_protocol.hpp src/arm_serial_driver.cpp
```

如果小车没有rg，用`grep -n 'buildSingleServo' src/arm_protocol.hpp src/arm_serial_driver.cpp`。
两处都应使用`buildSingleServoPacket`。然后重新编译：

```bash
source /opt/ros/noetic/setup.bash
cd /home/firefly/car_ros_book/arm_view_ws
catkin_make -j2
```

只有编译成功后才执行`source devel/setup.bash`并继续第19节。
不需要删build或devel，不需要修改CMake或重新安装库。
arm_packet_demo虽未调用新函数，但include了这个头，因此头文件语法错误也会使它编译失败。

## 24. 编译排错：驱动变量拼写和误粘贴的Markdown标记

第二次日志显示arm_packet_demo和packet_preview_node均已编译通过；当前报错在
`src/arm_serial_driver.cpp`。下面根据编译日志确认三处问题，未读取小车完整源码。

```bash
nano /home/firefly/car_ros_book/arm_view_ws/src/book_arm_viewer/src/arm_serial_driver.cpp
```

1. 第40行附近：将`target_sub = nh_.subscribe(...)`的变量改为`target_sub_`。
   类中声明的成员是`ros::Subscriber target_sub_;`，使用时名字必须完全相同。
2. 第72行附近：将`seral_port_.write(packet)`改为`serial_port_.write(packet)`，补上i。
3. 第111行附近：删除单独一行的三个反引号。它是聊天或文档的代码块标记，不属于C++。
   如果文件开头也粘入了三个反引号加cpp，同样删除。

修改后的两处核心语句应为：

```cpp
target_sub_ = nh_.subscribe(
  "/book_arm/servo_target", 1,
  &ArmSerialDriver::targetCallback, this);
```

```cpp
const std::size_t written = serial_port_.write(packet);
```

保存退出后，检查代码块标记是否已清除：

```bash
cd /home/firefly/car_ros_book/arm_view_ws/src/book_arm_viewer
grep -n '\x60' src/arm_serial_driver.cpp
```

上面使用GNU grep匹配反引号；正常应无输出。然后重新编译：

```bash
source /opt/ros/noetic/setup.bash
cd /home/firefly/car_ros_book/arm_view_ws
catkin_make -j2
```

编译成功后再source devel/setup.bash并继续第19节启动。无需修改CMake或删除构建目录。
如需核对完整源码，在小车执行下面命令，并提供输出；不能仅凭当前日志认定全部代码无误：

```bash
nl -ba /home/firefly/car_ros_book/arm_view_ws/src/book_arm_viewer/src/arm_serial_driver.cpp
```

成员名末尾的下划线是本教程的命名习惯，不是C++特殊语法，但声明和使用必须一致。

## 25. 已通过SSH直接修复并编译（2026-10-22）

本次用户明确要求直接修改小车，已连接192.168.31.241读取实际源码并修改
`/home/firefly/car_ros_book/arm_view_ws/src/book_arm_viewer/src/arm_serial_driver.cpp`。
前面各节的“未修改小车、尚未编译”描述是编写教程当时的状态；本节记录实际修复结果。

实际修复四处：

- `target_sub`改为已声明的`target_sub_`。
- `seral_port_`改为已声明的`serial_port_`。
- 删除末尾混入的三个反引号。
- 补回漏写的串口参数读取，否则port仍为空字符串，运行时不能打开设备：

```cpp
private_nh_.param<std::string>("port", port, "/dev/learm");
```

第四处不是编译错误，编译器不会替你判断空字符串是否是有效串口路径。
这一句从launch传入的私有参数port读取路径，未传参数则使用/dev/learm。

修改前备份保留在小车：

```text
/home/firefly/car_ros_book/arm_view_ws/src/book_arm_viewer/src/arm_serial_driver.cpp.before_codex_20261022T023232Z
```

已在小车执行source /opt/ros/noetic/setup.bash后运行catkin_make -j2，结果为：

```text
[100%] Built target arm_serial_driver
BUILD_EXIT_CODE=0
```

也读取核对了arm_protocol.hpp、CMakeLists.txt、serial_driver.launch和ServoMove.msg；
这些文件本次未修改。没有启动串口驱动或发送运动命令，实物响应尚未验证。
后续从第19节的source devel/setup.bash及启动部分继续，无需再手动修复上述四处。

## 26. 实物验证结果和下一课入口（2026-10-22）

你已经执行了：

```bash
rostopic pub -1 /book_arm/servo_target book_arm_viewer/ServoMove \
  '{id: 1, position: 1500, duration_ms: 1000}'
```

实际结果：控制板响应，ID=1对应夹爪，与旧软件映射一致。

这里要区分两个动作：`arm_serial_driver`构造函数只负责打开串口；上面的ROS命令只发送一帧
ID=1的单舵机运动报文。它没有发送“六舵机初始化”命令，也没有让程序读取当前位置。
你看到的初始动作可能来自控制板上电/串口打开后的状态变化，也可能是夹爪从原位置移动到
1500；本程序没有把它称为初始化流程。

当前已确认的配置记录为：

| 控制板ID | 实物关节 | 状态 |
|---|---|---|
| 1 | 夹爪 | 已用实物确认；1500是本次发送的位置值 |
| 2~6 | 旧代码有候选映射 | 尚未用实物确认 |

下一课的主题是“关节配置与角度转换”，目标是让上层使用角度，下层继续使用控制板位置值：

```text
角度命令（例如夹爪角度）
  → JointConfig：中心值、方向、比例、限制
  → position原始数值
  → ServoMove
  → arm_serial_driver
```

下一课会新增一个配置文件和一个普通C++转换函数，先只为已确认的ID=1建立配置；ID=2~6
先保留候选记录，不凭型号或照片编造映射。这样不会因为测试其他关节而把未确认的数值
当成正确角度。

## 27. 为什么终端发布一条消息就能控制夹爪

### 先有驱动在运行，后有终端发目标

你先执行serial_driver.launch，ROS启动编译出来的arm_serial_driver。
它的main执行`ArmSerialDriver node;`，调用构造函数打开/dev/learm并注册订阅：

```cpp
target_sub_ = nh_.subscribe(
  "/book_arm/servo_target", 1,
  &ArmSerialDriver::targetCallback, this);
```

意思是：收到这个话题的消息后，在当前对象this上调用targetCallback。
此处只注册规则，不立即调用回调。main里的ros::spin()负责持续处理收到的回调。

然后你在另一个SSH终端执行：

```bash
rostopic pub -1 /book_arm/servo_target book_arm_viewer/ServoMove \
  '{id: 1, position: 1500, duration_ms: 1000}'
```

rostopic是现成的ROS命令行工具，此处临时充当发布节点。pub表示发布，-1表示发一条；
/book_arm/servo_target是话题名；book_arm_viewer/ServoMove是消息类型；最后是字段值。
命令不是直接从终端调用C++成员函数；ROS通信把消息传给驱动，spin处理消息回调。
ROS Master帮助节点发现彼此，消息由发布者和订阅者建立连接传送。

ServoMove的格式来自小车包下msg/ServoMove.msg：

```text
uint8 id
uint16 position
uint16 duration_ms
```

收到消息后，回调参数msg里对应有三个字段：msg->id为1，msg->position为1500，
msg->duration_ms为1000。ConstPtr是只读消息共享指针，箭头用于访问所指对象的成员。

### 回调里的两步：算报文、写串口

小车src/arm_serial_driver.cpp中的targetCallback执行：

```cpp
packet = buildSingleServoPacket(
  msg->id, msg->position, msg->duration_ms);
```

相当于调用buildSingleServoPacket(1, 1500, 1000)。该函数定义于src/arm_protocol.hpp，
检查范围后按控制板协议生成10字节数组：

```text
55 55 | 08 | 03 | 01 | E8 03 | 01 | DC 05
帧头    长度 命令 数量  时间     ID   位置
```

时间1000=0x03E8，低字节先发，所以是E8 03；位置1500=0x05DC，所以是DC 05。
数量01表示这次控制一个舵机，后面的ID01表示控制编号1；二者含义不同。
这个函数只生成数据，本身不会动机械臂。

随后回调执行：

```cpp
const std::size_t written = serial_port_.write(packet);
```

serial_port_是构造函数中已配置并打开的同一个串口对象。
write把报文通过/dev/learm、USB转串口发给控制板。控制板固件解析命令，驱动ID1通道；
你已经实物确认它对应夹爪。因此程序中不需要出现“夹爪”文字，编号对应关系在设备侧。
底层舵机驱动信号由板上固件处理，ROS代码并不直接产生舵机PWM。

### 文件职责速查

以下文件位于小车/home/firefly/car_ros_book/arm_view_ws/src/book_arm_viewer/：

| 文件 | 负责什么 |
|---|---|
| launch/serial_driver.launch | 启动可执行程序并传port、baud参数 |
| src/arm_serial_driver.cpp | main、构造函数、订阅回调、串口write |
| msg/ServoMove.msg | 定义ROS消息字段 |
| src/arm_protocol.hpp | buildSingleServoPacket，把字段编码成控制板报文 |
| CMakeLists.txt | 生成消息头、编译并链接可执行程序 |

驱动没启动，消息不会触发这个回调；串口write缺失，消息即使到达也不会产生实物动作；
控制板协议不匹配，串口写入成功也不代表板子会执行。RViz没有参与这条控制链路。
