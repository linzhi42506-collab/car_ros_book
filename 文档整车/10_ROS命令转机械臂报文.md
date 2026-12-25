# 第10课：ROS 消息 → 控制板报文（只打印）

本课工程代码由你手敲或复制。只创建学习文档，没有替你修改工程源码，也没有同步小车。
这次不用 RViz，不启动串口驱动。目标是学会将 ROS 接口与普通 C++ 协议函数连接。

## 1. 本课链路和文件清单

```text
终端 rostopic pub
  → /book_arm/raw_target（ServoTarget 消息）
  → packet_preview_node 的回调
  → buildSixServoPacket()
  → 终端打印十六进制数据
```

本课 raw_target 中的值是控制板位置数值，不是度、弧度或物体坐标。
数组按控制板编号1~6排序：旧代码映射中编号1为夹爪、编号6为底座，实物仍需核对。
不要将 raw_target 和模型 /book_arm/target 混用。

以下均在小车目录：

```text
/home/firefly/car_ros_book/arm_view_ws/src/book_arm_viewer/
```

| 文件 | 你要做什么 | 为什么 |
|---|---|---|
| src/arm_protocol.hpp | 新增，放报文生成函数 | 旧演示和新节点共享同一份协议代码 |
| src/arm_packet_demo.cpp | 加 include，移除原函数定义 | 避免同一函数重复定义 |
| msg/ServoTarget.msg | 新增 | 定义ROS接收的数据格式 |
| src/packet_preview_node.cpp | 新增 | 接收消息并调用协议函数 |
| CMakeLists.txt | 修改 | 生成新消息、编译新节点 |

package.xml 已有 message_generation、message_runtime、roscpp，无需新增依赖。
不改 ArmTarget.msg、arm_command_node.cpp、URDF、RViz 或 view.launch。

## 2. 打开小车终端并备份

SSH 或 VNC 小车终端均可（firefly@firefly）。本课不需要图形窗口。

```bash
cd /home/firefly/car_ros_book/arm_view_ws/src/book_arm_viewer
cp -n CMakeLists.txt CMakeLists.txt.before_lesson10
cp -n src/arm_packet_demo.cpp src/arm_packet_demo.cpp.before_lesson10
mkdir -p msg
```

每次 nano 编辑：Ctrl+O → 回车保存，Ctrl+X 退出。
VNC 中通常可以用 Ctrl+Shift+V 粘贴；SSH 终端也通常使用 Ctrl+Shift+V。

## 3. 新建协议头文件

```bash
nano src/arm_protocol.hpp
```

粘贴完整代码：

```cpp
#pragma once
#include <array>
#include <cstdint>
#include <stdexcept>
#include <vector>

inline std::vector<std::uint8_t> buildSixServoPacket(
  const std::array<int, 6> &positions, int duration_ms)
{
  if (duration_ms < 1 || duration_ms > 65535) {
    throw std::invalid_argument("时间字段须为 1~65535");
  }
  for (int position : positions) {
    if (position < 500 || position > 2500) {
      throw std::invalid_argument("本例位置数值须在 500~2500");
    }
  }

  std::vector<std::uint8_t> packet;
  packet.push_back(0x55);
  packet.push_back(0x55);
  packet.push_back(0x17);
  packet.push_back(0x03);
  packet.push_back(0x06);
  packet.push_back(static_cast<std::uint8_t>(duration_ms & 0xFF));
  packet.push_back(static_cast<std::uint8_t>((duration_ms >> 8) & 0xFF));
  for (std::size_t i = 0; i < positions.size(); ++i) {
    packet.push_back(static_cast<std::uint8_t>(i + 1));
    packet.push_back(static_cast<std::uint8_t>(positions[i] & 0xFF));
    packet.push_back(static_cast<std::uint8_t>((positions[i] >> 8) & 0xFF));
  }
  return packet;
}
```

这就是上一课的报文函数，换到头文件供两个程序使用。
`#pragma once` 避免同一个编译单元重复包含这个头；`inline` 使头文件中的函数定义
能供不同编译单元使用，不是强制编译器优化。
暂时把头文件放同一个 src 目录，使用带双引号的 include 就能找到，不必加新路径。

500~2500是旧程序的编码范围，不是经过验证的安全行程。不能认定500对应机械臂0度，
也不能把1500认定为安全归零位置。控制板型号、位置单位和协议仍需接实物前核对。

## 4. 修改上一课的演示文件

```bash
nano src/arm_packet_demo.cpp
```

在 include 区域新增：

```cpp
#include "arm_protocol.hpp"
```

删除原来的整个 `buildSixServoPacket(...)` 函数定义，从它的返回类型行开始，
到这个函数自身最后一个 `}` 为止。保留 `int main()` 和其它 include。

理由：函数现在由头文件提供；保留旧定义会报 redefinition（重复定义）。
`.hpp` 不单独添加到 add_executable，也不把另一个带 main() 的 CPP include 进来。

## 5. 新建 ROS 消息

```bash
nano msg/ServoTarget.msg
```

粘贴以下内容（这里是.msg消息语法，不是C++）：

```text
# 六个数按控制板编号1~6排列；不是角度。
uint16[6] positions
# 时间字段，沿用旧程序的毫秒解释，实物接入前核对协议。
uint16 duration_ms
```

`uint16[6]` 是固定六项，每项范围0~65535。消息类型允许的数值范围不等于协议
函数允许的范围；回调中仍会检查500~2500以及时间大于0。

编译时 ROS 会从这份文本生成 `book_arm_viewer/ServoTarget.h`，不要手写这个生成的头。

## 6. 新建 ROS 接收节点

```bash
nano src/packet_preview_node.cpp
```

粘贴完整代码：

```cpp
#include <array>
#include <cstdint>
#include <exception>
#include <iomanip>
#include <sstream>

#include <ros/ros.h>
#include <book_arm_viewer/ServoTarget.h>
#include "arm_protocol.hpp"

class PacketPreviewNode
{
public:
  PacketPreviewNode()
  {
    subscriber_ = nh_.subscribe(
      "/book_arm/raw_target", 10,
      &PacketPreviewNode::targetCallback, this);
    ROS_INFO("只打印报文，等待 /book_arm/raw_target；未连接串口");
  }

private:
  void targetCallback(const book_arm_viewer::ServoTargetConstPtr &msg)
  {
    std::array<int, 6> positions{};
    for (std::size_t i = 0; i < positions.size(); ++i) {
      positions[i] = msg->positions[i];
    }

    try {
      const std::vector<std::uint8_t> packet =
        buildSixServoPacket(positions, msg->duration_ms);

      std::ostringstream output;
      output << std::uppercase << std::hex << std::setfill('0');
      for (std::uint8_t byte : packet) {
        output << std::setw(2) << static_cast<unsigned int>(byte) << ' ';
      }
      ROS_INFO_STREAM("仅预览，" << packet.size() << " 字节：" << output.str());
    } catch (const std::exception &error) {
      ROS_WARN("拒绝命令：%s", error.what());
    }
  }

  ros::NodeHandle nh_;
  ros::Subscriber subscriber_;
};

int main(int argc, char **argv)
{
  ros::init(argc, argv, "packet_preview_node");
  PacketPreviewNode node;
  ros::spin();
  return 0;
}
```

这次节点只有订阅器，没有发布器。处理结果是打印报文。
`this` 指向 node 对象，ROS对这个对象调用 targetCallback；msg 是收到的消息指针。
`positions` 是临时的C++数组，`packet` 是函数返回的字节数组。
`ostringstream` 把字节排成一行可读字符串供日志显示，不是在发送串口数据。
输入非法时catch记录警告并返回，节点继续接收下一条消息，不会因参数错误直接退出。

## 7. 修改 CMakeLists.txt

```bash
nano CMakeLists.txt
```

找到原来这一行：

```cmake
add_message_files(FILES ArmTarget.msg)
```

替换为下面一行，不要再保留旧的同一行：

```cmake
add_message_files(FILES ArmTarget.msg ServoTarget.msg)
```

已有的 find_package、generate_messages、catkin_package 和其它目标都保留。
在其它 add_executable 编译目标之后，新增下面四行（只添加一次）：

```cmake
add_executable(packet_preview_node src/packet_preview_node.cpp)
target_compile_features(packet_preview_node PRIVATE cxx_std_11)
target_link_libraries(packet_preview_node ${catkin_LIBRARIES})
add_dependencies(packet_preview_node ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})
```

四行分别表示：编译目标、C++11、链接ROS库、等待消息头生成后再编译节点。
最后一行很关键，否则并行编译时可能在ServoTarget.h生成前就开始编译CPP。

最后在已有的 `install(TARGETS ...)` 目标列表里追加 `packet_preview_node`。如果你的
上一课文件与当前参考一致，修改后这行是：

```cmake
install(TARGETS sim_movej arm_command_node arm_packet_demo packet_preview_node RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
```

普通catkin_make不执行安装，这条是为了以后catkin_make install也能找到程序。

## 8. 编译和检查消息

```bash
source /opt/ros/noetic/setup.bash
cd /home/firefly/car_ros_book/arm_view_ws
catkin_make -j2
source devel/setup.bash
rosmsg show book_arm_viewer/ServoTarget
```

应该看到：

```text
uint16[6] positions
uint16 duration_ms
```

编译出现error时先停下，不继续运行旧二进制。
ServoTarget.h找不到：检查msg路径、add_message_files、generate_messages及add_dependencies。
buildSixServoPacket重复定义：第4步没有删除旧函数，或在节点里又抄了一份实现。

## 9. 运行：共用三个小车终端

三个终端均在小车，可以SSH，也可以VNC。每个终端先执行同一组环境配置：

```bash
source /opt/ros/noetic/setup.bash
source /home/firefly/car_ros_book/arm_view_ws/devel/setup.bash
unset ROS_HOSTNAME
export ROS_IP=127.0.0.1
export ROS_MASTER_URI=http://127.0.0.1:11331
```

终端A：

```bash
roscore -p 11331
```

如果这个端口上已有上一课的ROS Master，则共用它，不重复启动roscore。

终端B：

```bash
rosrun book_arm_viewer packet_preview_node
```

保持A和B运行，在终端C：

```bash
rostopic info /book_arm/raw_target
rostopic pub --once /book_arm/raw_target book_arm_viewer/ServoTarget "{positions: [1500, 1500, 1500, 1500, 1500, 1500], duration_ms: 2000}"
```

终端B应打印：

```text
仅预览，25 字节：55 55 17 03 06 D0 07 01 DC 05 02 DC 05 03 DC 05 04 DC 05 05 DC 05 06 DC 05
```

不用RViz，不用新建launch文件，不运行learm.launch。本课节点不发布/learm/ctr。

## 10. 验证错误处理

终端C先发一个时间为0的目标：

```bash
rostopic pub --once /book_arm/raw_target book_arm_viewer/ServoTarget "{positions: [1500, 1500, 1500, 1500, 1500, 1500], duration_ms: 0}"
```

终端B应提示拒绝命令。然后再发第9步的合法消息，应该还能打印25字节。
说明输入错误被回调处理，节点仍然运行。

也可以让第6个位置数值变为1600，观察最后两个位置字节变成40 06，
因为1600 = 0x0640。这只是编码观察，不是底座真的转到某个角度。

## 11. 下一步的实物准备

这一课完成后，不再增加同类打印练习。下一步核对真实控制板型号、连接和协议，
确认单路控制格式、实际舵机编号/方向、位置范围和停止办法，再做单关节小动作。
仅有500~2500数值范围不足以决定机械臂实物能安全移动到哪里。

保留模型与真实驱动的边界：模型状态来自插值，实物状态不能伪装成编码或发送成功。

## 12. 本课排错：头文件开头两个拼写错误

编译日志：

```text
invalid preprocessing directive #pragm; did you mean #pragma?
fatal error: stdxcept: 没有那个文件或目录
```

在小车终端执行：

```bash
nano /home/firefly/car_ros_book/arm_view_ws/src/book_arm_viewer/src/arm_protocol.hpp
```

文件开头应准确写成：

```cpp
#pragma once
#include <array>
#include <cstdint>
#include <stdexcept>
#include <vector>
```

第1行的 pragma 末尾有字母 a；第4行是 stdexcept，完整拼写为 s t d e x c e p t。
不要把聊天或文档显示出来的反斜杠写入代码。
Ctrl+O、回车保存，Ctrl+X退出，随后：

```bash
source /opt/ros/noetic/setup.bash
cd /home/firefly/car_ros_book/arm_view_ws
catkin_make -j2
```

只有编译成功后再执行：

```bash
source devel/setup.bash
```

本次错误发生在CPP编译，消息生成任务仍可能完成，因此rosmsg show能显示ServoTarget，
不代表arm_packet_demo和packet_preview_node已编译成功。看到Built target packet_preview_node
以及整个catkin_make正常结束，才继续第9步。

不用删build或devel，不用重新安装依赖，也不用修改CMakeLists.txt。
如果出现后续error，从第一条新的error开始检查，不必重复修复已经解决的拼写错误。
