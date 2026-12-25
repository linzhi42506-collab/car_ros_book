# 第06篇：沿抓取主线理解 ROS C++ 框架

第05篇变量和函数封装练习跳过，不作为后续前置要求。
本课重点是节点框架、类对象、消息指针和 auto；同课问题继续补充本文档。
本轮只讲解现有源码和下一步结构，没有修改、编译或运行新的控制节点。

## 1. 下一步工程目标

当前模型程序在 main() 中写死动作，启动后自动演示。
下一步改为：程序启动后保持，收到目标命令才移动模型。

```text
终端测试命令（后面换成规划或抓取任务节点）
    -> /book_arm/target
    -> 我们的 C++ 机械臂节点
    -> /joint_states
    -> robot_state_publisher
    -> /tf、/tf_static
    -> RViz
```

这是后续视觉抓取要用的结构。视觉先给出目标物的相机坐标，通过相机外参转换、
抓取姿态选择和逆运动学，才得到关节目标；不能把像素或物体 XYZ 直接当成关节角发送。
雷达负责导航和避障；靠近后停车，再完成相机定位和机械臂抓取。

注意：ROS 的 JointState 通常描述状态。我们下一步将单独定义命令接口的字段和单位，
不把“已经发送目标”伪装成实物实测位置。

## 2. ROS1 C++ 节点最小骨架

```cpp
#include <ros/ros.h>

int main(int argc, char **argv)
{
  ros::init(argc, argv, "example_node");
  ros::NodeHandle nh;

  // 在这里建立发布器、订阅器或定时器。

  ros::spin();
  return 0;
}
```

- ros::init：初始化 ROS，给本程序设置节点名。launch 也可以重设节点名。
- NodeHandle：创建话题、服务、定时器、访问参数的入口；不是 ROS Master 本身。
- advertise：创建发布器，建立“我会发哪种消息”的接口；不是立刻发送消息。
- subscribe：注册接收哪个话题、收到后调用哪个函数。
- publish：真正提交一条消息。
- spin：持续处理回调，直到节点关闭；它不是让电机旋转。

并不是所有 ROS 程序都必须写 class。先用普通函数也可以，类只是代码组织方式。

## 3. 对照你现有程序的发布器

```cpp
ros::NodeHandle nh_;
ros::Publisher publisher_;
```

上面声明两个成员对象；类型分别是 ros::NodeHandle 和 ros::Publisher。
变量名末尾的下划线只是项目风格，表示这是类的成员，不是 C++ 特殊语法。

```cpp
publisher_ = nh_.advertise<sensor_msgs::JointState>("/joint_states", 1);
```

可拆成四部分：

| 部分 | 意义 |
|---|---|
| nh_.advertise | 调用 nh_ 对象的成员函数 |
| <sensor_msgs::JointState> | 指定 ROS 消息类型，不是小于、大于比较 |
| "/joint_states" | 话题名字 |
| 1 | 本接口的发送队列容量，不是频率 |

```cpp
sensor_msgs::JointState msg;
msg.header.stamp = ros::Time::now();
publisher_.publish(msg);
```

msg 是消息对象，用点号访问字段。关节角存入 position，单位是弧度；name 中的名字
必须与 URDF 对应。话题负责传递这些消息，URDF 负责解释关节几何。

## 4. 为什么 main() 只有 SimArm arm;

```cpp
class SimArm
{
public:
  SimArm() { /* 构造函数 */ }
  void publish() { /* 发布模型状态 */ }
private:
  ros::NodeHandle nh_;
  ros::Publisher publisher_;
};
```

- SimArm 是我们自己定义的类型。
- `SimArm arm;` 创建一个对象，名字叫 arm。
- 创建时成员先初始化，然后执行 SimArm() 构造函数体，建立发布器等接口。
- public 中的成员可以在外部通过 arm.publish() 使用。
- private 中的成员主要由类内部使用，外部不能直接访问 arm.publisher_。
- 对象需要活着，相关接口才能继续有效；不能在临时函数里创建订阅器后立即销毁它。

当前 `SimArm arm;` 是局部对象，生命周期由作用域管理，不需要 new，也不需要 delete。
后续教程优先沿用这种写法。

## 5. auto、const、&：只解释你代码中的这一句

```cpp
for (const auto &item : positions_) {
  msg.name.push_back(item.first);
  msg.position.push_back(item.second);
}
```

positions_ 的类型是 `std::map<std::string, double>`，保存“关节名字 -> 角度”。
对每一项而言，实际元素类型是 `std::pair<const std::string, double>`。

- auto：编译器根据 map 元素推导具体类型；不是任意类型，也不会运行到一半变类型。
- const：通过 item 只读这一项。
- &：item 引用已有元素，避免复制。
- first：这项的关节名字。
- second：这项的角度。

这句也可以写成更长的显式类型，但没有必要为了学习而更改已工作的程序。
理解它在遍历名字与角度即可，不要求现在掌握整个 STL。

## 6. 从旧串口驱动看“消息指针”

你已经拿到的 learm_serial.cpp 中：

```cpp
void cmdCallback(const arm_msgs::ArmctrConstPtr &cmd_data)
{
  if (cmd_data->cmd == 3) {
    // 根据消息字段组装串口报文。
  }
}
```

ArmctrConstPtr 是 ROS1 生成的消息类型别名，其含义是：指向只读 Armctr 消息的共享指针。
它不是需要你手动 delete 的裸指针。ROS 的消息传递机制负责其生命周期管理。
外面的 const 引用是按引用接收这个指针，避免再复制一次共享指针。

对照看：

```cpp
arm_msgs::Armctr msg;            // 消息对象
msg.cmd = 3;                    // 对象用点号

// cmd_data 是回调收到的消息指针：
// cmd_data->cmd                // 通过指针访问消息字段，用箭头
// (*cmd_data).cmd              // 与上一行含义相同
```

`*cmd_data` 表示取得它所指向的消息对象。所以旧程序中：

```cpp
chatter_pub.publish(*cmd_data);
```

表示把收到的消息内容再次发布。这不是读取控制板，也不是读取真实舵机位置。

先掌握对象用 .、指针用 ->、* 取得所指对象；不必现在深入自定义内存管理。

## 7. 回调为什么会自动执行

旧驱动中：

```cpp
ros::Subscriber cmd_subscriber;
cmd_subscriber = n.subscribe("/learm/ctr", 1000, &cmdCallback);
ros::spin();
```

这里 `&cmdCallback` 中的 & 是取函数地址，不是前面引用参数的含义。
它告诉 ROS：“这个话题收到消息后，调用 cmdCallback。”

执行顺序是注册订阅 -> 等待消息 -> spin 处理接收事件 -> 执行回调。
subscribe 这一行本身不会立即执行 cmdCallback。

本项目新接口会先用于模型，不能直接拿上面的 /learm/ctr 示例发送实物命令。

## 8. 为什么你现在的节点用 spinOnce

```cpp
while (ros::ok()) {
  arm.publish();
  ros::spinOnce();
  ros::WallDuration(0.05).sleep();
}
```

- ros::ok 判断节点是否还应继续运行。
- spinOnce 处理当前待处理的回调，然后返回，程序继续下一行。
- sleep 控制循环节奏，避免持续占用 CPU。

spin 不会周期性返回，通常用于主要由回调或定时器驱动的节点。
spinOnce 则适合程序自己维护循环。两种都是有效框架。

## 9. 下一步实际改造方向

下一步把写死动作改为“接收目标后运动”的节点，分两层：

1. 订阅回调：检查目标、保存目标，迅速返回。
2. 定时更新：每个周期计算一个中间关节位置，发布模型状态。

不直接在消息回调里调用当前阻塞数秒的 movej()，否则单线程回调队列中的其它消息和
定时器可能长时间得不到处理。也不靠递归 spinOnce 来凑出运动控制结构。

需要持有 NodeHandle、Publisher、Subscriber、Timer 和当前目标，恰好能通过实际代码
学习类成员和绑定成员回调时的 this 指针，而不是做脱离项目的语法练习。

之后的主线顺序：模型命令接口 -> C++ 串口协议生成及核对 -> 实物单关节验证 ->
固定位置抓取 -> D415 深度定位/标定 -> 视觉抓取 -> 与雷达导航衔接。
每一步只补刚好用到的 C++ 和 ROS 知识。
