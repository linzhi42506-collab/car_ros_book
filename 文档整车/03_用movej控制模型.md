# 第二课：理解环境设置，用程序代替滑块

第一课保存的 saved.rviz 已在小车上检查：Fixed Frame 是 base_link，模型和 TF 启用。
OK 是状态提示，不是固定坐标系名称。base_link 中间有下划线。

## 第一课的启动命令做了什么

```bash
source /opt/ros/noetic/setup.bash
```

让这个终端能找到 ROS1 Noetic 的命令、Python 库和软件包。

```bash
export ROS_PACKAGE_PATH=/home/firefly/car_ros_book/arm_view_ws/src:/opt/ros/noetic/share
```

告诉 ROS 先去我们自己的 src 查找包，再去系统 ROS 目录查找包。

```bash
unset ROS_HOSTNAME
export ROS_IP=127.0.0.1
export ROS_MASTER_URI=http://127.0.0.1:11331
```

清除旧主机名设置，用本机地址启动独立模型实验。11331 是本课的 ROS Master 端口，
不是 SSH/VNC 端口。这些变量只设置当前终端，不会永久修改网络。

```bash
roslaunch book_arm_viewer view.launch load_config:=false
```

启动滑块、TF 和空白 RViz。false 表示不加载预设的显示配置，供你亲手添加显示项。
后续使用自己保存的 saved.rviz，就不需要再重复添加 RobotModel。

注意命令里的网址是普通文本，不能写成 Markdown 的 [网址](网址)。
view.launch 的句点前也不能加反斜杠，roslaunch 必须单独一行。

## 本课的调用链

```text
自己写的 arm.movej([角度1, ..., 角度5], duration=4)
    -> 角度转弧度，并生成中间关节值
    -> 发布 /joint_states
    -> robot_state_publisher 发布 TF
    -> RViz 中的模型转动
```

这次实现的是我们自己定义的模型专用 movej，不是设备自带函数，也不能控制实物。
这是运动学显示，没有模拟重力、负载或真实舵机动态。

## 1. 停止旧滑块查看器

在 VNC 小车桌面，找到第一课运行 roslaunch 的终端，按 Ctrl+C。
等 RViz 和滑块窗口关闭。模型不能同时由滑块和本课程序争着控制。

## 2. 在 VNC 终端启动程序模式

```bash
source /opt/ros/noetic/setup.bash
export ROS_PACKAGE_PATH=/home/firefly/car_ros_book/arm_view_ws/src:/opt/ros/noetic/share
unset ROS_HOSTNAME
export ROS_IP=127.0.0.1
export ROS_MASTER_URI=http://127.0.0.1:11331
roslaunch book_arm_viewer view.launch use_gui:=false rviz_config:=/home/firefly/car_ros_book/arm_view_ws/src/book_arm_viewer/rviz/saved.rviz
```

use_gui:=false 表示用 sim_movej.py 代替滑块。只要不额外加 load_config:=false，
RViz 就会加载 rviz_config 指定的文件。

预期：模型先在零位保持 3 秒，底座用 4 秒转到 20 度，停 2 秒，再用 4 秒回到零度。
RViz 如果打开较慢，可能只能看到后半段；直接在终端确认 movej 日志，待窗口打开后
Ctrl+C 重启一次即可完整观察。结束后程序持续发布当前姿态，不会自动退出。

## 3. 找到自己真正调用的函数

电脑本地副本：

```text
/home/robo/car_ros_book/arm_view_ws/src/book_arm_viewer/scripts/sim_movej.py
```

小车运行副本：

```text
/home/firefly/car_ros_book/arm_view_ws/src/book_arm_viewer/scripts/sim_movej.py
```

在小车 VNC 终端先 Ctrl+C，再打开：

```bash
nano /home/firefly/car_ros_book/arm_view_ws/src/book_arm_viewer/scripts/sim_movej.py
```

按 Ctrl+W，输入 arm.movej，回车，找到 main() 中这行：

```python
arm.movej([20, 0, 0, 0, 0], duration=4.0)
```

五个数字依次是：底座、肩、肘、腕部俯仰、腕部旋转，单位是度。
duration=4.0 表示整段模型运动持续 4 秒，不是速度为 4 度/秒。
夹爪本课不控制。

## 4. 自己修改一个数

把上面第一行改成：

```python
arm.movej([10, 0, 0, 0, 0], duration=6.0)
```

保留后面的回零命令不变。
在 nano 按 Ctrl+O 保存、回车确认文件名、Ctrl+X 退出。
用第 2 步最后那条 roslaunch 命令重新启动。

现在应该用 6 秒转到 10 度。此实验能验证你理解“目标角度”和“运动时间”的区别。
本例只做线性插值，不具备工业 movej 的加速度规划和真实运动闭环。

## 5. 再观察肩关节

重复停止、编辑、保存，把第一条改成：

```python
arm.movej([0, 10, 0, 0, 0], duration=6.0)
```

重启后应变成肩关节转动。这仍然只控制模型。

## 6. 读函数内部三行核心代码

```python
targets = [math.radians(value) for value in degrees]
```

将你输入的度转换成 ROS JointState 使用的弧度。

```python
self.positions[name] = begin + fraction * (end - begin)
```

按时间比例生成起点与终点之间的中间角度，避免模型一下跳过去。

```python
self.publisher.publish(msg)
```

发布关节状态，驱动 TF 和模型显示。这里没有 ser.write，也没有 /learm/ctr。

完成本课后，我们再写独立的串口报文生成层，先打印字节验证，之后才接实物。
