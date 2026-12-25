# 第21课：视觉目标驱动MoveIt抓取

本课代码已直接同步到小车，路径仍是 `/home/firefly/car_ros_book/arm_view_ws/src/book_arm_viewer`。你不用重新抄写。先按本文启动并查看规划，再调用执行服务。

本课将“相机点坐标”接成“抓取动作序列”。导航基础配置同时准备，见《22_导航接入与运行流程.md》；导航到站后自动触发抓取的任务协调器尚未接入。

## 1. 本次读到了什么、当前到哪里

小车已保存第20课真实标定：19组样本，标记外黑框38.5毫米，训练位置RMS约9.28毫米、旋转RMS约2.62度。文件位于：

`/home/firefly/car_ros_book/arm_view_ws/src/book_arm_viewer/config/camera_extrinsics20.yaml`

这些是拟合一致性数值，不等同实物绝对抓取精度。你原有的TCP、标定数据、舵机映射保持不变。

| 环节 | 当前进度 |
| --- | --- |
| 串口与MoveIt真实轨迹桥 | 前面已接入，继续复用 |
| TCP、D415、固定相机外参 | 已有配置及真实标定文件 |
| 视觉目标三维定位 | 本课新增颜色目标节点，也允许接入已有三维目标话题 |
| 接近、下降、夹爪、抬升 | 本课写入代码，实物抓取效果由现场验证 |
| 地图与导航 | 已有旧地图，本次补齐导航启动与参数，仍需现场定位和行驶 |
| 导航到站自动抓取 | 后续任务协调器完成，不把两个功能启动就算成自动联动 |

## 2. 先看运行框架

```text
相机 RGB + 对齐深度 + 内参
        ↓ color_target_node
颜色区域 → 目标像素/深度 → 相机三维点 → 标定TF
        ↓
/book_vision/target_base（base_link中的PointStamped）
        ↓ visual_pick_node只保存最新目标，不在图像回调中运动
你调用 /book_pick/plan
        ↓
锁定目标 → 五轴朝下逆解 → MoveIt到上方 → 直线下降 → 反向抬升
        ↓ 三段都可行才缓存并显示
你调用 /book_pick/execute
        ↓
打开夹爪 → 到上方 → 下降 → 闭夹爪 → 抬升
        ↓
第18课FollowJointTrajectory桥 → 原串口协议 → 舵机板
```

识别、规划、执行按职责分开：图像持续更新，但规划和执行是一次任务。开始执行后使用锁定的目标，不能让运动中的夹爪不断追逐有噪声的图像点。

## 3. 写入了哪些文件

以下均相对小车包目录 `/home/firefly/car_ros_book/arm_view_ws/src/book_arm_viewer`：

| 文件 | 职责 |
| --- | --- |
| src/color_target_node.cpp | HSV颜色区域、深度中值、反投影和TF转换 |
| src/directional_ik.hpp | 基于模型Jacobian的五约束数值逆解 |
| src/visual_pick_node.cpp | 保存目标、三段规划、时间参数化、夹爪与执行顺序 |
| src/nav_goal_client.cpp | 下一课导航使用的MoveBase Action客户端 |
| config/vision21.yaml | 颜色和有效深度参数 |
| config/pick21.yaml | 抓取高度偏移、接近距离、速度和目标话题 |
| launch/book_visual_pick21.launch | 启动目标检测和抓取节点，复用已有相机/机械臂/外参 |
| rviz/visual_pick21.rviz | 抓取图像、目标、机器人和轨迹预览 |
| config/navigation/、launch/book_navigation.launch | 导航基础配置，另文说明 |

CMake已增加三个可执行程序，新增依赖为moveit_core、nav_msgs、move_base_msgs；运行依赖包含move_base、amcl、map_server、dwa_local_planner、navfn、fyrobot。没有新增自定义msg/srv。

整包修改前备份位于：

`/home/firefly/car_ros_book/lesson21_before_20261028_222125/book_arm_viewer_before.tar.gz`

## 4. 环境统一：这次全部用11311

本轮检查到你运行的ROS Master是11311。后续机械臂、视觉和底盘导航使用同一个Master。

每个小车SSH或VNC终端先执行：

```bash
source /home/firefly/car_ros_book/book_robot_env.bash
```

该脚本同时加载本课工程、RealSense和原厂底盘工作空间，设置：

```text
ROS_MASTER_URI=http://127.0.0.1:11311
ROS_IP=127.0.0.1
```

本课ROS节点都在小车上运行，VNC只负责显示。不要同时source旧lesson20_env.bash把终端切回11331。若旧节点仍在11331，先在其原终端Ctrl+C结束，然后使用新环境重启；不要启动两套机械臂桥或相机。

## 5. 准备目标

本课提供默认“红色目标”入口，不要求训练模型。选择一个夹爪能夹住、表面有明显饱和红色、深度相机能测到的物体，背景尽量不要有更大的红色区域。算法选最大的红色轮廓；它不理解物体类别，也没有多目标ID跟踪。

用于第20课标定的腕部标记板可以拆下。只要相机和机械臂基座的相对安装没变，拆下标记板不会使相机外参失效。

如果你已使用其他识别程序，它应发布base_link中的新鲜geometry_msgs/PointStamped。本课通过target_topic接入即可，不要求替换你的识别算法。

## 6. 启动顺序：每个终端先source第4节脚本

### 终端A：原有机械臂与MoveIt

```bash
roslaunch book_arm_viewer book_moveit_tcp.launch dry_run:=false tcp_measured:=true
```

### 终端B：初始化，再开相机

```bash
rosservice call /book_arm/initialize '{}'
roslaunch book_arm_viewer book_d415.launch
```

初始化沿用前课逻辑，会使机械臂到初始化位置。已有相同节点则复用，不再开第二份。

### 终端C：保存的相机外参

```bash
roslaunch book_arm_viewer book_camera_base20.launch
```

它还提供前课像素点的转换，但本课颜色节点直接使用这条TF转换自己的目标，不需要再运行camera_pixel_point。

### 终端D：视觉与抓取节点

```bash
roslaunch book_arm_viewer book_visual_pick21.launch allow_execution:=true
```

启动只建立接口，不会立即运动；调用execute服务才执行。若只研究规划，可以不写allow_execution:=true，默认不执行。

已有其他三维检测话题时，改成：

```bash
roslaunch book_arm_viewer book_visual_pick21.launch \
  start_detector:=false target_topic:=/你的三维目标话题 allow_execution:=true
```

上面的中文话题名是需替换的说明，不是可照抄的真实话题。

也可以临时接前课固定像素点（它不是物体自动检测）：

```bash
roslaunch book_arm_viewer book_visual_pick21.launch \
  start_detector:=false target_topic:=/book_camera/point_base allow_execution:=true
```

此时要另开前课camera_pixel_point，并把物体放到选定像素下。

### 小车VNC终端E：RViz

```bash
LIBGL_ALWAYS_SOFTWARE=1 rosrun rviz rviz -d /home/firefly/car_ros_book/arm_view_ws/src/book_arm_viewer/rviz/visual_pick21.rviz
```

图像里应看到绿色轮廓和目标点，3D窗口中的绿色点在base_link下。轨迹在调用plan成功后才出现。

半透明机器人循环动画是规划预览，不是实物运动；Actual Estimated Robot显示的是桥发布的估计状态。

## 7. 规划与执行一次抓取

另开已source环境的终端F，先看目标：

```bash
timeout 5s rostopic echo -n 1 /book_vision/target_base
```

应输出frame_id: base_link。物体位置改变时，目标也应改变。没输出时先处理颜色、深度或TF，不直接调用抓取。

放好物体后：

```bash
rosservice call /book_pick/plan '{}'
```

success为true表示三段轨迹都规划完，没有发送运动命令。RViz可预览到达上方、下降和抬升。规划失败会说明是没有新目标、没有初始化状态、逆解不可达、碰撞还是下降轨迹不连续。

确认目标和路径对应现场，再执行：

```bash
rosservice call /book_pick/execute '{}'
```

动作顺序是打开夹爪、到上方、下降、闭夹爪、反向抬升。看状态：

```bash
rostopic echo /book_pick/status
```

动作后停在抬升位置，保持夹爪状态；本课没有自动放置点。需要放开时仍使用已有接口：

```bash
rosservice call /book_arm/gripper 'data: false'
```

执行成功只说明命令序列完成；舵机状态仍是估计，没有夹持力/物体在手反馈，不能自动宣称一定抓住。

## 8. 两个你需要理解的现场参数

### 8.1 看到的是表面，不是物体中心

`config/pick21.yaml`中：

```yaml
approach_height_m: 0.06
surface_to_tcp_z_m: 0.0
```

目标深度对应相机看到的物体表面。夹爪中心需要比该表面低多少，取决于物体厚度和你定义的TCP。默认偏移0表示先把TCP目标放在测得表面高度；不能保证适合每件物体。

例如实测夹持中心应低于测得表面10mm，可改：

```yaml
surface_to_tcp_z_m: -0.01
```

这不是重新改TCP，更不是修改相机标定；这是“这个物体的抓取位置相对其表面在哪里”。修改文件后重启终端D，重新plan。

### 8.2 颜色参数与识别范围

`config/vision21.yaml`默认红色跨越Hue零点：170～179或0～10。OpenCV Hue范围为0～179。

```yaml
hue_low: 170
hue_high: 10
saturation_min: 100
value_min: 60
min_area_px: 150.0
```

如果目标是绿色，可以从hue_low=35、hue_high=85开始结合现场光线调整；调整后重启终端D。黑白标记不会被当成高饱和红色物体。

## 9. 为什么五轴需要“位置+工具轴”，而不是随便填六维姿态

你的机械臂是5个主动关节加夹爪，无法独立控制任意位置3维和任意朝向3维。前课KDL配置是position_only_ik，它可能找到点位置，却没有保证夹爪朝下。

本课使用5个约束：TCP位置3个，TCP局部+Z轴指向base_link的-Z方向2个；绕TCP自身轴的角度不约束。这个方向选择对应你当前TCP沿sixth的正Z偏移。

directional_ik.hpp基于MoveIt模型提供的正运动学和Jacobian做小步数值修正：

```text
给一个关节初值
 → 计算TCP位置与+Z方向
 → 算与目标的差
 → Jacobian把任务空间误差换成关节修正
 → 限制单次修正、关节范围
 → 重复直到位置与轴向误差足够小
```

使用阻尼最小二乘，忽略绕工具轴的自由旋转。它不是替换MoveIt整体规划：MoveIt仍规划到上方并做碰撞判断，下降段逐点检查模型、关节连续性与场景碰撞，最后使用MoveIt的时间参数化生成可执行轨迹。

已知模型不包含的桌面、透明障碍不会自动进入规划场景。本课还没接D415点云OctoMap，不能把自碰撞检查等同于完整环境避障。接入桌面尺寸/点云是后续可明确增加的一项。

## 10. 从main理解C++执行顺序

### 10.1 ColorTarget

```text
main→ros::init→构造ColorTarget→ros::spin
构造函数：读参数，建立3路同步订阅、目标与调试图像发布
有一组同时间戳图像/深度/内参→callback
  检查数据→HSV→轮廓→轮廓内部有效深度中值
  →反投影→TF→发布PointStamped
```

中值和轮廓内部采样用于减少边缘背景深度干扰。颜色、深度、内参使用近似时间同步，三路时间戳间隔最多40毫秒，兼容D415不同流的小时间差；相机仍按前课enable_sync、align_depth运行，不把不同时期的任意图片拼在一起。

### 10.2 VisualPick

```text
main→ros::init→AsyncSpinner(3)→构造VisualPick→等待关闭
targetCallback：只更新最新目标
plan服务：snapshot→场景→逆解→3段规划→缓存与预览
execute服务：核对缓存/起点/目标→夹爪和3段运动→状态
```

这里使用多个回调线程，是因为规划/执行等待MoveIt结果时，仍需要接收状态。data_mutex_只保护“最新目标、状态和里程计”，operation_mutex_防止同时进行两个规划或执行任务。类成员保存跨回调数据，局部变量保存本次计算。

`std::unique_lock`与`try_to_lock`表示正在处理一个任务时立即返回busy，不让第二次服务调用悄悄排队产生重复抓取。

规划后的目标不会无限有效：120秒后失效；目标变动超过2cm或机械臂起点改变也要求重新规划。执行开始后锁定目标，不再用新图像改变中途路径。

轨迹时间还按原桥的串口调度间隔拉伸，并同步缩放速度/加速度；避免几毫秒一个轨迹点造成串口桥拒绝。没有改写你的串口协议。

## 11. 与导航怎么衔接

本次已经准备导航启动和配置，但没有把“导航完成”直接写成“自动抓取”。下一步按导航文档确认地图匹配、AMCL定位与实际行驶后，再加一个任务协调器：

```text
发MoveBase目标→等待成功→确认底盘停稳
→等待有效物体目标→抓取plan→抓取execute→汇报任务结果
```

导航共同运行时，把抓取launch加上require_odom:=true，让抓取前检查新鲜里程计且底盘停止。导航行驶期间机械臂应保持收拢姿态，使代价地图footprint与实际外形匹配。

## 12. 完成标准与验证记录

本课现场完成标准是：看到正确目标、三段规划成功、实物完成一次夹取和抬升，并记录物体尺寸及surface_to_tcp_z_m。只看到绿色轮廓不等于已经抓取完成。

本次实机编译和软件测试结果将记录在本文末尾；软件测试使用独立ROS Master和dry_run桥，不替代你的真实物体抓取验证。

2026-10-28部署验证：小车ROS1/OpenCV4.2下catkin_make -j2完整通过；实际模型上的3组五约束逆解与6cm下降成功、不可达目标被拒绝；合成红色图像与对齐深度（含10毫秒流时间差）产生了预期base_link目标；三段抓取规划成功，关闭执行时未产生机械臂Action目标；旧目标被拒绝。导航C++客户端在模拟Action服务器上正确发送map目标并处理成功状态。未执行真实抓取或移动底盘。

两个RViz配置已写入，YAML与插件类型已检查；本轮未在你的VNC窗口实际打开它们。
