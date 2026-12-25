# Ubuntu 底盘驱动台架验收

2026 年 12 月 20 日。已部署到 firefly 的 fyrobot_ws，未启动实车。使用车端 catkin 的 flags.make 和 link.txt 单独编译。源码是 src/fyrobot/src/fy_serial_node.cpp，启动入口是 devel/lib/fyrobot/fy_base_node，保留了到 devel/.private/fyrobot/lib/fyrobot/fy_base_node 的符号链接。台架脚本会检查可执行文件哈希，若另行编译导致变化，请先确认新版本并重新做 PTY 验证。

## 准备

仅在车架牢固固定、四轮完全离地、人员和线缆远离运动部件、独立切断驱动电源的措施已验证时做运动实验。不要靠 SSH、Ctrl+C 或 PS2 遥控器紧急停车。准备期间隔离电机动力。先退出导航和其他串口程序，不要启动 bringup_all、自动定位、旧 bench.py 或其他 ROS master。STM32 上一轮 gap 后如果仍然锁停，先排除故障，在上位机驱动已退出、电机动力隔离、逻辑板有电时按底板 RESET 一次。复位后核实状态，避免带着旧任务重新启动。不要带电插拔信号线。

## 本机执行，每次一条

在 Ubuntu 电脑本机打开终端。三个命令都需要手动输入对应模式确认。脚本通过 SSH 临时启动独立回环 ROS master 和刚部署的驱动，速度话题重映射到 /bench/input。每次结束都退出这两个进程。不要同时开多个窗口执行。

```bash
cd ~/car_ros_book/base_link_diagnostics/ubuntu_guard_20261220
python3 driver_bench.py check
```

1. check 会发送零速。应出现 ARMED，约 1 秒内至少 30 帧，末段三个速度接近零，四轮不动。ARMED 只表示 Ubuntu 驱动允许命令，不能证明 STM32 已解锁。任一异常就停止。
2. 保持车架固定，确认有独立断电措施、人员远离车轮后，进行受控动力测试。执行 `python3 driver_bench.py stop`，输入 stop。前进指令 0.08 m/s 约 0.6 秒，随后主动发零。要求四轮先短暂转动，再全部停止，驱动保持 ARMED。没有转动或持续转动均不能继续。
3. 执行 `python3 driver_bench.py gap`，输入 gap。短暂转动后测试发布者停止发消息 1 秒，预期 Ubuntu 驱动出现 LOCKED: no fresh command，轮速回零、四轮均停。此项的 STOP LATCHED 是预期输出。若出现 no valid speed feedback 或其他原因，按故障排查。不要把这个测试当作拔线实验。
4. 立即切断异常运动的驱动电源。结束时确认四轮停稳，隔离动力。记录每项完整输出及实际四轮表现。当前没有验证带载停车距离、PWM 时序或物理链路故障。禁止仅凭本次台架结果恢复地面导航。

## 保护范围

收到至少 3 个有效速度反馈和零速指令后允许非零输入。速度指令队列长度 1。有效轮速反馈中断 180 ms 或上层速度消息中断 200 ms 后锁停，串口可写时持续尝试发零速。驱动进程内不自动解除；检查后重启驱动会重建状态。STM32 锁停独立于 Ubuntu。数据线断开、主机死机或写失败时仍要依靠底板保护与独立急停。上层如果持续重发同一个非零指令，Twist 消息本身无法说明它是否过时。串口断流根因仍未确认。

仅接受车上已核对的 FTDI ttyUSB0（ttyAMA0），115200。保留旧驱动对全局 linear_scale 的处理，不额外启用 launch 内的私有 1.25。实验限幅检查为各平移分量绝对值不超过 0.6 m/s、转速绝对值不超过 1.5 rad/s。台架测试仅用 0.08 m/s。状态话题为 /fy_base_node/guard_state。

## 证据与备份

- verification/test_report.txt 是虚拟串口故障注入结果。verification/*.sim 是台架脚本接模拟反馈的输出，并非实车数据。
- 车端原版保存在 /home/firefly/car_ros_book/backups/fy_base_node_before_guard_20261220_203927。本机副本在 original/。两个位置均含原版源码、可执行文件、编译参数、启动配置和 SHA256SUMS。
- 若需回退，先隔离动力、关闭全部相关进程并校验备份。将备份的 fy_serial_node.cpp 和 fy_base_node 分别恢复到上文的源文件路径和 binary_path 记录的真实目标，保留外层符号链接。旧版存在阻塞与命令积压问题，回退后也不宜直接恢复导航。
