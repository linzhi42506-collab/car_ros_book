# 完整速度链路的台架验收

在 Ubuntu 电脑终端运行。每次由本机通过 SSH 在车端创建独立回环 ROS Master，启动原有的 base_velocity_gate23 和 fy_base_node。只模拟 move_base 的速度输出，不启动导航、定位、相机或机械臂。测试后关闭本次创建的进程。当前仅验证了虚拟串口，未执行实车运动。

```text
测试发布器 → /book_navigation/cmd_vel → book_base_gate → /cmd_vel → fy_base_node → STM32
                                                    ↑                   ↓
                                          记录门控输出             /raw_odom
```

默认不带 --hardware 时，车端接新建的 PTY，原样回传指令速度，不模拟惯性和真实 STM32。显式指定 --hardware 并在交互终端按提示确认，才连接车端底盘。不要与 bench.py、driver_bench.py 或其他底盘程序并行运行。驱动或门控二进制校验失败时先核对版本。

## 准备

固定车架，四个轮子悬空，人员和线缆远离轮组，机械臂固定。事先确认有独立切断驱动电源的手段。SSH、Ctrl+C、PS2 遥控器均不能代替硬件急停。准备期间隔离电机动力，控制板保持逻辑供电。如 STM32 仍锁停，检查故障原因，确认原有任务已退出且电机动力隔离后才复位底板。不要带电拔线，不落地运行。

## 逐项测试

先在电脑终端切换目录。每次只执行一项，确认状态和四轮实际表现后再做下一项。

```bash
cd ~/car_ros_book/base_link_diagnostics/ubuntu_guard_20261220
```

| 顺序 | 实车命令 | 预期 |
|---|---|---|
| 1 | `python3 chain_bench.py check --hardware` | 只发零速，约一秒静止反馈，门控全零，驱动 ARMED。ARMED 仅表示 Ubuntu 驱动允许接收运动指令。 |
| 2 | `python3 chain_bench.py stop --hardware` | 确认人员远离、台架固定并可独立断电后再接通驱动动力。先运行后主动发零，四轮均停。 |
| 3 | `python3 chain_bench.py upstream --hardware` | 上游静默，门控会暂时重复最后的运动指令，约 350–400 ms 后门控开始发零。驱动保持 ARMED。 |
| 4 | `python3 chain_bench.py hold --hardware` | 请求门控暂停，四轮停稳后脚本确认反馈并解除暂停，无新运动指令时应保持静止。 |
| 5 | `python3 chain_bench.py gate_loss --hardware` | 只终止测试启动的门控，驱动预计约 200 ms 后进入 LOCKED: no fresh command。脚本重启门控但不再发运动指令，驱动保持锁停，直至本次驱动退出。 |

按提示输入对应的英文模式名，不含 --hardware。第 2 至 5 项均有 0.08 m/s 的前进指令，发布约 0.6 秒。此时长不含门控缓存、通信和车轮减速时间。门控计时以消息或服务调用和 /cmd_vel 接收时刻为准；驱动锁停计时以门控末帧和状态消息到达为准。以上均非机械停车时间。

若出现意外运动或未停止，立即切断动力。反馈缺失、未动、意外锁停或退出异常都先停测。仅 gate_loss 预期 STOP LATCHED: no fresh command；no valid speed feedback 在所有项目中都属于异常。每次结束都核实四轮停稳。若终端或 SSH 意外中断，先独立切断动力，再核对残留进程。

输出自动写入本机 chain_logs，文件名含 real 或 sim 和模式。实测完成后先切断驱动动力，保留日志，另行安排长时间静止监测。此脚本没有监测循环，也不测试实际拔线或载荷下的停车距离。
