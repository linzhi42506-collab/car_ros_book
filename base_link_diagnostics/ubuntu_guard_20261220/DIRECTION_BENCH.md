# M3 反转修复后的方向台架测试

## 烧录

1. 隔离电机动力，固定车架，确保四轮悬空，人员、线缆远离车轮。准备好独立切断电机动力的开关。SSH 和软件停车无法替代硬件断电。低速、人员隔离的原则可参考 [OSHA 机器人测试安全说明](https://www.osha.gov/otm/section-4-safety-hazards/chapter-4)。
2. 将电脑上 `~/car_ros_book/base_link_diagnostics/isolated_stop_20261220/STM32_motor3_fixed_20261220.zip` 解压到一个新目录。旧 `STM32.zip` 和 `backups/before_motor3_20261220_210631/STM32_before_motor3.zip` 均为修复前版本。
3. 用 Keil 打开新目录的 `STM32/Project/RVMDK/smartcar.uvprojx`。核对 `APP/bsp_timer.c` 第 169 行为 `TIM3->CCR1=wheel3Ctr;`。沿用上次成功的 ST-Link 设置，Rebuild all，确认无错误后 Download 并校验。退出调试、断电、断开 ST-Link，再独立上电。保持电机动力隔离，先检查通信。

## 每次只运行一项

在 Ubuntu 电脑进入 `cd ~/car_ros_book/base_link_diagnostics/ubuntu_guard_20261220`。脚本自动 SSH 到车上。不要同时运行导航、遥控或其他底盘程序。每次按提示只输入模式名。未加 `--hardware` 时是虚拟串口回显，不能验证 STM32 或电机。

| 项目 | 命令 | M1 M2 M3 M4 正负号 | 主要反馈 |
|---|---|---|---|
| 静止 | `python3 direction_bench.py check --hardware` | 0 0 0 0 | 三轴接近零 |
| 后退 | `python3 direction_bench.py back --hardware` | − − − − | vx 为负 |
| 左移 | `python3 direction_bench.py left --hardware` | + − + − | vy 为正 |
| 右移 | `python3 direction_bench.py right --hardware` | − + − + | vy 为负 |
| 逆时针 | `python3 direction_bench.py ccw --hardware` | + − − + | wz 为正 |
| 顺时针 | `python3 direction_bench.py cw --hardware` | − + + − | wz 为负 |

静止检查通过且台架、独立断电措施就绪后再接通电机动力。若接通时控制板也重启，重新做静止检查。可先用已有的 `python3 chain_bench.py stop --hardware` 确认前进轮向和主动停车。正负号以每个轮子自身的前进方向为正，按固件电机通道编号。左右以车头朝前为准，旋转从车顶往下看。后退、右移、逆时针会用到 M3 反转，重点观察该轮有无停转、突跳或明显不同步。确认四轮都已停稳且日志反馈检查通过后才继续下一项。

运动指令约 0.60 秒，平移 0.08 m/s，旋转 0.30 rad/s，随后主动发零约 1.25 秒。指令时长不含机械减速时间。仅限固定台架。若发生异常运动、未停、终端或 SSH 中断，立即独立切断动力。出现保护锁停、缺反馈、轮向不符或无运动也要停测，保留日志，不要加速重试。

## 怎样看日志

本机 `direction_logs/*_real_*.log` 是实测，`*_sim_*.log` 是虚拟串口。每行的毫秒数为相对主动停车请求的 100 ms 统计区间起点。vx、vy 单位 m/s，wz 单位 rad/s。脚本检查单次门控输出、主轴方向、非目标轴偏差以及末段持续静止。主轴末 250 ms 均值至少达到目标的 40%，非目标平移和旋转均值绝对值分别低于 0.02 和 0.09。最后至少 0.30 秒要求平移两轴各低于 0.015、旋转低于 0.08。以上是初步筛查阈值，尚未实车标定。

反馈来自合成里程计，无法证明四轮各自正确，也不能证明落地后的轨迹。五个纯方向的四轮目标速度绝对值相同，可能掩盖 M3 和 M4 错用输出的问题。工程旁的 `python3 -B check_firmware.py` 另用不等速的模拟寄存器测试区分了两个通道。方向测试不覆盖真实断线；如需复核底板失联锁停，可最后单独做原来的 `bench.py gap`，该项可能使底板锁停。
