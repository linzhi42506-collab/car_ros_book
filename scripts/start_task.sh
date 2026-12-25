#!/bin/bash
# 一键启动【定点搜寻全套】：底盘 + 导航 + 机械臂 + 相机 + 视觉 + task_coordinator23
# 用法：
#   start_task.sh                                        # 起来后手动 /book_task/start
#   start_task.sh auto_start:=true allow_execution:=true # 起来后自动开始抓取
# 局部规划默认 TEB；需要对照 DWA 时追加 local_planner:=dwa
exec /home/firefly/car_ros_book/scripts/start_all.sh start_task:=true "$@"
