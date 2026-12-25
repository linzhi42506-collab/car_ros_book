#!/bin/bash
# 一键启动：底盘 + 导航 + 机械臂 + 相机 +（视觉抓取 或 定点搜寻）
# 用法：
#   start_task.sh                                  # 【推荐】全套 + task_coordinator23
#   start_task.sh auto_start:=true allow_execution:=true   # 起来后自动开始任务
#   start_all.sh                                   # 全套，不带任务节点
#   start_all.sh start_vision:=false start_rviz:=false     # 只起底盘+导航+机械臂
#   start_all.sh local_planner:=dwa                # 临时切回 DWA（默认 local_planner:=teb）
set -m

source /home/firefly/car_ros_book/book_robot_env.bash

# SSH 登录时没有 DISPLAY，RViz 会打不开；这里兜底到本机桌面 :0
if [ -z "$DISPLAY" ]; then
  export DISPLAY=:0
  export XAUTHORITY=${XAUTHORITY:-/home/firefly/.Xauthority}
fi

TASK_MODE=0
AUTO_START=0
ARGS=()
for a in "$@"; do
  case "$a" in
    start_task:=true)  TASK_MODE=1; ARGS+=("$a");;
    auto_start:=true)  AUTO_START=1;;
    *)                 ARGS+=("$a");;
  esac
done

echo "[1/3] 启动 roslaunch（会自动拉起 roscore）..."
roslaunch book_arm_viewer bringup_all.launch "${ARGS[@]}" &
LAUNCH_PID=$!

trap 'echo; echo "正在停止所有节点..."; kill -INT $LAUNCH_PID 2>/dev/null; wait $LAUNCH_PID 2>/dev/null' INT TERM

echo "[2/3] 等待机械臂桥 /book_arm/initialize ..."
for i in $(seq 1 90); do
  if rosservice list 2>/dev/null | grep -q '^/book_arm/initialize$'; then
    break
  fi
  sleep 1
done

if rosservice list 2>/dev/null | grep -q '^/book_arm/initialize$'; then
  echo "[3/3] 初始化机械臂（会动，确保周围清空）..."
  rosservice call /book_arm/initialize "{}"
else
  echo "[3/3] 机械臂桥 90 秒内没起来，跳过初始化（检查 /dev/learm 和接线）"
fi

if [ "$TASK_MODE" = "1" ]; then
  echo
  echo "=== 定点搜寻已就绪（task_coordinator23 在跑）==="
  if [ "$AUTO_START" = "1" ]; then
    echo "等待 5 秒后自动开始任务..."
    sleep 5
    rosservice call /book_task/start "{}"
  else
    echo "开始任务：  rosservice call /book_task/start '{}'"
  fi
  echo "查看进度：  rostopic echo /book_task/status"
  echo "中途叫停：  rosservice call /book_task/request_stop '{}'"
  echo
fi

echo "启动完成。Ctrl-C 停止。"
wait $LAUNCH_PID
