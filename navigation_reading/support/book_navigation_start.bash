#!/usr/bin/env bash
# Lesson22: one navigation launch, reusing a complete existing base when present.
# This script sends no navigation goal. Keep roscore in a separate terminal.
set -eo pipefail

task_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source "$task_dir/book_robot_env.bash"

start_base=auto
launch_args=()
for argument in "$@"; do
  case "$argument" in
    -h|--help)
      printf '%s\n' \
        '用法: bash /home/firefly/car_ros_book/book_navigation_start.bash [start_base:=auto|true|false] [map_file:=地图路径] [holonomic:=false]' \
        '先在独立终端启动 roscore -p 11311；本脚本自动判断是否复用已有的完整底盘。' \
        '需要停止时在本脚本所在终端按 Ctrl+C；不要同时再执行原来的 roslaunch 命令。'
      exit 0
      ;;
    start_base:=*) start_base="${argument#start_base:=}" ;;
    *:=*) launch_args+=("$argument") ;;
    *) printf '不支持的参数: %s\n' "$argument" >&2; exit 2 ;;
  esac
done
case "$start_base" in
  auto|true|false) ;;
  *) printf '%s\n' 'start_base只能是auto、true或false。' >&2; exit 2 ;;
esac

# flock is released when this launch and its children exit; do not delete the file.
exec 9>"$task_dir/.book_navigation.lock"
if ! flock -n 9; then
  printf '%s\n' '已有本课导航启动程序正在运行，本次没有启动任何节点。' \
    '请返回原导航终端查看日志；需要重启时，先在原终端按Ctrl+C并等待退出。' >&2
  exit 3
fi

if ! nodes="$(timeout 8s rosnode list 2>&1)"; then
  printf '%s\n' '无法读取ROS节点。本次没有启动导航。' "$nodes" \
    '请另开一个小车终端，执行下面两行，并保持该终端运行：' \
    'source /home/firefly/car_ros_book/book_robot_env.bash' \
    'roscore -p 11311' >&2
  exit 4
fi

has_node() { printf '%s\n' "$nodes" | grep -Fxq -- "$1"; }
for name in /amcl /move_base /map_server /slam_gmapping; do
  if has_node "$name"; then
    printf '检测到已有节点 %s；为避免重复导航或建图/定位TF冲突，本次未启动。\n' "$name" >&2
    printf '%s\n' '请在它所属的原启动终端Ctrl+C退出，再重试；不要用第二套导航顶替同名节点。' >&2
    exit 5
  fi
done

base_nodes=(/fy_base_node /ekf_localization /ydlidar_node /base_footprint_to_base_link /base_link_to_laser)
present=0
for name in "${base_nodes[@]}"; do
  if has_node "$name"; then present=$((present + 1)); fi
done
if (( present > 0 && present < ${#base_nodes[@]} )); then
  printf '底盘节点不完整（%s/%s）。请先处理原启动终端中的退出/报错，本次不叠加启动。\n' \
    "$present" "${#base_nodes[@]}" >&2
  printf '%s\n' "$nodes" >&2
  exit 6
fi
if [[ "$start_base" == auto ]]; then
  if (( present == 0 )); then start_base=true; else start_base=false; fi
elif [[ "$start_base" == true ]] && (( present > 0 )); then
  printf '%s\n' '已存在完整底盘，不允许再次start_base:=true；使用默认auto或start_base:=false。' >&2
  exit 6
elif [[ "$start_base" == false ]] && (( present == 0 )); then
  printf '%s\n' '没有检测到底盘节点，start_base:=false会缺少雷达和里程计；使用默认auto。' >&2
  exit 6
fi

package_dir="$(rospack find book_arm_viewer)"
printf '启动唯一导航实例：ROS_MASTER_URI=%s，start_base:=%s\n' "$ROS_MASTER_URI" "$start_base"
exec roslaunch "$package_dir/launch/book_navigation.launch" "start_base:=$start_base" "${launch_args[@]}"
