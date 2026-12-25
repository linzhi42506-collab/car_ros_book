#!/bin/bash
# Record the ROS1 data needed to compare TEB/DWA with an optical motion-capture reference.
#
# Run this on the car (ROS1 Noetic) BEFORE sending the navigation goal:
#     ./record_nav_bag.sh teb
# or
#     ./record_nav_bag.sh dwa
#
# It only subscribes/records; it does not send any motion command.
# Adapt CAR_ROS_BOOK / NAV_LOG_DIR if the car's paths differ from the
# /home/firefly/car_ros_book layout used by the current car_ros_book docs.

set -eo pipefail

PLANNER="${1:-teb}"
case "${PLANNER}" in
  teb) LOCAL_PLAN_TOPIC="/move_base/TebLocalPlannerROS/local_plan" ;;
  dwa) LOCAL_PLAN_TOPIC="/move_base/DWAPlannerROS/local_plan" ;;
  *)
    echo "Usage: $0 {teb|dwa}" >&2
    exit 2
    ;;
esac

CAR_ROS_BOOK="${CAR_ROS_BOOK:-/home/firefly/car_ros_book}"
ENV_FILE="${CAR_ENV_FILE:-${CAR_ROS_BOOK}/book_robot_env.bash}"
NAV_LOG_DIR="${NAV_LOG_DIR:-${CAR_ROS_BOOK}/nav_logs}"

if [[ ! -f "${ENV_FILE}" ]]; then
  echo "Robot environment file not found: ${ENV_FILE}" >&2
  echo "Run this on the car or set CAR_ROS_BOOK / CAR_ENV_FILE." >&2
  exit 1
fi

# shellcheck disable=SC1090
source "${ENV_FILE}"
mkdir -p "${NAV_LOG_DIR}"

STAMP="$(date +%Y%m%d_%H%M%S)"
BAG_PATH="${NAV_LOG_DIR}/nav_${PLANNER}_${STAMP}.bag"

echo "Recording ${PLANNER} navigation bag:"
echo "  ${BAG_PATH}"
echo "Start the XINGYING capture at about the same time; send the RViz goal"
echo "only after this recorder is running. Press Ctrl-C to finish the bag."

# Navfn is the global planner in the current car_ros_book setup.
# Keep both pose estimates and the raw chassis feedback: they are needed for
# comparing the navigation result with the independent mocap reference.
exec rosbag record -O "${BAG_PATH}" \
  /book_navigation/cmd_vel \
  /book_base/held \
  /cmd_vel \
  /raw_odom \
  /odom \
  /scan \
  /tf \
  /tf_static \
  /amcl_pose \
  /initialpose \
  /move_base/goal \
  /move_base/status \
  /move_base/feedback \
  /move_base/result \
  /move_base/current_goal \
  /move_base/NavfnROS/plan \
  "${LOCAL_PLAN_TOPIC}" \
  /move_base_simple/goal \
  /rosout_agg
