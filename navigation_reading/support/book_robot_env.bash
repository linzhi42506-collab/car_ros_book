# Run on the robot, in every terminal for arm/vision/navigation lessons.
source /opt/ros/noetic/setup.bash
source /home/firefly/fyrobot_ws/devel/setup.bash
source /home/firefly/realsense_ws/devel/setup.bash
source /home/firefly/car_ros_book/arm_view_ws/devel/setup.bash
export ROS_PACKAGE_PATH=/home/firefly/car_ros_book/arm_view_ws/src:/home/firefly/realsense_ws/src:/home/firefly/fyrobot_ws/src:/opt/ros/noetic/share
export CMAKE_PREFIX_PATH=/home/firefly/car_ros_book/arm_view_ws/devel:/home/firefly/realsense_ws/devel:/home/firefly/fyrobot_ws/devel:/opt/ros/noetic
export LD_LIBRARY_PATH=/home/firefly/car_ros_book/arm_view_ws/devel/lib:/home/firefly/realsense_ws/devel/lib:/home/firefly/fyrobot_ws/devel/lib:${LD_LIBRARY_PATH}
unset ROS_HOSTNAME
export ROS_IP=127.0.0.1
# One master for the complete robot. Preserve the existing live lesson master (11311).
export ROS_MASTER_URI=http://127.0.0.1:11311
