cmake_minimum_required(VERSION 3.0.2)
project(book_arm_viewer)
find_package(catkin REQUIRED COMPONENTS
  message_generation
  roscpp
  std_msgs
  sensor_msgs
  serial
  std_srvs
  geometry_msgs
  tf2
  tf2_ros
  tf2_geometry_msgs
  moveit_ros_planning_interface
  moveit_msgs
  trajectory_msgs
  actionlib
  actionlib_msgs
  control_msgs
  cv_bridge
  message_filters
  moveit_core
  nav_msgs
  move_base_msgs
)

find_package(OpenCV 4 REQUIRED COMPONENTS core calib3d aruco imgproc
  PATHS /usr/lib/aarch64-linux-gnu/cmake/opencv4 NO_DEFAULT_PATH)

add_message_files(FILES ArmTarget.msg ServoMove.msg ServoTarget.msg JointAngleTarget.msg ArmPoseTarget.msg )



generate_messages()
catkin_package(CATKIN_DEPENDS
  message_runtime
  roscpp
  std_msgs
  sensor_msgs
  serial
  std_srvs
  geometry_msgs
  tf2
  tf2_ros
  tf2_geometry_msgs
  moveit_ros_planning_interface
  moveit_msgs
  trajectory_msgs
  actionlib
  actionlib_msgs
  control_msgs
  cv_bridge
  message_filters
  moveit_core
  nav_msgs
  move_base_msgs
)
include_directories(${catkin_INCLUDE_DIRS} ${OpenCV_INCLUDE_DIRS})
add_executable(sim_movej src/sim_movej.cpp)
target_compile_features(sim_movej PRIVATE cxx_std_11)
target_link_libraries(sim_movej ${catkin_LIBRARIES})

add_dependencies(sim_movej ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})
add_executable(arm_command_node src/arm_command_node.cpp)
target_compile_features(arm_command_node PRIVATE cxx_std_11)
target_link_libraries(arm_command_node ${catkin_LIBRARIES})
add_executable(arm_packet_demo src/arm_packet_demo.cpp)
target_compile_features(arm_packet_demo PRIVATE cxx_std_11)

add_dependencies(arm_command_node ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})


add_executable(packet_preview_node src/packet_preview_node.cpp)
target_compile_features(packet_preview_node PRIVATE cxx_std_11)
target_link_libraries(packet_preview_node ${catkin_LIBRARIES})
add_dependencies(packet_preview_node ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})


add_executable(arm_serial_probe src/arm_serial_probe.cpp)
target_compile_features(arm_serial_probe PRIVATE cxx_std_11)
target_link_libraries(arm_serial_probe ${catkin_LIBRARIES})

add_executable(arm_serial_driver src/arm_serial_driver.cpp)
target_compile_features(arm_serial_driver PRIVATE cxx_std_11)
target_link_libraries(arm_serial_driver ${catkin_LIBRARIES})
add_dependencies(arm_serial_driver
  ${${PROJECT_NAME}_EXPORTED_TARGETS}
  ${catkin_EXPORTED_TARGETS}
)

add_executable(joint_angle_node src/joint_angle_node.cpp)
target_compile_features(joint_angle_node PRIVATE cxx_std_11)
target_link_libraries(joint_angle_node ${catkin_LIBRARIES})
add_dependencies(joint_angle_node
  ${${PROJECT_NAME}_EXPORTED_TARGETS}
  ${catkin_EXPORTED_TARGETS}
)

add_executable(arm_pose_node src/arm_pose_node.cpp)
target_compile_features(arm_pose_node PRIVATE cxx_std_11)
target_link_libraries(arm_pose_node ${catkin_LIBRARIES})
add_dependencies(arm_pose_node
  ${${PROJECT_NAME}_EXPORTED_TARGETS}
  ${catkin_EXPORTED_TARGETS}
)

add_executable(pick_sequence_node src/pick_sequence_node.cpp)
target_compile_features(pick_sequence_node PRIVATE cxx_std_11)
target_link_libraries(pick_sequence_node ${catkin_LIBRARIES})
add_dependencies(pick_sequence_node
  ${${PROJECT_NAME}_EXPORTED_TARGETS}
  ${catkin_EXPORTED_TARGETS}
)

add_executable(model_pose_reader src/model_pose_reader.cpp)
target_compile_features(model_pose_reader PRIVATE cxx_std_11)
target_link_libraries(model_pose_reader ${catkin_LIBRARIES})
add_dependencies(model_pose_reader ${catkin_EXPORTED_TARGETS})


add_executable(moveit_joint_plan_demo src/moveit_joint_plan_demo.cpp)
target_compile_features(moveit_joint_plan_demo PRIVATE cxx_std_14)
target_link_libraries(moveit_joint_plan_demo ${catkin_LIBRARIES})
add_dependencies(moveit_joint_plan_demo ${catkin_EXPORTED_TARGETS})


add_executable(arm_hardware_bridge src/arm_hardware_bridge.cpp)
target_compile_features(arm_hardware_bridge PRIVATE cxx_std_14)
target_link_libraries(arm_hardware_bridge ${catkin_LIBRARIES})
add_dependencies(arm_hardware_bridge ${catkin_EXPORTED_TARGETS})

add_executable(camera_pixel_point src/camera_pixel_point.cpp)
target_compile_features(camera_pixel_point PRIVATE cxx_std_14)
target_link_libraries(camera_pixel_point ${catkin_LIBRARIES} ${OpenCV_LIBRARIES})
add_dependencies(camera_pixel_point ${catkin_EXPORTED_TARGETS})

add_executable(tcp_plan_demo src/tcp_plan_demo.cpp)
target_compile_features(tcp_plan_demo PRIVATE cxx_std_14)
target_link_libraries(tcp_plan_demo ${catkin_LIBRARIES})
add_dependencies(tcp_plan_demo ${catkin_EXPORTED_TARGETS})

install(DIRECTORY launch rviz config urdf DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
install(DIRECTORY msg DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
install(TARGETS sim_movej arm_command_node arm_packet_demo packet_preview_node arm_serial_probe arm_serial_driver joint_angle_node arm_pose_node pick_sequence_node moveit_joint_plan_demo RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
install(TARGETS camera_pixel_point tcp_plan_demo
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})

# Lesson20: fixed-camera calibration and point transforms.
add_executable(book_handeye_calibrator src/book_handeye_calibrator.cpp)
target_compile_features(book_handeye_calibrator PRIVATE cxx_std_14)
target_link_libraries(book_handeye_calibrator ${catkin_LIBRARIES} ${OpenCV_LIBRARIES})
add_dependencies(book_handeye_calibrator ${catkin_EXPORTED_TARGETS})

add_executable(camera_point_to_base src/camera_point_to_base.cpp)
target_compile_features(camera_point_to_base PRIVATE cxx_std_14)
target_link_libraries(camera_point_to_base ${catkin_LIBRARIES})
add_dependencies(camera_point_to_base ${catkin_EXPORTED_TARGETS})

add_executable(calibration_joint_pose src/calibration_joint_pose.cpp)
target_compile_features(calibration_joint_pose PRIVATE cxx_std_14)
target_link_libraries(calibration_joint_pose ${catkin_LIBRARIES})
add_dependencies(calibration_joint_pose ${catkin_EXPORTED_TARGETS})

install(TARGETS book_handeye_calibrator camera_point_to_base calibration_joint_pose
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})

add_executable(color_target_node src/color_target_node.cpp)
target_compile_features(color_target_node PRIVATE cxx_std_14)
target_link_libraries(color_target_node ${catkin_LIBRARIES} ${OpenCV_LIBRARIES})
add_dependencies(color_target_node ${catkin_EXPORTED_TARGETS})

add_executable(visual_pick_node src/visual_pick_node.cpp)
target_compile_features(visual_pick_node PRIVATE cxx_std_14)
target_link_libraries(visual_pick_node ${catkin_LIBRARIES})
add_dependencies(visual_pick_node ${catkin_EXPORTED_TARGETS})

add_executable(nav_goal_client src/nav_goal_client.cpp)
target_compile_features(nav_goal_client PRIVATE cxx_std_14)
target_link_libraries(nav_goal_client ${catkin_LIBRARIES})
add_dependencies(nav_goal_client ${catkin_EXPORTED_TARGETS})

install(TARGETS color_target_node visual_pick_node nav_goal_client
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})

# Lesson23: task sequence and navigation velocity hold.
find_package(Threads REQUIRED)
add_executable(task_coordinator23 src/task_coordinator23.cpp)
target_compile_features(task_coordinator23 PRIVATE cxx_std_14)
target_link_libraries(task_coordinator23 ${catkin_LIBRARIES} ${CMAKE_THREAD_LIBS_INIT})
add_dependencies(task_coordinator23 ${catkin_EXPORTED_TARGETS})

add_executable(base_velocity_gate23 src/base_velocity_gate23.cpp)
target_compile_features(base_velocity_gate23 PRIVATE cxx_std_14)
target_link_libraries(base_velocity_gate23 ${catkin_LIBRARIES})
add_dependencies(base_velocity_gate23 ${catkin_EXPORTED_TARGETS})

install(TARGETS task_coordinator23 base_velocity_gate23
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})

# Lesson40: automatic global localization for an unknown start pose.
add_executable(auto_global_localize src/auto_global_localize.cpp)
target_compile_features(auto_global_localize PRIVATE cxx_std_14)
target_link_libraries(auto_global_localize ${catkin_LIBRARIES})
add_dependencies(auto_global_localize ${catkin_EXPORTED_TARGETS})

install(TARGETS auto_global_localize
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
