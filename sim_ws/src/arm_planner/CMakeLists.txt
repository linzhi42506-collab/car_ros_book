cmake_minimum_required(VERSION 3.8)
project(arm_planner CXX)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(Eigen3 REQUIRED)

add_executable(planner_node src/planner_node.cpp)
target_include_directories(planner_node PRIVATE include ${EIGEN3_INCLUDE_DIR})
ament_target_dependencies(planner_node rclcpp sensor_msgs geometry_msgs visualization_msgs)

add_executable(direct_node src/direct_node.cpp)
target_include_directories(direct_node PRIVATE include ${EIGEN3_INCLUDE_DIR})
ament_target_dependencies(direct_node rclcpp sensor_msgs geometry_msgs visualization_msgs)

install(TARGETS planner_node direct_node DESTINATION lib/${PROJECT_NAME})
# An optional local node can coexist with the two published planners.
if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/src/learn_node.cpp" AND
   EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/include/learn_core.hpp")
  add_executable(learn_node src/learn_node.cpp)
  target_include_directories(learn_node PRIVATE include ${EIGEN3_INCLUDE_DIR})
  ament_target_dependencies(learn_node rclcpp sensor_msgs geometry_msgs visualization_msgs)
  install(TARGETS learn_node DESTINATION lib/${PROJECT_NAME})
endif()
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})

ament_package()
