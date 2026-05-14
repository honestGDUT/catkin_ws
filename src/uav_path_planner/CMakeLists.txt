cmake_minimum_required(VERSION 3.0.2)
project(uav_path_planner)

set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -O3 -Wall -g")

find_package(catkin REQUIRED COMPONENTS
  roscpp
  quadrotor_msgs
  geometry_msgs
  nav_msgs
  std_msgs
  tf
  mavros_msgs
  sensor_msgs
  pcl_ros
  pcl_conversions
  tf2_sensor_msgs
  octomap_msgs
  octomap_ros
)

find_package(octomap REQUIRED)

find_package(Eigen3 REQUIRED)
set(CMAKE_PREFIX_PATH "/usr/share/ompl/cmake" ${CMAKE_PREFIX_PATH})
find_package(ompl REQUIRED)

catkin_package(
  INCLUDE_DIRS include
  CATKIN_DEPENDS
    roscpp
    quadrotor_msgs
    geometry_msgs
    nav_msgs
    std_msgs
    tf
    mavros_msgs
    sensor_msgs
    pcl_ros
    pcl_conversions
    tf2_sensor_msgs
    octomap_msgs
    octomap_ros
  DEPENDS
    octomap
)

include_directories(
  include
  ${catkin_INCLUDE_DIRS}
  ${EIGEN3_INCLUDE_DIRS}
  ${OMPL_INCLUDE_DIRS}
  ${OCTOMAP_INCLUDE_DIRS}
)

add_executable(planner_node
  src/planner_main.cpp
  src/planner_node.cpp
  src/global_planner.cpp
  src/local_planner.cpp
  src/pointcloud_mapper.cpp
)

target_link_libraries(planner_node
  ${catkin_LIBRARIES}
  ${OMPL_LIBRARIES}
  ${OCTOMAP_LIBRARIES}
  yaml-cpp
)

add_dependencies(planner_node quadrotor_msgs_generate_messages_cpp)

install(TARGETS planner_node
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY launch config rviz
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)

install(PROGRAMS scripts/send_goal.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)
