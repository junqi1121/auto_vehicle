cmake_minimum_required(VERSION 3.0.2)
project(pcl_merger)

## Compile as C++11, supported in ROS Kinetic and newer
# add_compile_options(-std=c++11)

## Find catkin macros and libraries
## if COMPONENTS list like find_package(catkin REQUIRED COMPONENTS xyz)
## is used, also find other catkin packages
find_package(catkin REQUIRED COMPONENTS
  message_filters
  pcl_conversions
  pcl_ros
  roscpp
  rospy
  sensor_msgs
  std_msgs
  tf2_ros
  tf2_sensor_msgs
)

find_package(Eigen3 REQUIRED)

catkin_package()

include_directories(
  ${catkin_INCLUDE_DIRS}
)

add_executable(two_pcl_merge_node src/two_pcl_merge.cpp)
target_link_libraries(two_pcl_merge_node ${catkin_LIBRARIES} ${EIGEN3_LIBRARIES})
