cmake_minimum_required(VERSION 3.0.2)
project(yolo_pose_ros)

find_package(catkin REQUIRED COMPONENTS
  rospy
  sensor_msgs
  std_msgs
  geometry_msgs
  cv_bridge
  message_generation
)

# ==============================
# 自定义 ROS 消息
# ==============================

add_message_files(
  FILES
  PersonPose.msg
  PersonPoseArray.msg
)

generate_messages(
  DEPENDENCIES
  std_msgs
  geometry_msgs
)

# ==============================
# Catkin package
# ==============================

catkin_package(
  CATKIN_DEPENDS
    rospy
    sensor_msgs
    std_msgs
    geometry_msgs
    cv_bridge
    message_runtime
)

# ==============================
# Include
# ==============================

include_directories(
  ${catkin_INCLUDE_DIRS}
)

catkin_install_python(PROGRAMS
  scripts/yolo_pose_node.py
  scripts/stop_node.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY config launch
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)
