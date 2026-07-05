cmake_minimum_required(VERSION 2.8.3)
project(agv)
add_compile_options(-std=c++11)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  rospy
  std_msgs
  tf
  geometry_msgs
  message_generation
  dynamic_reconfigure
  cv_bridge
  image_transport
  jsk_recognition_msgs
)

find_package(OpenCV 4 REQUIRED)
include_directories(${OpenCV_INCLUDE_DIRS})
link_directories(${OpenCV_LIBRARY_DIRS})

## Generate messages in the 'msg' folder
add_message_files(
  FILES
  EncoderCount.msg
)

## Generate added messages and services with any dependencies listed here
generate_messages(
  DEPENDENCIES
  std_msgs
  geometry_msgs
)

catkin_package(
  CATKIN_DEPENDS 
  message_runtime
)

include_directories(
  include
  ${catkin_INCLUDE_DIRS}
)


######################################################## Build Nodes ##################################################################

add_executable(joystick src/joystick.cpp)
target_link_libraries(joystick ${catkin_LIBRARIES})
add_dependencies(joystick ${agv_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS} )

