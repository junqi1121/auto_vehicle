cmake_minimum_required(VERSION 3.0.2)
project(dt_msgs)
find_package(catkin REQUIRED COMPONENTS geometry_msgs message_generation std_msgs)
add_message_files(FILES Detection3D.msg Detection3DArray.msg TrackedObject.msg TrackedObjectArray.msg
  Prediction3D.msg Prediction3DArray.msg)
generate_messages(DEPENDENCIES geometry_msgs std_msgs)
catkin_package(CATKIN_DEPENDS geometry_msgs message_runtime std_msgs)
