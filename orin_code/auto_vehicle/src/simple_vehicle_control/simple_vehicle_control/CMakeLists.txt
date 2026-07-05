cmake_minimum_required(VERSION 3.0.2)
project(simple_vehicle_control)

find_package(catkin REQUIRED COMPONENTS
  rospy
  geometry_msgs
  std_msgs
)

catkin_package()

