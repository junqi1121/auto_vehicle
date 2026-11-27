cmake_minimum_required(VERSION 3.0.2)
project(dt_collision_monitor)

find_package(catkin REQUIRED COMPONENTS
  diagnostic_msgs dt_msgs geometry_msgs nav_msgs rospy std_msgs tf2_ros)
catkin_python_setup()
catkin_package(CATKIN_DEPENDS
  diagnostic_msgs dt_msgs geometry_msgs nav_msgs rospy std_msgs tf2_ros)

# Preserve the env shebang. The standalone launch selects the private Python
# interpreter explicitly instead of binding this script to the host interpreter.
install(PROGRAMS scripts/collision_monitor_node.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
install(DIRECTORY config launch
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
install(FILES README.md DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
