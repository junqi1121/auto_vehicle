cmake_minimum_required(VERSION 3.0.2)
project(vehicle_throttle_calibration)
find_package(catkin REQUIRED COMPONENTS rospy rosbag std_msgs geometry_msgs nav_msgs sensor_msgs tf2_msgs dynamic_reconfigure)
catkin_python_setup()
generate_dynamic_reconfigure_options(cfg/ThrottleCalibration.cfg)
catkin_package(CATKIN_DEPENDS rospy rosbag std_msgs geometry_msgs nav_msgs sensor_msgs tf2_msgs dynamic_reconfigure)
catkin_install_python(PROGRAMS
  scripts/throttle_calibration_node.py scripts/summarize_calibration.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
install(DIRECTORY launch config DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
install(FILES README.md DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
