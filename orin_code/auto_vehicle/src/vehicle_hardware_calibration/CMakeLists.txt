cmake_minimum_required(VERSION 3.0.2)
project(vehicle_hardware_calibration)

find_package(catkin REQUIRED COMPONENTS dynamic_reconfigure geometry_msgs rospy)
generate_dynamic_reconfigure_options(cfg/HardwareCalibration.cfg)
catkin_package(CATKIN_DEPENDS dynamic_reconfigure geometry_msgs rospy)

catkin_install_python(PROGRAMS scripts/steering_calibration_node.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
install(DIRECTORY launch config DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
install(FILES README.md DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
