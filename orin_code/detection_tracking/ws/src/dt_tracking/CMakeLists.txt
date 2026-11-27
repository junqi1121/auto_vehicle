cmake_minimum_required(VERSION 3.0.2)
project(dt_tracking)
find_package(catkin REQUIRED COMPONENTS dt_msgs rospy tf2_ros geometry_msgs std_msgs jsk_recognition_msgs visualization_msgs)
catkin_python_setup()
catkin_package(CATKIN_DEPENDS dt_msgs rospy tf2_ros geometry_msgs std_msgs jsk_recognition_msgs visualization_msgs)
# Keep the script's env shebang; the supplied launch file explicitly selects the
# private interpreter. Do not let catkin bind it to the host Python environment.
install(PROGRAMS scripts/tracker_node.py DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
install(DIRECTORY launch config docs licenses DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
install(FILES README.md PROVENANCE.md DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
