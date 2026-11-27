cmake_minimum_required(VERSION 3.0.2)
project(voice_command_ros)
find_package(catkin REQUIRED COMPONENTS rospy std_msgs)
catkin_python_setup()
catkin_package()
catkin_install_python(PROGRAMS scripts/voice_node.py scripts/voice_test.py scripts/llm_server.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
install(DIRECTORY launch DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
