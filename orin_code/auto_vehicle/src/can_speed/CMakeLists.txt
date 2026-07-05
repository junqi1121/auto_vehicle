cmake_minimum_required(VERSION 3.0.2)
project(can_speed)

find_package(catkin REQUIRED COMPONENTS
  rospy
  std_msgs
)

catkin_package()

# 安装 Python 脚本到可执行路径
catkin_install_python(
  PROGRAMS
    scripts/can_speed_node.py
    # scripts/speed_test.py   # 如果你把它也放到 scripts/ 下且需要安装，取消注释
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

# 安装 launch 文件，便于 roslaunch 使用
install(DIRECTORY launch/
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/launch
  FILES_MATCHING PATTERN "*.launch"
)

