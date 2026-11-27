cmake_minimum_required(VERSION 3.0.2)
project(interaction_state_machine)

find_package(catkin REQUIRED COMPONENTS rospy std_msgs tf2_ros geometry_msgs visualization_msgs)
catkin_python_setup()
catkin_package(CATKIN_DEPENDS rospy std_msgs tf2_ros geometry_msgs visualization_msgs)

catkin_install_python(PROGRAMS
  scripts/state_machine_node.py scripts/station_handling.py scripts/speed_limit.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
install(DIRECTORY launch config DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
install(FILES README.md DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})

if(CATKIN_ENABLE_TESTING)
  find_package(rostest REQUIRED)
  catkin_add_nosetests(tests/test_state_machine.py)
  catkin_add_nosetests(tests/test_stations.py)
  catkin_add_nosetests(tests/test_speed_limits.py)
  catkin_install_python(PROGRAMS
    tests/test_state_machine_ros.py tests/test_station_handling_ros.py
    tests/test_speed_limit_ros.py tests/test_tracker_speed_limit_ros.py
    tests/run_tracker_for_test.py
    DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
  add_rostest(tests/state_machine.test)
  add_rostest(tests/station_handling.test)
  add_rostest(tests/speed_limit.test)
  add_rostest(tests/tracker_speed_limit.test)
endif()
