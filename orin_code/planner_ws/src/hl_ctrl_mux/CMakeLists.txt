cmake_minimum_required(VERSION 3.0.2)
project(hl_ctrl_mux)

## 编译选项（可按需调整）
add_compile_options(-O2 -Wall -Wextra -Wpedantic -Wno-unused-parameter -std=c++14)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  std_msgs
  geometry_msgs
  sensor_msgs
  karcher_local_planner
  dynamic_reconfigure
)

generate_dynamic_reconfigure_options(
  cfg/HlCtrlMux.cfg
)

catkin_package(
  CATKIN_DEPENDS roscpp std_msgs geometry_msgs sensor_msgs karcher_local_planner dynamic_reconfigure
)

include_directories(
  ${catkin_INCLUDE_DIRS}
)

add_executable(hl_ctrl_mux_node
  src/hl_ctrl_mux.cpp
)

add_dependencies(hl_ctrl_mux_node
  ${${PROJECT_NAME}_EXPORTED_TARGETS}
  ${catkin_EXPORTED_TARGETS}
)

target_link_libraries(hl_ctrl_mux_node
  ${catkin_LIBRARIES}
)


install(TARGETS hl_ctrl_mux_node
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY launch/
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/launch
  PATTERN ".svn" EXCLUDE
)
