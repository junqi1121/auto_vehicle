cmake_minimum_required(VERSION 3.0.2)
project(ll_ctrl_mux)

add_compile_options(-std=c++11)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  std_msgs
  geometry_msgs
)

catkin_package(
  CATKIN_DEPENDS roscpp std_msgs geometry_msgs
)

include_directories(
  ${catkin_INCLUDE_DIRS}
)

add_executable(ll_ctrl_mux_node
  src/ll_ctrl_mux.cpp
)

target_link_libraries(ll_ctrl_mux_node
  ${catkin_LIBRARIES}
)

install(TARGETS ll_ctrl_mux_node
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)
