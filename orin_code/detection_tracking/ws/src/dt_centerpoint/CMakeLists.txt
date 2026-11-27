cmake_minimum_required(VERSION 3.10)
project(dt_centerpoint)

find_package(catkin REQUIRED COMPONENTS roscpp sensor_msgs geometry_msgs
  diagnostic_msgs tf2 tf2_ros tf2_geometry_msgs jsk_recognition_msgs dt_msgs)
find_package(Threads REQUIRED)
set(CMAKE_CXX_STANDARD 11)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# All artifacts stay in this private workspace. No install into /usr or /opt.
get_filename_component(DT_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../../.." ABSOLUTE)
set(DT_CENTERPOINT_SOURCE "${DT_ROOT}/vendor/Lidar_AI_Solution/CUDA-CenterPoint"
  CACHE PATH "Pinned NVIDIA CUDA-CenterPoint directory")
set(CUDA_TOOLKIT_ROOT_DIR "/usr/local/cuda-11.4" CACHE PATH "Existing CUDA toolkit")
find_package(CUDA 11.4 REQUIRED)
find_path(DT_TENSORRT_INCLUDE NvInfer.h PATHS /usr/include/aarch64-linux-gnu /usr/include)
find_library(DT_TENSORRT_LIBRARY nvinfer PATHS /usr/lib/aarch64-linux-gnu /lib/aarch64-linux-gnu)
if(NOT DT_TENSORRT_INCLUDE OR NOT DT_TENSORRT_LIBRARY)
  message(FATAL_ERROR "Existing TensorRT headers and nvinfer library are required")
endif()
set(DT_SPCONV_LIBRARY "${DT_CENTERPOINT_SOURCE}/3rdparty/libspconv/lib/aarch64/libspconv.so")
if(NOT CMAKE_SYSTEM_PROCESSOR STREQUAL "aarch64")
  message(FATAL_ERROR "This private runtime configuration targets Jetson AGX Orin aarch64 only")
endif()
if(NOT EXISTS "${DT_SPCONV_LIBRARY}")
  message(FATAL_ERROR "Pinned bundled libspconv is missing: ${DT_SPCONV_LIBRARY}")
endif()

catkin_package(CATKIN_DEPENDS roscpp sensor_msgs geometry_msgs diagnostic_msgs
  tf2 tf2_ros tf2_geometry_msgs jsk_recognition_msgs dt_msgs)
include_directories(${catkin_INCLUDE_DIRS} ${CUDA_INCLUDE_DIRS} ${DT_TENSORRT_INCLUDE}
  "${DT_CENTERPOINT_SOURCE}/include" "${DT_CENTERPOINT_SOURCE}/3rdparty/libspconv/include")
list(APPEND CUDA_NVCC_FLAGS "-std=c++11" "-gencode=arch=compute_87,code=sm_87")
file(GLOB DT_RUNTIME_CPP "${DT_CENTERPOINT_SOURCE}/src/*.cpp")
file(GLOB DT_RUNTIME_CUDA "${DT_CENTERPOINT_SOURCE}/src/*.cu")
cuda_add_library(dt_centerpoint_runtime STATIC ${DT_RUNTIME_CPP} ${DT_RUNTIME_CUDA})
target_link_libraries(dt_centerpoint_runtime ${DT_TENSORRT_LIBRARY} "${DT_SPCONV_LIBRARY}" ${CUDA_LIBRARIES})
add_executable(dt_centerpoint_node src/centerpoint_node.cpp)
add_dependencies(dt_centerpoint_node ${catkin_EXPORTED_TARGETS})
target_link_libraries(dt_centerpoint_node dt_centerpoint_runtime ${catkin_LIBRARIES} Threads::Threads)
set_target_properties(dt_centerpoint_node PROPERTIES
  BUILD_RPATH "${DT_CENTERPOINT_SOURCE}/3rdparty/libspconv/lib/aarch64")
