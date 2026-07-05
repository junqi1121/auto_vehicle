execute_process(COMMAND "/home/paper/sensor_ws/build/rtk_wheeltec/wheeltec_gps_driver/catkin_generated/python_distutils_install.sh" RESULT_VARIABLE res)

if(NOT res EQUAL 0)
  message(FATAL_ERROR "execute_process(/home/paper/sensor_ws/build/rtk_wheeltec/wheeltec_gps_driver/catkin_generated/python_distutils_install.sh) returned error code ")
endif()
