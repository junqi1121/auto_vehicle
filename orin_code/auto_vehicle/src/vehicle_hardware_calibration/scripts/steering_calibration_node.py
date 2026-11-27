#!/usr/bin/env python3
"""Apply the shared hardware steering trim just before the Arduino bridge."""
import copy
import math
import threading

import rospy
from dynamic_reconfigure.server import Server
from geometry_msgs.msg import Twist
from vehicle_hardware_calibration.cfg import HardwareCalibrationConfig


class SteeringCalibrationNode:
    def __init__(self):
        self._lock = threading.Lock()
        self._offset_deg = 0.0
        self._publisher = rospy.Publisher(
            rospy.get_param('~output_topic', '/cmd_ll_ctrl'),
            Twist, queue_size=1, latch=False)
        self._server = Server(HardwareCalibrationConfig, self._configure)
        self._subscriber = rospy.Subscriber(
            rospy.get_param('~input_topic', '/cmd_ll_ctrl_raw'),
            Twist, self._on_command, queue_size=1, tcp_nodelay=True)

    def _configure(self, config, _level):
        with self._lock:
            offset = float(config['steering_offset_deg'])
            if math.isfinite(offset):
                self._offset_deg = offset
            config['steering_offset_deg'] = self._offset_deg
        return config

    def _on_command(self, message):
        command = copy.deepcopy(message)
        with self._lock:
            command.angular.z += self._offset_deg
        # Match the existing +/-45 degree Arduino/joystick steering limits.
        if command.angular.z > 45.0:
            command.angular.z = 45.0
        elif command.angular.z < -45.0:
            command.angular.z = -45.0
        self._publisher.publish(command)


if __name__ == '__main__':
    rospy.init_node('hardware_calibration')
    node = SteeringCalibrationNode()
    rospy.spin()
