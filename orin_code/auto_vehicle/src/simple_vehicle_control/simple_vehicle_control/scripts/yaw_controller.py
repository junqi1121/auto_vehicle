#!/usr/bin/env python

from math import atan


class YawController(object):
    """Calculate steering angle using Ackermann steering geometry"""

    def __init__(self, wheel_base, steer_ratio, min_speed, max_lat_accel, max_steer_angle):
        """
        Initialize yaw controller

        Args:
            wheel_base: vehicle wheelbase (m)
            steer_ratio: steering ratio (steering wheel angle / tire angle)
            min_speed: minimum speed for angle calculation (m/s)
            max_lat_accel: maximum lateral acceleration (m/s^2)
            max_steer_angle: maximum steering angle (rad)
        """
        self.wheel_base = wheel_base
        self.steer_ratio = steer_ratio
        self.min_speed = min_speed
        self.max_lat_accel = max_lat_accel
        self.min_angle = -max_steer_angle
        self.max_angle = max_steer_angle

    def get_angle(self, radius):
        """
        Calculate steering angle from turning radius

        Args:
            radius: turning radius (m)

        Returns:
            steering angle (rad), clamped to max limits
        """
        angle = atan(self.wheel_base / radius) * self.steer_ratio
        return max(self.min_angle, min(self.max_angle, angle))

    def get_steering(self, linear_velocity, angular_velocity, current_velocity):
        """
        Calculate steering command

        Args:
            linear_velocity: target linear velocity (m/s)
            angular_velocity: target angular velocity (rad/s)
            current_velocity: current vehicle velocity (m/s)

        Returns:
            steering angle command (rad)
        """
        # Adjust angular velocity based on current velocity
        angular_velocity = (current_velocity * angular_velocity / linear_velocity
                           if abs(linear_velocity) > 0.0 else 0.0)

        # Limit angular velocity by maximum lateral acceleration
        if abs(current_velocity) > 0.1:
            max_yaw_rate = abs(self.max_lat_accel / current_velocity)
            angular_velocity = max(-max_yaw_rate, min(max_yaw_rate, angular_velocity))

        # Calculate steering angle from turning radius
        if abs(angular_velocity) > 0.0:
            return self.get_angle(max(current_velocity, self.min_speed) / angular_velocity)
        else:
            return 0.0
