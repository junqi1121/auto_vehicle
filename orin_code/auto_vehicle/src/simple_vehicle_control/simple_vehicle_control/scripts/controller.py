#!/usr/bin/env python3

import rospy
from pid import PID
from lowpass_filter import LowPassFilter
from yaw_controller import YawController


class VehicleController(object):
    """Main controller for vehicle throttle, brake, and steering"""

    def __init__(self, vehicle_mass=1736.35, wheel_radius=0.2413, wheel_base=2.8498,
                 steer_ratio=14.8, max_lat_accel=3.0, max_steer_angle=0.4,
                 decel_limit=-5.0, accel_limit=1.0):
        """
        Initialize vehicle controller

        Args:
            vehicle_mass: vehicle mass (kg)
            wheel_radius: wheel radius (m)
            wheel_base: wheelbase (m)
            steer_ratio: steering ratio
            max_lat_accel: maximum lateral acceleration (m/s^2)
            max_steer_angle: maximum steering angle (rad)
            decel_limit: minimum acceleration (m/s^2)
            accel_limit: maximum acceleration (m/s^2)
        """
        # Vehicle parameters
        self.vehicle_mass = vehicle_mass
        self.wheel_radius = wheel_radius
        self.total_mass = vehicle_mass + 13.5 * 2.858  # Add fuel mass

        # Yaw controller for steering
        self.yaw_controller = YawController(
            wheel_base=wheel_base,
            steer_ratio=steer_ratio,
            min_speed=0.1,
            max_lat_accel=max_lat_accel,
            max_steer_angle=max_steer_angle
        )

        # PID controller for throttle
        self.throttle_controller = PID(
            kp=0.1, #0.055,
            ki=0.15, #0.05,
            kd=0.3, #0.055,
            mn=decel_limit,
            mx=accel_limit
        )

        # Low pass filter for velocity
        tau = 0.5
        ts = 0.02
        self.vel_lpf = LowPassFilter(tau, ts)

        # Limits
        self.decel_limit = decel_limit
        self.accel_limit = accel_limit

        self.last_time = rospy.get_time()
        
        self.max_steer_angle = max_steer_angle   # (rad)
        self.steer_ratio     = steer_ratio
        self.wheel_base      = wheel_base

    def control(self, current_vel, linear_vel, angular_vel):
        """
        Calculate throttle, brake, and steering commands

        Args:
            current_vel: current vehicle velocity (m/s)
            linear_vel: target linear velocity (m/s)
            angular_vel: target angular velocity (rad/s)

        Returns:
            (throttle, brake, steering) tuple
        """
        # Filter current velocity
        current_vel = self.vel_lpf.filt(current_vel)

        # Calculate steering angle
        # steering = self.yaw_controller.get_steering(linear_vel, angular_vel, current_vel)
        steering = angular_vel
        # Calculate velocity error
        vel_error = linear_vel - current_vel

        # Calculate sample time
        current_time = rospy.get_time()
        sample_time = current_time - self.last_time
        self.last_time = current_time

        # Clamp sample time to reasonable range
        if sample_time <= 0:
            sample_time = 0.02
        elif sample_time > 1.0:
            sample_time = 0.02

        # Calculate throttle using PID
        throttle = self.throttle_controller.step(vel_error, sample_time)
        brake = 0

        # Stop the vehicle
        if linear_vel == 0.0 and current_vel < 0.1:
            throttle = 0
            brake = 700.0

        # Apply braking if needed
        elif throttle < 0.1 and vel_error < 0:
            throttle = 0
            decel = max(vel_error, self.decel_limit)
            brake = abs(decel) * self.total_mass * self.wheel_radius

        return throttle, brake, steering

    def reset(self):
        """Reset controller state"""
        self.throttle_controller.reset()
        self.last_time = rospy.get_time()
