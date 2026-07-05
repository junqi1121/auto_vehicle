#!/usr/bin/env python3
import rospy
from geometry_msgs.msg import Twist
from std_msgs.msg import Float32
from controller import VehicleController


class VehicleControlNode(object):
    """ROS node for vehicle control with Twist(cmd_ll_ctrl) output:
       - linear.x: >0 throttle DAC (0..100), <0 brake level (0..100)
       - angular.z: steering (-100..100)
    """

    def __init__(self):
        rospy.init_node('vehicle_control_node')

        # Initialize controller with vehicle parameters
        self.controller = VehicleController(
            vehicle_mass=rospy.get_param('~vehicle_mass', 1736.35),
            wheel_radius=rospy.get_param('~wheel_radius', 0.2413),
            wheel_base=rospy.get_param('~wheel_base', 2.9),
            steer_ratio=rospy.get_param('~steer_ratio', 12),
            max_lat_accel=rospy.get_param('~max_lat_accel', 3.0),
            max_steer_angle=rospy.get_param('~max_steer_angle', 0.785398),
            decel_limit=rospy.get_param('~decel_limit', -5.0),
            accel_limit=rospy.get_param('~accel_limit', 1.0)
        )

        # Publisher: only low-level control Twist
        self.cmd_ll_ctrl_pub = rospy.Publisher("~/cmd_ll_ctrl_auto", Twist, queue_size=10)

        # State variables
        self.current_vel = 0.0         # m/s
        self.linear_vel_cmd = 0.0      # target m/s
        self.angular_vel_cmd = 0.0     # target rad/s



        # Subscribers
        rospy.Subscriber('/cmd_vel_auto', Twist, self.cmd_vel_callback)
        rospy.Subscriber('/vehicle/speed_kmh', Float32, self.current_vel_callback)

        rospy.loginfo("Vehicle control node started (publishing ~/cmd_ll_ctrl_auto)")
        self.loop()

    @staticmethod
    def _clip(x, lo, hi):
        return lo if x < lo else (hi if x > hi else x)

    def loop(self):
        """Main control loop at 50 Hz"""
        rate = rospy.Rate(50)
        # print("test~~~~~~~~~~~~~~~~")

        # Shortcuts to controller params (用于归一化换算)
        accel_lim = float(self.controller.accel_limit)                       # >0
        decel_lim_abs = float(abs(self.controller.decel_limit))              # >0
        max_steer = float(self.controller.max_steer_angle)

        total_mass = float(self.controller.total_mass)
        wheel_radius = float(self.controller.wheel_radius)

        while not rospy.is_shutdown():
            # 1) 让控制器计算纵向/横向原始指令
            throttle, brake_torque, steering = self.controller.control(
                self.current_vel,
                self.linear_vel_cmd,
                self.angular_vel_cmd
            )

            # 2) 归一化 -> DAC/百分比区间
            # 2.1 throttle -> 0..100
            if accel_lim <= 1e-6:
                throttle_level = 0.0
            else:
                throttle = max(0.0, float(throttle))  # 只取正向加速部分
                throttle_level = 100.0 * self._clip(throttle / accel_lim, 0.0, 1.0)

            # 2.2 brake (原始是扭矩) -> 先还原到 decel，再映射 0..100
            if brake_torque > 0.0 and total_mass > 1e-6 and wheel_radius > 1e-6 and decel_lim_abs > 1e-6:
                decel = float(brake_torque) / (total_mass * wheel_radius)   # m/s^2
                brake_level = 100.0 * self._clip(decel / decel_lim_abs, 0.0, 1.0)
            else:
                brake_level = 0.0

            # 2.3 steering(rad) -> -100..100
            # if max_steer <= 1e-6:
            #     steer_level = 0.0
            # else:
            #     steer_level = 100.0 * self._clip(steering_rad / max_steer, -1.0, 1.0)

            # 3) 组装 Twist 输出（优先刹车：一旦有 brake_level>0，就输出负值）
            cmd_msg = Twist()
            if brake_level > 0.0:
                cmd_msg.linear.x = -brake_level          # 刹车：负号
            else:
                cmd_msg.linear.x = throttle_level        # 油门：正数（DAC 0..100）

            cmd_msg.angular.z = steering              # 转向：-100..100

            # 4) 发布
            self.cmd_ll_ctrl_pub.publish(cmd_msg)

            rate.sleep()

    def cmd_vel_callback(self, msg: Twist):
        """/cmd_vel 输入：期望线/角速度"""
        self.linear_vel_cmd = msg.linear.x
        self.angular_vel_cmd = msg.angular.z

    def current_vel_callback(self, msg: Float32):
    # km/h -> m/s
        self.current_vel = msg.data * (1000.0 / 3600.0)



if __name__ == '__main__':
    try:
        node = VehicleControlNode()
    except rospy.ROSInterruptException:
        pass
