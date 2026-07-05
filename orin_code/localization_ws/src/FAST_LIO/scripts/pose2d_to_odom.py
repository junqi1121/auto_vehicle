#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import math
import rospy
import tf2_ros
import tf.transformations as tft
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Pose, Point, Quaternion, TransformStamped
from nav_msgs.msg import Odometry

def quat_to_euler(q):
    return tft.euler_from_quaternion([q.x, q.y, q.z, q.w])  # roll, pitch, yaw

def quat_from_yaw(yaw):
    q = tft.quaternion_from_euler(0.0, 0.0, yaw)
    return Quaternion(*q)

def normalize_angle(a):
    return math.atan2(math.sin(a), math.cos(a))

class PoseToOdomTF:
    def __init__(self):
        # ---- 参数 ----
        self.in_topic     = rospy.get_param("~in_topic", "/laser_odom_stamped")
        # 输入类型：pose_stamped | pose_with_covariance_stamped
        self.in_type      = rospy.get_param("~in_type", "pose_with_covariance_stamped").lower()
        self.out_odom     = rospy.get_param("~out_odom_topic", "/odom")
        self.parent_frame = rospy.get_param("~parent_frame", "odom")
        self.child_frame  = rospy.get_param("~child_frame", "base_link")
        self.project_2d   = rospy.get_param("~project_2d", True)
        
        # twist 输出坐标系：'child'（惯例，默认）或 'parent'
        self.vel_frame    = rospy.get_param("~vel_frame", "child").lower()
        # 数值微分的最小/最大 dt（秒），超界则视为无效，twist 置零
        self.min_dt       = rospy.get_param("~min_dt", 1e-3)
        self.max_dt       = rospy.get_param("~max_dt", 1.0)

        self.pub = rospy.Publisher(self.out_odom, Odometry, queue_size=1)
        self.br  = tf2_ros.TransformBroadcaster()

        # 上一帧缓存
        self.prev_stamp = None
        self.prev_p = None    # Point
        self.prev_yaw = None  # float (rad)

        # 订阅
        if self.in_type == "pose_with_covariance_stamped":
            rospy.Subscriber(self.in_topic, PoseWithCovarianceStamped, self.cb_posewcs, queue_size=50)
            rospy.loginfo("[pose->odom_tf] Subscribed as PoseWithCovarianceStamped: %s", self.in_topic)
        else:
            rospy.Subscriber(self.in_topic, PoseStamped, self.cb_poses, queue_size=50)
            rospy.loginfo("[pose->odom_tf] Subscribed as PoseStamped: %s", self.in_topic)

        rospy.loginfo("[pose->odom_tf] Publishing odom:%s and TF %s->%s (project_2d=%s, vel_frame=%s)",
                      self.out_odom, self.parent_frame, self.child_frame, self.project_2d, self.vel_frame)

    # ---- 统一发布函数 ----
    def publish_all(self, stamp, position, orientation, cov_in=None):
        # 位置与姿态（可能做 2D 投影）
        p = Point(position.x, position.y, position.z)
        q = Quaternion(orientation.x, orientation.y, orientation.z, orientation.w)

        roll, pitch, yaw = quat_to_euler(q)
        if self.project_2d:
            # 只保留偏航，清零 z/滚俯
            q = quat_from_yaw(yaw)
            p.z = 0.0

        # 计算 twist（数值微分）
        vx = vy = vz = 0.0
        wx = wy = wz = 0.0

        ts = stamp if stamp.to_sec() > 0 else rospy.Time.now()
        if self.prev_stamp is not None and self.prev_p is not None and self.prev_yaw is not None:
            dt = (ts - self.prev_stamp).to_sec()
            if self.min_dt <= dt <= self.max_dt:
                dx = p.x - self.prev_p.x
                dy = p.y - self.prev_p.y
                dz = p.z - self.prev_p.z
                dyaw = normalize_angle(yaw - self.prev_yaw)

                if self.project_2d:
                    # 平面速度：先在 parent_frame 计算线速度
                    vxp = dx / dt
                    vyp = dy / dt
                    vzp = 0.0  # 投影为 2D

                    # 角速度（只算偏航）
                    wxp = 0.0
                    wyp = 0.0
                    wzp = dyaw / dt

                    # 速度输出坐标系
                    if self.vel_frame == "child":
                        # 旋到 child_frame（车体坐标）：R_z(-yaw)
                        c, s = math.cos(yaw), math.sin(yaw)
                        vx =  c * vxp + s * vyp
                        vy = -s * vxp + c * vyp
                        vz =  0.0
                        wx, wy, wz = 0.0, 0.0, wzp
                    else:
                        # 在 parent_frame 直接输出
                        vx, vy, vz = vxp, vyp, vzp
                        wx, wy, wz = wxp, wyp, wzp
                else:
                    # 3D 情况（简单：线速度直接差分；角速度仅用偏航率，若需全 3D，可用四元数对数映射）
                    vxp = dx / dt
                    vyp = dy / dt
                    vzp = dz / dt
                    wzp = dyaw / dt  # 只估计 yaw rate

                    if self.vel_frame == "child":
                        # 旋到 child_frame
                        c, s = math.cos(yaw), math.sin(yaw)
                        vx =  c * vxp + s * vyp
                        vy = -s * vxp + c * vyp
                        vz =  vzp
                        wx, wy, wz = 0.0, 0.0, wzp
                    else:
                        vx, vy, vz = vxp, vyp, vzp
                        wx, wy, wz = 0.0, 0.0, wzp
            # 否则：dt 非法，twist 保持 0

        # TF（父->子）
        t = TransformStamped()
        t.header.stamp = ts
        t.header.frame_id = self.parent_frame
        t.child_frame_id  = self.child_frame
        t.transform.translation.x = p.x
        t.transform.translation.y = p.y
        t.transform.translation.z = p.z
        t.transform.rotation = q
        self.br.sendTransform(t)

        # Odometry
        odom = Odometry()
        odom.header.stamp = ts
        odom.header.frame_id = self.parent_frame
        odom.child_frame_id  = self.child_frame
        odom.pose.pose = Pose(p, q)

        # Pose 协方差
        if cov_in is not None and len(cov_in) == 36:
            odom.pose.covariance = list(cov_in)
            if self.project_2d:
                odom.pose.covariance[14] = min(odom.pose.covariance[14], 1e-6)  # z
                odom.pose.covariance[21] = max(odom.pose.covariance[21], 1e6)   # roll
                odom.pose.covariance[28] = max(odom.pose.covariance[28], 1e6)   # pitch
        else:
            cov = [0.0]*36
            cov[0] = cov[7] = 0.05**2
            cov[14] = 1e-6
            cov[21] = cov[28] = 1e6
            cov[35] = (3.0/180.0*math.pi)**2
            odom.pose.covariance = cov

        # Twist（在 child 或 parent 下）
        odom.twist.twist.linear.x  = vx
        odom.twist.twist.linear.y  = vy
        odom.twist.twist.linear.z  = vz
        odom.twist.twist.angular.x = wx
        odom.twist.twist.angular.y = wy
        odom.twist.twist.angular.z = wz

        # Twist 协方差（简单默认；若你有速度估计器可替换）
        tcov = [0.0]*36
        # 线速度
        tcov[0] = tcov[7] = (0.2**2)      # vx, vy 方差
        tcov[14] = (0.5**2)               # vz
        # 角速度
        tcov[21] = tcov[28] = (0.5**2)    # wx, wy
        tcov[35] = (3.0*math.pi/180.0)**2 # wz ~ 3 deg/s
        odom.twist.covariance = tcov

        self.pub.publish(odom)

        # 更新缓存
        self.prev_stamp = ts
        self.prev_p = Point(p.x, p.y, p.z)
        self.prev_yaw = math.atan2(2.0*(q.w*q.z + q.x*q.y),
                                   1.0 - 2.0*(q.y*q.y + q.z*q.z))  # 与上面的 yaw 一致

    # ---- 回调：PoseStamped ----
    def cb_poses(self, msg: PoseStamped):
        self.publish_all(msg.header.stamp, msg.pose.position, msg.pose.orientation, cov_in=None)

    # ---- 回调：PoseWithCovarianceStamped ----
    def cb_posewcs(self, msg: PoseWithCovarianceStamped):
        self.publish_all(msg.header.stamp, msg.pose.pose.position, msg.pose.pose.orientation,
                         cov_in=msg.pose.covariance)

def main():
    rospy.init_node("pose_to_odom_tf")
    PoseToOdomTF()
    rospy.spin()

if __name__ == "__main__":
    main()

