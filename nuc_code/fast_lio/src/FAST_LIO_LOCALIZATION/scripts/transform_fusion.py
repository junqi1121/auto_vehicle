#!/usr/bin/env python3
# coding=utf-8

from __future__ import print_function, division, absolute_import

import copy
import threading
import time

import numpy as np
import rospy
import tf
import tf.transformations as tft
from geometry_msgs.msg import Pose, Point, Quaternion
from nav_msgs.msg import Odometry

cur_odom_to_baselink = None
cur_map_to_odom = None

def pose_to_mat(pose_msg):
    p = pose_msg.pose.pose.position
    q = pose_msg.pose.pose.orientation
    T = tft.quaternion_matrix([q.x, q.y, q.z, q.w])
    T[0, 3], T[1, 3], T[2, 3] = p.x, p.y, p.z
    return T

def transform_fusion():
    global cur_odom_to_baselink, cur_map_to_odom
    br = tf.TransformBroadcaster()

    while not rospy.is_shutdown():
        time.sleep(1 / FREQ_PUB_LOCALIZATION)

        odom_msg = copy.copy(cur_odom_to_baselink)
        T_map_to_odom = pose_to_mat(cur_map_to_odom) if cur_map_to_odom else np.eye(4)

        br.sendTransform(tft.translation_from_matrix(T_map_to_odom),
                         tft.quaternion_from_matrix(T_map_to_odom),
                         rospy.Time.now(),
                         'camera_init', 'map')

        if odom_msg is not None:
            localization = Odometry()
            T_odom_to_baselink = pose_to_mat(odom_msg)
            T_map_to_baselink = T_map_to_odom.dot(T_odom_to_baselink)

            xyz  = tft.translation_from_matrix(T_map_to_baselink)
            quat = tft.quaternion_from_matrix(T_map_to_baselink)
            localization.pose.pose = Pose(Point(*xyz), Quaternion(*quat))
            localization.twist     = odom_msg.twist
            localization.header.stamp = odom_msg.header.stamp
            localization.header.frame_id = 'map'
            localization.child_frame_id  = 'body'
            pub_localization.publish(localization)

def cb_save_cur_odom(msg):
    global cur_odom_to_baselink
    cur_odom_to_baselink = msg

def cb_save_map_to_odom(msg):
    global cur_map_to_odom
    cur_map_to_odom = msg

if __name__ == '__main__':
    FREQ_PUB_LOCALIZATION = 50  # Hz

    rospy.init_node('transform_fusion')
    rospy.loginfo('Transform Fusion Node Inited...')

    rospy.Subscriber('/Odometry',      Odometry, cb_save_cur_odom,     queue_size=1)
    rospy.Subscriber('/map_to_odom',   Odometry, cb_save_map_to_odom,  queue_size=1)

    pub_localization = rospy.Publisher('/localization', Odometry, queue_size=1)

    threading.Thread(target=transform_fusion, daemon=True).start()
    rospy.spin()

