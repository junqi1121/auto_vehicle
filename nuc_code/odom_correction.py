from __future__ import print_function, division, absolute_import

import copy
import _thread
import time

import rospy
from geometry_msgs.msg import PoseWithCovarianceStamped, Pose, Point, Quaternion
from nav_msgs.msg import Odometry
import numpy as np
import tf
import tf.transformations

# --- 全局变量 ---
T_body_to_base_link = np.eye(4) # imu->base_link
T_body_to_base_link[:3, 3] = np.array([0.0, 0.0, -0.768])
T_base_link_to_front_link = np.eye(4) 
T_base_link_to_front_link [:3, 3] = np.array([2.9, 0.0, 0.0]) ###change number
last_raw_odom = None
T_odom_to_base_link = np.eye(4)
fast_lio_odom = None
odom_received = False
localization_received = False
T_map_to_base_link = np.eye(4)
last_logged_T_map_to_front_link= None
#log_file_path = None   # <--- 新增：日志文件路径
# br = None   # TF broadcaster


def pose_to_mat(pose_msg):
    return np.matmul(
        tf.listener.xyz_to_mat44(pose_msg.pose.pose.position),
        tf.listener.xyzw_to_mat44(pose_msg.pose.pose.orientation),
    )

def inverse_se3(trans):
    trans_inverse = np.eye(4)
    # R
    trans_inverse[:3, :3] = trans[:3, :3].T
    # t
    trans_inverse[:3, 3] = -np.matmul(trans[:3, :3].T, trans[:3, 3])
    return trans_inverse

def save_last_raw_odom(odom_msg):
    global last_raw_odom, T_odom_to_base_link, odom_received
    last_raw_odom = odom_msg
    T_odom_to_base_link = pose_to_mat(last_raw_odom)
    odom_received = True  # Mark that /odom message has been received

    if localization_received == True:
        T_base_link_to_odom = inverse_se3(T_odom_to_base_link)
        T_map_to_odom = np.matmul(T_map_to_base_link, T_base_link_to_odom)
        xyz  = tf.transformations.translation_from_matrix(T_map_to_odom)   # → [x, y, z]
        quat = tf.transformations.quaternion_from_matrix(T_map_to_odom)    # → [qx, qy, qz, qw]

        odom_out = Odometry()
        odom_out.header.stamp = last_raw_odom.header.stamp
        odom_out.header.frame_id = "map"   # 父坐标系
        odom_out.child_frame_id = "odom"   # 子坐标系

        odom_out.pose.pose.position    = Point(*xyz)
        odom_out.pose.pose.orientation = Quaternion(*quat)

        pub_map_to_odom.publish(odom_out)

        br.sendTransform(
            (xyz[0], xyz[1], xyz[2]),
            quat,                                    # 直接用 [qx, qy, qz, qw]
            last_raw_odom.header.stamp,
            "odom",                                  # child frame
            "map"                                    # parent frame
        )
        rospy.logwarn("map to odom sent")
    else:
        rospy.logwarn("no /localization message! Return!")



# def odom_correction(odom_msg):
#     global fast_lio_odom, localization_received, T_map_to_base_link
#     fast_lio_odom = odom_msg
    
#     T_map_to_body = pose_to_mat(fast_lio_odom)
#     T_map_to_base_link = np.matmul(T_map_to_body, T_body_to_base_link)
#     localization_received = True
#     # T_base_link_to_odom = inverse_se3(T_odom_to_base_link)
#     # T_map_to_odom = np.matmul(T_map_to_base_link, T_base_link_to_odom)
#     # xyz  = tf.transformations.translation_from_matrix(T_map_to_odom)   # → [x, y, z]
#     # quat = tf.transformations.quaternion_from_matrix(T_map_to_odom)    # → [qx, qy, qz, qw]

#     # odom_out = Odometry()
#     # odom_out.header.stamp = fast_lio_odom.header.stamp
#     # odom_out.header.frame_id = "map"   # 父坐标系
#     # odom_out.child_frame_id = "odom"   # 子坐标系

#     # odom_out.pose.pose.position    = Point(*xyz)
#     # odom_out.pose.pose.orientation = Quaternion(*quat)

#     # pub_map_to_odom.publish(odom_out)
    
#     # br.sendTransform(
#     #     (xyz[0], xyz[1], xyz[2]),
#     #     quat,                                    # 直接用 [qx, qy, qz, qw]
#     #     fast_lio_odom.header.stamp,
#     #     "odom",                                  # child frame
#     #     "map"                                    # parent frame
#     # )

def odom_correction(odom_msg):
    global fast_lio_odom, localization_received, T_map_to_base_link
    global log_file_path, last_logged_T_map_to_front_link

    fast_lio_odom = odom_msg
    
    T_map_to_body = pose_to_mat(fast_lio_odom)
    T_map_to_base_link = np.matmul(T_map_to_body, T_body_to_base_link)
    T_map_to_front_link = np.matmul(T_map_to_base_link, T_base_link_to_front_link)
    localization_received = True

    # -------- 新增：距离阈值判断 + 条件写日志 --------
    try:
        # 当前的时间戳（秒）
        stamp = fast_lio_odom.header.stamp.to_sec()

        # 当前的平移 & 四元数
        xyz  = tf.transformations.translation_from_matrix(T_map_to_front_link)   # [x, y, z]
        quat = tf.transformations.quaternion_from_matrix(T_map_to_front_link)    # [qx, qy, qz, qw]

        # 计算是否需要写入：与上一次写入的 T_map_to_front_link 比较
        need_log = False

        if last_logged_T_map_to_front_link is None:
            # 从未写入过，第一帧直接写
            need_log = True
        else:
            prev_xyz = tf.transformations.translation_from_matrix(last_logged_T_map_to_front_link)
            dist = np.linalg.norm(xyz - prev_xyz)

            # 你要的条件：距离大于 0.99 m 才写入
            if dist > 0.99:
                need_log = True
            else:
                need_log = False

        if need_log:
            # 一行： timestamp x y z qx qy qz qw
            line = "{:.6f} {:.6f} {:.6f} {:.6f} {:.6f} {:.6f} {:.6f} {:.6f}\n".format(
                stamp,
                xyz[0], xyz[1], xyz[2],
                quat[0], quat[1], quat[2], quat[3]
            )

            if log_file_path is not None:
                with open(log_file_path, "a") as f:
                    f.write(line)

                # 关键：把“上一次写入的 T_map_to_front_link”更新为当前的
                last_logged_T_map_to_front_link = T_map_to_front_link.copy()

                rospy.loginfo("Logged T_map_to_front_link, dist check passed.")
            else:
                rospy.logwarn("log_file_path is None, cannot write map_to_base_link log")
        else:
            # 距离小于等于 0.99 m，跳过
            rospy.logdebug("Skip logging, dist <= 0.99 m")

    except Exception as e:
        rospy.logwarn("Failed to write T_map_to_front_link log: %s", str(e))
    # -------- 新增部分结束 --------




def check_messages_received():
    # Periodically check if both /odom and /localization have been received
    rospy.Timer(rospy.Duration(1), message_check_timer)


def message_check_timer(event):
    if not odom_received:
        rospy.logwarn("Still no /odom message received!")
    if not localization_received:
        rospy.logwarn("Still no /localization message received!")


if __name__ == '__main__':

    rospy.init_node('odom_correction')
    rospy.loginfo('correction begin...')

    # publisher: 这个名字建议改成 /map_to_odom 更直观
    global pub_map_to_odom, br, log_file_path

    log_file_path = rospy.get_param("~log_file",
                                "/home/ubuntu/map_to_base_link_log.txt")
    rospy.loginfo("Logging map_to_base_link to: %s", log_file_path)

    # publisher
    pub_map_to_odom = rospy.Publisher('/map_to_odom_correct', Odometry, queue_size=1)

    br = tf.TransformBroadcaster()
    
    rospy.Subscriber('/odom', Odometry, save_last_raw_odom, queue_size=1)
    rospy.Subscriber('/localization', Odometry, odom_correction, queue_size=1)

    # Start checking if messages are received
    check_messages_received()

    rospy.loginfo('correct successfully!!!!!!')
    rospy.loginfo('')

    rospy.spin()
