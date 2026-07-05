#!/usr/bin/env python3
# coding=utf8
from __future__ import print_function, division, absolute_import

# ---------- Py ≥1.24 与 ros_numpy 兼容补丁 ----------
import numpy as np
if not hasattr(np, 'float'):
    np.float = np.float64
# -----------------------------------------------------

import copy
import threading
import time

import open3d as o3d
import rospy
import ros_numpy
from geometry_msgs.msg import PoseWithCovarianceStamped, Pose, Point, Quaternion
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2
import tf
import tf.transformations as tft

# ------------------- 全局变量 -------------------
global_map = None
initialized = False
T_map_to_odom = np.eye(4)
cur_odom = None
cur_scan = None
MATCH_RADIUS=50
# ------------------- 工具函数 -------------------
def pose_to_mat(odom_msg):
    """将 geometry_msgs/Odometry → 4×4 变换矩阵"""
    p = odom_msg.pose.pose.position
    q = odom_msg.pose.pose.orientation
    T = tft.quaternion_matrix([q.x, q.y, q.z, q.w])
    T[0, 3], T[1, 3], T[2, 3] = p.x, p.y, p.z
    return T

def msg_to_array(pc_msg):
    pc_array = ros_numpy.numpify(pc_msg)
    xyz = np.stack([pc_array['x'], pc_array['y'], pc_array['z']], axis=-1)
    return xyz

def voxel_down_sample(pcd, voxel_size):
    return pcd.voxel_down_sample(voxel_size)

def registration_at_scale(pc_scan, pc_map, initial, scale):
    result = o3d.pipelines.registration.registration_icp(
        voxel_down_sample(pc_scan, SCAN_VOXEL_SIZE*scale),
        voxel_down_sample(pc_map,  MAP_VOXEL_SIZE*scale),
        1.0*scale, initial,
        o3d.pipelines.registration.TransformationEstimationPointToPoint(),
        o3d.pipelines.registration.ICPConvergenceCriteria(max_iteration=20))
    return result.transformation, result.fitness

def inverse_se3(T):
    Tinv = np.eye(4)
    Tinv[:3, :3] = T[:3, :3].T
    Tinv[:3, 3]  = -Tinv[:3, :3] @ T[:3, 3]
    return Tinv

def publish_point_cloud(pub, header, pc):
    data = np.zeros(len(pc), dtype=[('x', np.float32),
                                    ('y', np.float32),
                                    ('z', np.float32),
                                    ('intensity', np.float32)])
    data['x'], data['y'], data['z'] = pc[:,0], pc[:,1], pc[:,2]
    msg = ros_numpy.msgify(PointCloud2, data)
    msg.header = header
    pub.publish(msg)

# ------------------- 核心流程 -------------------
def crop_global_map_in_FOV(global_map, pose_estimation, cur_odom):
    # 计算 Map→BaseLink
    T_map_to_bl = pose_estimation @ pose_to_mat(cur_odom)
    T_bl_to_map = inverse_se3(T_map_to_bl)

    pts_map = np.asarray(global_map.points)
    pts_h   = np.c_[pts_map, np.ones(len(pts_map))]
    pts_bl  = (T_bl_to_map @ pts_h.T).T  # 转到 BaseLink

    # if FOV > np.pi:  # 环形 LiDAR
    #     indices = np.where((pts_bl[:,0] < FOV_FAR) &
    #                        (np.abs(np.arctan2(pts_bl[:,1], pts_bl[:,0])) < FOV/2))
    # else:           # 仅前半球
    #     indices = np.where((pts_bl[:,0] > 0) &
    #                        (pts_bl[:,0] < FOV_FAR) &
    #                        (np.abs(np.arctan2(pts_bl[:,1], pts_bl[:,0])) < FOV/2))


    x = pts_bl[:, 0]
    y = pts_bl[:, 1]
    # 若想要三维半径就用 r_3d
    r_xy = np.hypot(x, y)        # 平面距离
    mask = (r_xy < MATCH_RADIUS) # 例如 3.0 米

    indices = np.where(mask)
    submap = o3d.geometry.PointCloud()
    submap.points = o3d.utility.Vector3dVector(pts_map[indices])

    # 发布可视化
    header = cur_odom.header
    header.frame_id = 'map'
    publish_point_cloud(pub_submap, header, np.asarray(submap.points)[::10])
    return submap

def global_localization(pose_guess):
    global T_map_to_odom
    if global_map is None or cur_scan is None or cur_odom is None:
        return False

    rospy.loginfo('Global localization by scan-to-map matching...')
    scan_tmp = copy.copy(cur_scan)
    submap   = crop_global_map_in_FOV(global_map, pose_guess, cur_odom)

    #T_coarse,_ = registration_at_scale(scan_tmp, submap, pose_guess, 5)
    #T_refine,fit= registration_at_scale(scan_tmp, submap, T_coarse, 1)
    T_refine,fit= registration_at_scale(scan_tmp, submap, pose_guess, 2)

    rospy.loginfo('fitness={:.3f}'.format(fit))
    if fit > LOCALIZATION_TH:
        T_map_to_odom = T_refine
        # 发布 /map_to_odom
        odo = Odometry()
        xyz  = tft.translation_from_matrix(T_map_to_odom)
        quat = tft.quaternion_from_matrix(T_map_to_odom)
        odo.pose.pose = Pose(Point(*xyz), Quaternion(*quat))
        odo.header.stamp = cur_odom.header.stamp
        odo.header.frame_id = 'map'
        pub_map_to_odom.publish(odo)
        return True
    else:
        rospy.logwarn('Global localization FAILED, fitness={:.3f}'.format(fit))
        return False

# ------------------- 回调函数 -------------------
def initialize_global_map(pc_msg):
    global global_map
    global_map = o3d.geometry.PointCloud()
    # pc_msg.fields[3].name="paper"
    global_map.points = o3d.utility.Vector3dVector(msg_to_array(pc_msg)[:,:3])
    global_map = voxel_down_sample(global_map, MAP_VOXEL_SIZE)
    rospy.loginfo('Global map received.')

def cb_save_cur_odom(msg):      # :contentReference[oaicite:2]{index=2}
    global cur_odom
    cur_odom = msg

def cb_save_cur_scan(pc_msg):   # :contentReference[oaicite:3]{index=3}
    global cur_scan
    pc_msg.header.frame_id = 'camera_init'
    pc_msg.header.stamp = rospy.Time.now()
    pub_pc_in_map.publish(pc_msg)

    # 修正字段顺序并转数组
    pc_msg.fields = [pc_msg.fields[0], pc_msg.fields[1], pc_msg.fields[2],
                     pc_msg.fields[4], pc_msg.fields[5], pc_msg.fields[6],
                     pc_msg.fields[3], pc_msg.fields[7]]
    pts = msg_to_array(pc_msg)
    cur_scan = o3d.geometry.PointCloud()
    cur_scan.points = o3d.utility.Vector3dVector(pts[:,:3])

# ------------------- 后台线程 -------------------
def thread_localization():
    while not rospy.is_shutdown():
        rospy.sleep(1/FREQ_LOCALIZATION)
        global_localization(T_map_to_odom)

# ------------------- 主函数 -------------------
if __name__ == '__main__':
    MAP_VOXEL_SIZE = 0.8
    SCAN_VOXEL_SIZE = 0.8 #0.1
    FREQ_LOCALIZATION = 1 #0.5
    LOCALIZATION_TH   = 0.5 #0.70
    # FOV, FOV_FAR = 3.84, 150
    FOV, FOV_FAR = 5.23, 100

    rospy.init_node('fast_lio_localization')
    rospy.loginfo('Localization Node Inited...')

    # publishers & subscribers
    pub_pc_in_map   = rospy.Publisher('/cur_scan_in_map', PointCloud2, queue_size=1)
    pub_submap      = rospy.Publisher('/submap', PointCloud2, queue_size=1)
    pub_map_to_odom = rospy.Publisher('/map_to_odom', Odometry,     queue_size=1)

    rospy.Subscriber('/cloud_registered', PointCloud2, cb_save_cur_scan, queue_size=1)
    rospy.Subscriber('/Odometry',          Odometry,   cb_save_cur_odom, queue_size=1)

    rospy.logwarn('Waiting for global map...')
    initialize_global_map(rospy.wait_for_message('/map', PointCloud2))

    # 等待初始位姿
    while not initialized:
        rospy.logwarn('Waiting for initial pose...')
        pmsg = rospy.wait_for_message('/initialpose', PoseWithCovarianceStamped)
        if cur_scan is not None:
            initialized = global_localization(pose_to_mat(pmsg))
        else:
            rospy.logwarn('First scan not received yet!')

    rospy.loginfo('Initialize successfully :)')
    threading.Thread(target=thread_localization, daemon=True).start()
    rospy.spin()

