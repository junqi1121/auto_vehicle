#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import sys
import signal
import can
import rospy
from std_msgs.msg import Float32

def main():
    # ---- ROS params（可在 launch 或 rosparam 设置）----
    chan        = rospy.get_param("~channel", "can0")       # SocketCAN 接口名
    can_id_hex  = rospy.get_param("~target_id", "0x755")     # 目标 CAN ID（字符串或整数都可以）
    byte_index  = int(rospy.get_param("~byte_index", 1))     # 速度所在字节索引（默认 data[1]）
    topic       = rospy.get_param("~topic", "/vehicle/speed_kmh")
    topic_mps   = rospy.get_param("~topic_mps","/vehicle/speed_mps")
    timeout_s   = float(rospy.get_param("~timeout", 0.5))    # recv 超时
    queue_size  = int(rospy.get_param("~queue_size", 10))

    # 解析 target_id
    target_id = int(can_id_hex, 16) if isinstance(can_id_hex, str) else int(can_id_hex)

    rospy.loginfo(f"[can_speed_node] channel={chan}, target_id=0x{target_id:X}, byte_index={byte_index}, topic={topic}")

    # ---- ROS pub ----
    pub_speed = rospy.Publisher(topic, Float32, queue_size=queue_size)
    pub_speed_mps = rospy.Publisher(topic_mps, Float32, queue_size=queue_size)


    # ---- SocketCAN bus ----
    try:
        bus = can.interface.Bus(interface="socketcan", channel=chan)
    except Exception as e:
        rospy.logerr(f"[can_speed_node] Failed to open {chan}: {e}")
        rospy.signal_shutdown(str(e))
        return

    # 只收标准帧 target_id
    bus.set_filters([{"can_id": target_id, "can_mask": 0x7FF, "extended": False}])

    # 退出处理
    running = True
    def _sig_handler(sig, frame):
        nonlocal running
        running = False
    signal.signal(signal.SIGINT, _sig_handler)
    signal.signal(signal.SIGTERM, _sig_handler)

    # 主循环
    rate_hz = rospy.get_param("~spin_hz", 0)  # 0 表示纯事件驱动，不 sleep
    r = rospy.Rate(rate_hz) if rate_hz > 0 else None

    rospy.loginfo("[can_speed_node] started.")
    while not rospy.is_shutdown() and running:
        try:
            msg = bus.recv(timeout=timeout_s)
        except can.CanOperationError as e:
            rospy.logwarn_throttle(5.0, f"[can_speed_node] {e}. Did you run: sudo ip link set {chan} type can bitrate 500000 && sudo ip link set {chan} up ?")
            continue

        if msg is None:
            if r: r.sleep()
            continue

        # 过滤与校验
        if msg.is_extended_id:
            continue
        if msg.arbitration_id != target_id:
            continue
        if msg.dlc <= byte_index:
            rospy.logwarn_throttle(5.0, f"[can_speed_node] DLC={msg.dlc} <= byte_index({byte_index}), skip.")
            continue

        # 解析速度
        try:
            speed_kmh = float(msg.data[byte_index])
            speed_mps = speed_kmh / 3.6
            pub_speed.publish(Float32(data=speed_kmh))
            pub_speed_mps.publish(Float32(data=speed_mps))

        except Exception as ex:
            rospy.logwarn_throttle(5.0, f"[can_speed_node] parse error: {ex}")

        if r: r.sleep()

    try:
        bus.shutdown()
    except Exception:
        pass
    rospy.loginfo("[can_speed_node] stopped.")

if __name__ == "__main__":
    rospy.init_node("can_speed_node")
    try:
        main()
    except rospy.ROSInterruptException:
        sys.exit(0)

