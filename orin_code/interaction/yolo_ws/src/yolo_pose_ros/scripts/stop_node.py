#!/usr/bin/env python3
"""接收挥手停止信号，在信号从 false 变为 true 时输出停下。"""

import rospy
from std_msgs.msg import Bool


class StopNode:
    def __init__(self):
        self.stopped = False
        self.subscriber = rospy.Subscriber(
            "/pose_stop", Bool, self.on_stop, queue_size=1)

    def on_stop(self, msg):
        stopped = msg.data
        if stopped and not self.stopped:
            rospy.loginfo("停下")
        self.stopped = stopped


if __name__ == "__main__":
    rospy.init_node("stop")
    node = StopNode()
    rospy.spin()
