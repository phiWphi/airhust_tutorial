#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""避障桥：订阅避障节点的输出，给主控提供"是否接管 / 该发多少速度"。

主控要做的只有三件事：
    avoid = AvoidBridge()                 # 1. 创建
    avoid.set_target(wx, wy)              # 2. 每个控制周期告诉避障"我要去哪"
    if avoid.active: ... use avoid.vx/vy  # 3. 激活时改用速度控制
"""
import rospy
from geometry_msgs.msg import Twist, Point
from std_msgs.msg import Bool, Float32


class AvoidBridge(object):
    def __init__(self, cmd_topic='/mission/avoid_velocity',
                 active_topic='/mission/avoid_active',
                 dist_topic='/mission/avoid_distance',
                 target_topic='/mission/avoid_target',
                 enable_topic='/mission/avoid_enable'):
        self.active = False
        self.enabled = False        # 避障是否被主控手动打开（未打开时主控不限速）
        self.vx = 0.0
        self.vy = 0.0
        self.distance = float('inf')

        rospy.Subscriber(cmd_topic, Twist, self._cmd_cb, queue_size=1)
        rospy.Subscriber(active_topic, Bool, self._active_cb, queue_size=1)
        rospy.Subscriber(dist_topic, Float32, self._dist_cb, queue_size=1)
        rospy.Subscriber(enable_topic, Bool, self._enable_cb, queue_size=1)
        self._target_pub = rospy.Publisher(target_topic, Point, queue_size=1)

    def _cmd_cb(self, msg):
        self.vx, self.vy = msg.linear.x, msg.linear.y

    def _active_cb(self, msg):
        self.active = bool(msg.data)

    def _enable_cb(self, msg):
        self.enabled = bool(msg.data)

    def _dist_cb(self, msg):
        self.distance = msg.data

    def set_target(self, x, y):
        self._target_pub.publish(Point(x=x, y=y, z=0.0))
