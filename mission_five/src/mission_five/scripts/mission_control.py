#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""关5 主控入口：在不改动 vision_mission.py 的前提下，把避障接进来。

做法：import 用户原来的 vision_mission.py，给它 Drone 打两个补丁：
    1) 新增 publish_velocity()：速度 xy + 高度 z 的 PositionTarget
    2) 替换 fly_to()：每周期把当前航点发给避障节点；避障激活时改发速度，否则照旧发位置

好处：视觉识别、状态机、降落逻辑仍然全在 vision_mission.py 里；
避障只通过 /mission/avoid_* 话题参与，换成别的算法也不用动主控。

用法：
    rosrun mission_five mission_control.py
"""
import os
import sys

import rospy

HERE = os.path.dirname(os.path.abspath(__file__))
if HERE not in sys.path:
    sys.path.insert(0, HERE)

from avoid_bridge import AvoidBridge

# 速度 xy + 高度 z 的掩码（忽略 px,py / 加速度 / yaw_rate，保留 pz 与 vx,vy）
MASK_VELOCITY = 1 + 2 + 32 + 64 + 128 + 256 + 512 + 2048

_avoid = None


def _get_bridge():
    """第一次调用时创建（此时 rospy 已由 vision_mission.main() 初始化）。"""
    global _avoid
    if _avoid is None:
        _avoid = AvoidBridge()
    return _avoid


def _publish_velocity(self, vx, vy, z, yaw=None):
    """速度控制：xy 走速度、z 走位置；yaw 固定成 YAW_HOLD，不让机头跟着漂。"""
    import vision_mission as vm
    sp = vm.PositionTarget()
    sp.header.stamp = rospy.Time.now()
    sp.coordinate_frame = vm.PositionTarget.FRAME_LOCAL_NED
    sp.type_mask = MASK_VELOCITY
    sp.position.z = z
    sp.velocity.x = vx
    sp.velocity.y = vy
    sp.yaw = vm.YAW_HOLD if yaw is None else yaw
    self.sp_pub.publish(sp)


def _fly_to(self, x, y, z, tol=None, timeout=120.0, use_avoid=True):
    """限速追踪版 fly_to：

    1) 每周期从**实测位置**朝目标前进 v*dt，只把中间点作为位置设定点，
       长距离也不会冲到 MPC_XY_VEL_MAX（5 m/s），给避障留反应时间；
    2) 避障 active 时改发速度，中间点用实测位置推导，所以不会“目标跑飞”；
    3) 距目标 NEAR_DIST 内自动减速，末段更稳。
    """
    import vision_mission as vm

    tol = vm.TOL if tol is None else tol
    avoid = _get_bridge() if use_avoid else None

    rate = rospy.Rate(20)
    dt = 0.05
    end = rospy.Time.now() + rospy.Duration(timeout)
    while not rospy.is_shutdown() and rospy.Time.now() < end:
        # 只有避障被主控手动打开（/mission/avoid_enable=true）才限速；
        # 避障没启动时把终点直接交给 PX4，飞得快、也不做“中间点追踪”。
        limited = use_avoid and avoid.enabled

        if limited:
            dx, dy = x - self.x, y - self.y
            dist = (dx * dx + dy * dy) ** 0.5

            v = vm.V_NEAR if dist < vm.NEAR_DIST else vm.V_CRUISE
            step = min(v * dt, dist)
            if dist > 1e-6:
                sx = self.x + step * dx / dist
                sy = self.y + step * dy / dist
            else:
                sx, sy = x, y

            avoid.set_target(x, y)          # 避障始终朝最终目标算绕行
            if avoid.active:
                self.publish_velocity(avoid.vx, avoid.vy, z)
            else:
                self.publish_setpoint(sx, sy, z)
        else:
            if use_avoid:
                avoid.set_target(x, y)      # 保持目标同步；节点未启用时它不会接管
            self.publish_setpoint(x, y, z)  # 直发终点：不设速，交给 PX4 自己飞

        err = ((self.x - x) ** 2 + (self.y - y) ** 2 + (self.z - z) ** 2) ** 0.5
        if err < tol:
            rospy.loginfo('到达 (%.1f, %.1f, %.2f)，误差 %.2f', x, y, z, err)
            return True
        rate.sleep()

    rospy.logwarn('飞到 (%.1f, %.1f, %.2f) 超时', x, y, z)
    return False


def main():
    # vision_mission.py 已经复制到本包 scripts/ 里，同目录导入（相对路径）
    import vision_mission as vm

    vm.Drone.publish_velocity = _publish_velocity
    vm.Drone.fly_to = _fly_to

    # 注意：这里不能打日志——rospy 还没 init_node（vm.main() 里才初始化）
    vm.main()


if __name__ == '__main__':
    main()
