#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""一键启动用的主控入口：等仿真就绪后再拉起 mission_control。

为什么需要它：roslaunch 里仿真、感知、避障和主控是同时启动的，
PX4/MAVROS/Gazebo 还没就绪时主控会抢跑（切 OFFBOARD 失败）。

为什么用 runpy 而不是 import：
catkin_install_python 在 devel/lib/<pkg>/ 下生成的是“relay 脚本”（把源码
exec 进本地字典），import 这种 relay 得到的是空模块
（AttributeError: module 'mission_control' has no attribute 'main'）。
所以这里直接按源码路径以 __main__ 身份运行，效果等同于 rosrun。

等待时长可用环境变量 MISSION_DELAY 覆盖（launch 的 mission_delay 参数会写它）。
手动分终端调试时仍然直接用：rosrun mission_five mission_control.py
"""
import os
import runpy
import time

import rospkg

DELAY = float(os.environ.get("MISSION_DELAY", "25"))


if __name__ == "__main__":
    time.sleep(DELAY)
    pkg_dir = rospkg.RosPack().get_path("mission_five")
    script = os.path.join(pkg_dir, "scripts", "mission_control.py")
    runpy.run_path(script, run_name="__main__")
