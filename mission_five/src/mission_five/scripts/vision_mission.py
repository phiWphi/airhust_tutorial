#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import rospy
import cv2
import numpy as np
import os

from nav_msgs.msg import Odometry
from sensor_msgs.msg import Image
from std_msgs.msg import Bool
from cv_bridge import CvBridge
from mavros_msgs.msg import State, PositionTarget
from mavros_msgs.srv import CommandBool, SetMode
from ultralytics import YOLO

# ----------------------------------------------------------------------------
# 常量
# ----------------------------------------------------------------------------
MASK_POSITION = 8 + 16 + 32 + 64 + 128 + 256 + 512 + 2048   # 3064：只用位置+yaw
FLIGHT_HEIGHT = 1.2     # 巡航高度 m（任务书要求 1.2 m 悬停 3 s）
SCAN_HEIGHT = 1.1       # 识别时的高度 m
TOL = 0.2              # 到点判据 m
CONF = 0.40
YAW_HOLD = 0.0          # 全程固定机头朝 +x（世界系），避免 yaw 自反馈导致视角自转
V_CRUISE = 2.0         # 巡航限速 m/s（fly_to 每周期最多前进这么多）
V_NEAR = 0.35           # 距目标 2 m 内的减速 m/s
NEAR_DIST = 2.0         # 减速触发距离 m
MODEL_PATH = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                          '..', 'models', 'logo_best.pt')
SPAWN_WORLD = (-9.5, -4.0)
def local(wx, wy):
    """世界坐标 -> mavros 局部坐标。"""
    return wx - SPAWN_WORLD[0], wy - SPAWN_WORLD[1]



QR_XY      = local(3.5, -4.0)      # (13.0, 0.0)
PADS       = [local(5.5, -2.0),    # (15.0, 2.0) 
              local(5.5, -4.0),    # (15.0, 0.0) 
              local(5.5, -6.0)]    # (15.0,-2.0) 
CORRIDOR_IN  = local(-9.5, -7)   # (0.0, -3.0)
CORRIDOR_OUT = local(3.5,  -7)   # (13.0, -3.0)

# 避障手动开关：只有 set_avoid(True) 之后 avoidance_node 才会发速度接管
_avoid_pub = None


def set_avoid(on):
    """手动开/关避障（发 /mission/avoid_enable，latched）。

    avoidance_node 收到 False 时只发 0 速度 + active=false，飞机完全由位置控制。
    想在哪一段用避障，就在那段前后各调一次。
    """
    global _avoid_pub
    if _avoid_pub is None:
        _avoid_pub = rospy.Publisher('/mission/avoid_enable', Bool, queue_size=1, latch=True)
        rospy.sleep(0.2)          # 等 latch 连接建立，避免第一条消息丢失
    _avoid_pub.publish(Bool(data=bool(on)))
    rospy.loginfo('避障开关：%s', '开' if on else '关')

# ----------------------------------------------------------------------------
# 无人机
# ----------------------------------------------------------------------------
class Drone:
    def __init__(self):
        self.x = self.y = self.z = 0.0
        self.yaw = 0.0
        self.state = State()
        rospy.Subscriber('/mavros/state', State, self._state_cb)
        rospy.Subscriber('/mavros/local_position/odom', Odometry, self._odom_cb)
        self.sp_pub = rospy.Publisher('/mavros/setpoint_raw/local', PositionTarget, queue_size=10)
        self.mode_srv = rospy.ServiceProxy('/mavros/set_mode', SetMode)
        self.arm_srv = rospy.ServiceProxy('/mavros/cmd/arming', CommandBool)

        rospy.loginfo('等飞控连接...')
        while not rospy.is_shutdown() and not self.state.connected:
            rospy.sleep(0.2)
        rospy.loginfo('飞控已连接')

    def _state_cb(self, msg):
        self.state = msg

    def _odom_cb(self, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        self.x, self.y, self.z = p.x, p.y, p.z
        self.yaw = np.arctan2(2 * (q.w * q.z + q.x * q.y),
                              1 - 2 * (q.y * q.y + q.z * q.z))

    def publish_setpoint(self, x, y, z, yaw=None):
        sp = PositionTarget()
        sp.header.stamp = rospy.Time.now()
        sp.coordinate_frame = PositionTarget.FRAME_LOCAL_NED
        sp.type_mask = MASK_POSITION
        sp.position.x, sp.position.y, sp.position.z = x, y, z
        sp.yaw = YAW_HOLD if yaw is None else yaw
        self.sp_pub.publish(sp)

    def stream(self, seconds, x=0.0, y=0.0, z=0.0):
        """在 x,y,z 上空连续发 setpoint，持续 seconds 秒（起飞前的预热）。"""
        rate = rospy.Rate(20)
        end = rospy.Time.now() + rospy.Duration(seconds)
        while not rospy.is_shutdown() and rospy.Time.now() < end:
            self.publish_setpoint(x, y, z)
            rate.sleep()

    def set_offboard(self):
        """切 OFFBOARD，切的过程中必须一直发 setpoint（否则会判 offboard 失效）。"""
        rate = rospy.Rate(20)
        while not rospy.is_shutdown() and self.state.mode != 'OFFBOARD':
            self.publish_setpoint(self.x, self.y, self.z)
            resp = self.mode_srv(0, 'OFFBOARD')
            rospy.loginfo('请求 OFFBOARD: %s', resp.mode_sent)
            rate.sleep()
        rospy.loginfo('已进入 OFFBOARD')

    def arm(self):
        rate = rospy.Rate(20)
        while not rospy.is_shutdown() and not self.state.armed:
            self.publish_setpoint(self.x, self.y, self.z)
            resp = self.arm_srv(True)
            rospy.loginfo('解锁: success=%s result=%s', resp.success, resp.result)
            rate.sleep()
        rospy.loginfo('已解锁')

    def fly_to(self, x, y, z, tol=TOL, timeout=120.0):
        """限速追踪飞到 (x,y,z)：每周期从当前位置前进 V_CRUISE*dt，到点返回 True。

        不直接发终点，是为了让 PX4 不会一路加速到 MPC_XY_VEL_MAX，
        给避障留出反应距离；中间点由实测位置推导，飞机被推开也不会出现目标跑飞。
        """
        rate = rospy.Rate(20)
        dt = 0.05
        end = rospy.Time.now() + rospy.Duration(timeout)
        while not rospy.is_shutdown() and rospy.Time.now() < end:
            dx, dy = x - self.x, y - self.y
            dist = (dx * dx + dy * dy) ** 0.5

            v = V_NEAR if dist < NEAR_DIST else V_CRUISE
            step = min(v * dt, dist)
            if dist > 1e-6:
                sx = self.x + step * dx / dist
                sy = self.y + step * dy / dist
            else:
                sx, sy = x, y

            self.publish_setpoint(sx, sy, z)
            err = ((self.x - x) ** 2 + (self.y - y) ** 2 + (self.z - z) ** 2) ** 0.5
            if err < tol:
                rospy.loginfo('到达 (%.1f, %.1f, %.2f)，误差 %.2f', x, y, z, err)
                return True
            rate.sleep()
        rospy.logwarn('飞到 (%.1f, %.1f, %.2f) 超时', x, y, z)
        return False

    def hover(self, seconds):
        rate = rospy.Rate(20)
        end = rospy.Time.now() + rospy.Duration(seconds)
        while not rospy.is_shutdown() and rospy.Time.now() < end:
            self.publish_setpoint(self.x, self.y, self.z)
            rate.sleep()

    def land(self):
        rospy.loginfo('降落')
        self.mode_srv(0, 'AUTO.LAND')
        while not rospy.is_shutdown() and self.state.armed:
            rospy.sleep(0.2)
        rospy.loginfo('已落地')


# ----------------------------------------------------------------------------
# 相机
# ----------------------------------------------------------------------------
class Camera:
    def __init__(self, topic='/usb_cam/image_raw'):
        self.bridge = CvBridge()
        self.latest = None
        rospy.Subscriber(topic, Image, self._cb, queue_size=1)

    def _cb(self, msg):
        try:
            self.latest = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except Exception as e:      # 图像格式异常时不要崩
            rospy.logwarn_throttle(2.0, '图像转换失败: %s', e)

    def wait_frame(self, timeout=5.0):
        """等一帧新图，超时返回 None。"""
        end = rospy.Time.now() + rospy.Duration(timeout)
        while not rospy.is_shutdown() and rospy.Time.now() < end:
            if self.latest is not None:
                frame, self.latest = self.latest, None
                return frame
            rospy.sleep(0.02)
        return None

#---------------------------------------------------------------------------

# ----------------------------------------------------------------------------
# 识别qrcode
# ----------------------------------------------------------------------------
def recognize_qrcode(frame):
    detector = cv2.QRCodeDetector()
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    ok, texts, points, _ = detector.detectAndDecodeMulti(gray)
    if ok and points is not None:
        for text, point in zip(texts, points):
            if text:
                return text
    if not results:
        text, quad, _ = detector.detectAndDecode(gray)
        if text and quad is not None:
            return text
    return None

def scan_qrcode(drone, cam):
    drone.fly_to(drone.x, drone.y, SCAN_HEIGHT)
    drone.hover(0.5)
    frame = cam.wait_frame()
    if frame is None:
        rospy.logwarn('没收到图像')
        return None
    text = recognize_qrcode(frame)    
    if text is None:
        rospy.logwarn("nothing detected!")
        return None
    else:
        rospy.loginfo("At x = %.2f y = %.2f ,detect: [%s]!", drone.x, drone.y, text)
        return text
    
# ----------------------------------------------------------------------------
# 识别：image
# ----------------------------------------------------------------------------
def detect(model, frame):
    result = model.predict(frame, conf=CONF, verbose=False)[0]
    dets = []
    for i in range(len(result.boxes)):
        name = result.names[int(result.boxes.cls[i])]
        conf = float(result.boxes.conf[i])
        x1, y1, x2, y2 = [float(v) for v in result.boxes.xyxy[i]]
        dets.append((name, conf, (x1 + x2) / 2, (y1 + y2) / 2, x2 - x1, y2 - y1))
    dets.sort(key=lambda d: -d[1])
    return dets, result


# ----------------------------------------------------------------------------
# 降到扫描高度，取一帧，识别并打印
# ----------------------------------------------------------------------------
def scan_image(drone, cam, model):
    drone.fly_to(drone.x, drone.y, SCAN_HEIGHT)
    drone.hover(0.5)
    frame = cam.wait_frame()
    if frame is None:
        rospy.logwarn('没收到图像')
        return None

    dets, result = detect(model, frame)
    if not dets:
        rospy.logwarn('nothing detected!')
        return None

    for name, conf, cx, cy, w, h in dets:
        rospy.loginfo('检测到 %-12s conf=%.2f 中心=(%d,%d) 尺寸=%.0fx%.0f',
                      name, conf, cx, cy, w, h)
    rospy.loginfo('At x = %.2f y = %.2f ,detect: [%s]!', drone.x, drone.y, dets[0][0])
    return dets[0][0]


# ----------------------------------------------------------------------------
#主流程
# ----------------------------------------------------------------------------

def main():
    rospy.init_node('vision_mission')
    cam = Camera()
    drone = Drone()
    model = YOLO(MODEL_PATH)
    
    drone.stream(3.0, 0, 0, 0)
    drone.set_offboard()
    drone.arm()
    drone.fly_to(0.0, 0.0, FLIGHT_HEIGHT)
    #drone.hover(3.0)          # 起飞得分项：1.2 m 稳定悬停 3 s
    drone.fly_to(0.0, 2.5, FLIGHT_HEIGHT)
    # ---- 走廊段：手动开避障 ----
    set_avoid(True)
    
    drone.fly_to(7.0, 2.5, FLIGHT_HEIGHT)
    set_avoid(False)        
    # ----------------------------
    drone.fly_to(7.0, -3.0, FLIGHT_HEIGHT)
    drone.fly_to(13.0, -3.0, FLIGHT_HEIGHT)
    drone.fly_to(*QR_XY, FLIGHT_HEIGHT)
    
    
    target = scan_qrcode(drone, cam)
    if target is None:
        rospy.logwarn('没读到二维码，降落')
        drone.land()
        return

    for (px, py) in PADS:
        drone.fly_to(px, py, FLIGHT_HEIGHT)
        name = scan_image(drone, cam, model)
        if name == target:
            rospy.loginfo('找到目标 [%s]，降落', target)
            drone.fly_to(px, py, FLIGHT_HEIGHT, tol=0.1)
            drone.hover(1.0)
            drone.fly_to(px, py, 0.45, tol=0.1)
            drone.hover(1.0)
            drone.land()
            return
        rospy.logwarn('这块是 [%s]，不是目标 [%s]，去下一块', name, target)

    rospy.logwarn('三块都不是目标，降落')
    drone.land()
    


if __name__ == '__main__':
    main()

