"""
gimbal_tracker - tracker_node

[동작 흐름]
  1. USB 웹캠 영상 수신
  2. 색상 추적 → 피사체 오차(dx, dy) 계산
  3. 오차 방향에 따라 서보 명령 결정 (p/P/t/T)
  4. Arduino에서 현재 서보 각도 수신
  5. 임계각 초과 여부 판단 → 베이스 명령 결정 (F/B/L/R/S)
  6. C 인터페이스(ctypes)로 명령 전송

[C 인터페이스 사용 이유]
  Python UTF-8 멀티바이트 ↔ Arduino 1바이트 char 불일치 문제를
  C의 uint8_t(명시적 1바이트)로 통일해서 해결

Subscribe: /camera/image_raw (sensor_msgs/Image)
Publish  : /current_cmd     (std_msgs/String) ← gimbal_odom 방향 판단용
"""

import os
import ctypes
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import String
from cv_bridge import CvBridge
import cv2
import numpy as np

# ---- C 인터페이스 로드 ----
_lib_dir = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', 'lib')
_lib = ctypes.CDLL(os.path.join(_lib_dir, 'libserial_interface.so'))

_lib.serial_open.restype        = ctypes.c_int
_lib.serial_open.argtypes       = [ctypes.c_char_p, ctypes.c_int]
_lib.serial_close.argtypes      = [ctypes.c_int]
_lib.serial_send_cmd.restype    = ctypes.c_int
_lib.serial_send_cmd.argtypes   = [ctypes.c_int, ctypes.c_uint8]
_lib.serial_read_angles.restype = ctypes.c_int
_lib.serial_read_angles.argtypes= [ctypes.c_int, ctypes.POINTER(ctypes.c_int), ctypes.POINTER(ctypes.c_int)]
_lib.serial_wait_ready.restype  = ctypes.c_int
_lib.serial_wait_ready.argtypes = [ctypes.c_int, ctypes.c_int]

# ---- 설정 ----
SERIAL_PORT = '/dev/ttyACM0'
BAUD_RATE   = 115200

# 서보 PWM 임계각 (analogWrite 기준값, 실측 후 조정)
PAN_MID   = 187
TILT_MID  = 187
PAN_LIMIT  = 30   # 중앙 기준 ±30 초과 시 베이스 회전
TILT_LIMIT = 20   # 중앙 기준 +20 초과 시 (카메라 위를 봄) 베이스 후진

# 색상 추적 설정
COLOR_TOL_H   = 10
COLOR_TOL_S   = 60
COLOR_TOL_V   = 60
MIN_BLOB_AREA = 300
MAX_PREDICT   = 15


class ColorTracker:
    def __init__(self):
        self.top_hsv = self.bottom_hsv = None
        self.last_center   = None
        self.last_velocity = (0, 0)
        self.last_height   = None
        self.lost_frames   = 0

    def initialize(self, frame, bbox):
        x, y, w, h = bbox
        hsv = cv2.cvtColor(frame[y:y+h, x:x+w], cv2.COLOR_BGR2HSV)
        self.top_hsv    = hsv[:h//2].reshape(-1, 3).mean(axis=0)
        self.bottom_hsv = hsv[h//2:].reshape(-1, 3).mean(axis=0)
        self.last_center = (x + w//2, y + h//2)
        self.last_height = h
        self.lost_frames = 0

    def track(self, frame):
        if self.top_hsv is None:
            return 'S', None, None
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        top_blobs    = self._find_blobs(self._mask(hsv, self.top_hsv))
        bottom_blobs = self._find_blobs(self._mask(hsv, self.bottom_hsv))
        match = self._match(top_blobs, bottom_blobs)
        if match:
            cx, cy = match
            if self.last_center:
                self.last_velocity = (cx - self.last_center[0], cy - self.last_center[1])
            self.last_center = (cx, cy)
            self.lost_frames = 0
            return 'T', cx, cy
        self.lost_frames += 1
        if self.lost_frames > MAX_PREDICT or not self.last_center:
            return 'S', None, None
        pcx = self.last_center[0] + self.last_velocity[0] * self.lost_frames
        pcy = self.last_center[1] + self.last_velocity[1] * self.lost_frames
        return 'P', pcx, pcy

    def _mask(self, hsv, target):
        lo = np.clip([target[0]-COLOR_TOL_H, target[1]-COLOR_TOL_S, target[2]-COLOR_TOL_V],
                     [0,0,0], [179,255,255]).astype(np.uint8)
        hi = np.clip([target[0]+COLOR_TOL_H, target[1]+COLOR_TOL_S, target[2]+COLOR_TOL_V],
                     [0,0,0], [179,255,255]).astype(np.uint8)
        return cv2.inRange(hsv, lo, hi)

    def _find_blobs(self, mask):
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        return [cv2.boundingRect(c) for c in contours if cv2.contourArea(c) >= MIN_BLOB_AREA]

    def _match(self, top_blobs, bottom_blobs):
        best, best_area = None, 0
        for (tx, ty, tw, th) in top_blobs:
            for (bx, by, bw, bh) in bottom_blobs:
                if (abs((ty+th) - by) < th*0.5 and
                        abs((tx+tw/2) - (bx+bw/2)) < tw*0.7):
                    x = min(tx, bx)
                    w = max(tx+tw, bx+bw) - x
                    h = (by+bh) - ty
                    if w*h > best_area:
                        best_area = w*h
                        best = (x+w//2, ty+h//2)
        return best


class TrackerNode(Node):
    def __init__(self):
        super().__init__('tracker_node')
        self.bridge  = CvBridge()
        self.tracker = ColorTracker()
        self.initialized = False

        # C 인터페이스로 시리얼 연결
        self.fd = _lib.serial_open(SERIAL_PORT.encode(), BAUD_RATE)
        if self.fd < 0:
            self.get_logger().error(f'시리얼 포트 열기 실패: {SERIAL_PORT}')
        else:
            _lib.serial_wait_ready(self.fd, 5)
            self.get_logger().info(f'Arduino 연결 완료: {SERIAL_PORT}')

        self.sub = self.create_subscription(
            Image, '/camera/image_raw', self.image_cb, 10)
        self.cmd_pub = self.create_publisher(String, '/current_cmd', 10)

        self.get_logger().info('tracker_node 시작')

    def image_cb(self, msg):
        frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        h, w  = frame.shape[:2]

        # 최초 ROI 선택
        if not self.initialized:
            self.get_logger().info('ROI 선택 후 Enter/Space')
            bbox = cv2.selectROI('select target', frame, fromCenter=False)
            cv2.destroyWindow('select target')
            self.tracker.initialize(frame, bbox)
            self.initialized = True
            return

        status, cx, cy = self.tracker.track(frame)

        if status == 'S':
            self._send('S')
            return

        # 오차 방향으로 서보 명령 결정
        dx = cx - w / 2
        dy = cy - h / 2
        if dx > 10:
            self._send('p')   # 팬 오른쪽 +1
        elif dx < -10:
            self._send('P')   # 팬 왼쪽 -1
        if dy < -10:
            self._send('t')   # 틸트 위 +1
        elif dy > 10:
            self._send('T')   # 틸트 아래 -1

        # Arduino에서 현재 각도 수신 → 임계각 판단
        pan  = ctypes.c_int(0)
        tilt = ctypes.c_int(0)
        if _lib.serial_read_angles(self.fd, ctypes.byref(pan), ctypes.byref(tilt)) == 0:
            self._check_threshold(pan.value, tilt.value)
        else:
            self._send('S')

    def _check_threshold(self, pan, tilt):
        """임계각 초과 시 베이스 이동, 서보 중앙 복귀"""
        if pan > PAN_MID + PAN_LIMIT:
            self._send('R')
            self._recenter_pan()
        elif pan < PAN_MID - PAN_LIMIT:
            self._send('L')
            self._recenter_pan()
        elif tilt > TILT_MID + TILT_LIMIT:
            # 카메라가 위를 봄 = 피사체가 너무 가까움 → 후진
            self._send('B')
            self._recenter_tilt()
        else:
            self._send('S')

    def _recenter_pan(self):
        # 서보를 중앙(PAN_MID)으로 복귀
        pan = ctypes.c_int(0)
        tilt = ctypes.c_int(0)
        _lib.serial_read_angles(self.fd, ctypes.byref(pan), ctypes.byref(tilt))
        while pan.value > PAN_MID + 2:
            self._send('P')
            _lib.serial_read_angles(self.fd, ctypes.byref(pan), ctypes.byref(tilt))
        while pan.value < PAN_MID - 2:
            self._send('p')
            _lib.serial_read_angles(self.fd, ctypes.byref(pan), ctypes.byref(tilt))

    def _recenter_tilt(self):
        pan = ctypes.c_int(0)
        tilt = ctypes.c_int(0)
        _lib.serial_read_angles(self.fd, ctypes.byref(pan), ctypes.byref(tilt))
        while tilt.value > TILT_MID + 2:
            self._send('T')
            _lib.serial_read_angles(self.fd, ctypes.byref(pan), ctypes.byref(tilt))
        while tilt.value < TILT_MID - 2:
            self._send('t')
            _lib.serial_read_angles(self.fd, ctypes.byref(pan), ctypes.byref(tilt))

    def _send(self, cmd: str):
        """C 인터페이스로 1바이트 명령 전송 + /current_cmd publish"""
        if self.fd >= 0:
            _lib.serial_send_cmd(self.fd, ctypes.c_uint8(ord(cmd[0])))
        msg = String()
        msg.data = cmd[0]
        self.cmd_pub.publish(msg)

    def destroy_node(self):
        if self.fd >= 0:
            _lib.serial_send_cmd(self.fd, ctypes.c_uint8(ord('S')))
            _lib.serial_close(self.fd)
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = TrackerNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
