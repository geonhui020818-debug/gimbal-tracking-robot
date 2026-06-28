"""
gimbal_odom - odom_node
Raspberry Pi GPIO로 바퀴 인코더를 읽어 /odom을 publish하는 노드

[인코더 구성]
  - 단상(A채널만) 인코더 사용
  - 뒷바퀴 2개만 사용
    (앞뒤 동시 사용 시 인코더 품질 문제로 측정값 차이 발생 → 직진을 회전으로 오해하는 오류)
  - 왼쪽 뒷바퀴(M4): GPIO 17
  - 오른쪽 뒷바퀴(M1): GPIO 22
  - GPIO 27, 23은 꽂혀 있으나 미사용

[방향 판단]
  단상이라 인코더로 방향을 알 수 없어
  tracker_node가 publish하는 /current_cmd (마지막 명령)으로 판단

Subscribe: /current_cmd (std_msgs/String)
Publish  : /odom        (nav_msgs/Odometry) → Server SLAM으로 전달
"""

import math
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from geometry_msgs.msg import TransformStamped
from std_msgs.msg import String
from tf2_ros import TransformBroadcaster

try:
    import RPi.GPIO as GPIO
    GPIO_AVAILABLE = True
except ImportError:
    GPIO_AVAILABLE = False

GPIO_LEFT  = 17   # 왼쪽 뒷바퀴 (M4) ← 실제 사용
GPIO_RIGHT = 22   # 오른쪽 뒷바퀴 (M1) ← 실제 사용
# GPIO 27(왼쪽 앞), 23(오른쪽 앞) — 꽂혀있으나 미사용

# 실측 후 조정 필요
WHEEL_RADIUS = 0.033  # 바퀴 반지름 (m)
WHEEL_BASE   = 0.16   # 좌우 바퀴 간격 (m)
ENCODER_PPR  = 20     # 바퀴 1회전당 펄스 수


class OdomNode(Node):
    def __init__(self):
        super().__init__('odom_node')

        self.declare_parameter('gpio_left',    GPIO_LEFT)
        self.declare_parameter('gpio_right',   GPIO_RIGHT)
        self.declare_parameter('wheel_radius', WHEEL_RADIUS)
        self.declare_parameter('wheel_base',   WHEEL_BASE)
        self.declare_parameter('encoder_ppr',  ENCODER_PPR)

        gpio_l = self.get_parameter('gpio_left').value
        gpio_r = self.get_parameter('gpio_right').value
        self.wheel_radius    = self.get_parameter('wheel_radius').value
        self.wheel_base      = self.get_parameter('wheel_base').value
        self.encoder_ppr     = self.get_parameter('encoder_ppr').value
        self.dist_per_pulse  = (2 * math.pi * self.wheel_radius) / self.encoder_ppr

        self.left_count  = 0
        self.right_count = 0
        self.last_left   = 0
        self.last_right  = 0
        self.current_cmd = 'S'

        self.x   = 0.0
        self.y   = 0.0
        self.yaw = 0.0
        self.last_time = self.get_clock().now()

        if GPIO_AVAILABLE:
            GPIO.setmode(GPIO.BCM)
            GPIO.setup(gpio_l, GPIO.IN, pull_up_down=GPIO.PUD_UP)
            GPIO.setup(gpio_r, GPIO.IN, pull_up_down=GPIO.PUD_UP)
            GPIO.add_event_detect(gpio_l, GPIO.RISING, callback=lambda _: self._cb_left())
            GPIO.add_event_detect(gpio_r, GPIO.RISING, callback=lambda _: self._cb_right())
            self.get_logger().info(f'인코더 GPIO: 왼쪽={gpio_l}, 오른쪽={gpio_r}')
        else:
            self.get_logger().warn('RPi.GPIO 없음 — 시뮬레이션 모드')

        self.odom_pub       = self.create_publisher(Odometry, '/odom', 10)
        self.tf_broadcaster = TransformBroadcaster(self)
        self.cmd_sub        = self.create_subscription(
            String, '/current_cmd', self._cb_cmd, 10)

        self.create_timer(0.05, self._update)  # 20Hz
        self.get_logger().info('odom_node 시작')

    def _cb_left(self):  self.left_count  += 1
    def _cb_right(self): self.right_count += 1

    def _cb_cmd(self, msg: String):
        self.current_cmd = msg.data.upper()

    def _update(self):
        now = self.get_clock().now()
        dt  = (now - self.last_time).nanoseconds * 1e-9
        self.last_time = now
        if dt <= 0:
            return

        dl = self.left_count  - self.last_left
        dr = self.right_count - self.last_right
        self.last_left  = self.left_count
        self.last_right = self.right_count

        # 단상이라 방향은 명령으로 판단
        sign = -1.0 if self.current_cmd == 'B' else 1.0
        dist_l = dl * self.dist_per_pulse * sign
        dist_r = dr * self.dist_per_pulse * sign

        dist  = (dist_l + dist_r) / 2.0
        d_yaw = (dist_r - dist_l) / self.wheel_base

        if   self.current_cmd == 'L': d_yaw = -abs(d_yaw)
        elif self.current_cmd == 'R': d_yaw =  abs(d_yaw)

        self.x   += dist * math.cos(self.yaw + d_yaw / 2)
        self.y   += dist * math.sin(self.yaw + d_yaw / 2)
        self.yaw += d_yaw

        v = dist / dt if dt > 0 else 0.0
        w = d_yaw / dt if dt > 0 else 0.0

        # /odom publish
        odom = Odometry()
        odom.header.stamp    = now.to_msg()
        odom.header.frame_id = 'odom'
        odom.child_frame_id  = 'base_link'
        odom.pose.pose.position.x    = self.x
        odom.pose.pose.position.y    = self.y
        odom.pose.pose.orientation.z = math.sin(self.yaw / 2)
        odom.pose.pose.orientation.w = math.cos(self.yaw / 2)
        odom.twist.twist.linear.x    = v
        odom.twist.twist.angular.z   = w
        self.odom_pub.publish(odom)

        # TF broadcast
        tf = TransformStamped()
        tf.header.stamp       = now.to_msg()
        tf.header.frame_id    = 'odom'
        tf.child_frame_id     = 'base_link'
        tf.transform.translation.x = self.x
        tf.transform.translation.y = self.y
        tf.transform.rotation.z    = math.sin(self.yaw / 2)
        tf.transform.rotation.w    = math.cos(self.yaw / 2)
        self.tf_broadcaster.sendTransform(tf)

    def destroy_node(self):
        if GPIO_AVAILABLE:
            GPIO.cleanup()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = OdomNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
