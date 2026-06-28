# raspberry_pi_ws

Raspberry Pi 4에서 실행되는 ROS2 워크스페이스입니다.

---

## 패키지 구성

| 패키지 | 빌드 타입 | 역할 |
|---|---|---|
| gimbal_tracker | ament_cmake | 색상 추적 + C 시리얼 인터페이스 |
| gimbal_odom | ament_python | 인코더 오도메트리 |

---

## 빌드

```bash
cd raspberry_pi_ws
colcon build
source install/setup.bash
```

---

## 실행

```bash
ros2 run usb_cam usb_cam_node_exe
ros2 run gimbal_tracker tracker_node
ros2 run gimbal_odom odom_node
```

---

## ROS_DOMAIN_ID

서버 PC와 동일하게 설정

```bash
export ROS_DOMAIN_ID=42
```
