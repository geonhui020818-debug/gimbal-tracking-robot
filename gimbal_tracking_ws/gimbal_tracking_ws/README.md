# 짐벌 추적 로봇 (Gimbal Tracking Robot)

Raspberry Pi 4와 Arduino Uno R3 기반으로 USB 웹캠과 LiDAR를 활용해
피사체를 색상으로 추적하고 짐벌로 따라다니는 자율 추적 로봇 시스템입니다.
ROS2 Humble 기반이며 SLAM은 서버 PC에서 실행됩니다.

> 원본 자료 소실로 기억을 바탕으로 재구성한 코드입니다.

---

## 시스템 구성

```
┌─────────────────────────────────────────────┐
│              Arduino Uno R3                 │
│  - L293D Motor Shield (M1~M4 바퀴)          │
│  - TowerPro MG945 서보 ×2 (A0 팬, A1 틸트)   │
│  - 베이스/서보 명령 수신, 현재 각도 송신      │
└──────────────┬──────────────────────────────┘
               │ USB Serial UART (양방향)
               │ ↑ pan:XX,tilt:XX (각도 전송)
               │ ↓ F/B/L/R/S/p/P/t/T (명령)
┌──────────────┴──────────────────────────────┐
│              Raspberry Pi 4                 │
│  - USB 웹캠 영상 수집                        │
│  - 색상 추적 + 임계각 판단                   │
│  - C 인터페이스(uint8_t)로 시리얼 통신        │
│  - 인코더(GPIO 17,22)로 오도메트리 계산       │
└──────────────┬──────────────────────────────┘
               │ ROS2 네트워크 Wi-Fi (양방향)
               │ ↑ /obstacle_info (향후 목표)
               │ ↓ /scan, /odom
┌──────────────┴──────────────────────────────┐
│              Server PC (Ubuntu 22.04)       │
│  - slam_toolbox: /scan + /odom → 맵 생성    │
│  - RViz2 시각화                             │
└─────────────────────────────────────────────┘
```

---

## 개발 환경

| 항목 | 내용 |
|---|---|
| 메인 컴퓨터 | Raspberry Pi 4 / Ubuntu 22.04 |
| 서버 PC | Ubuntu 22.04 |
| ROS Version | ROS2 Humble |
| 마이크로컨트롤러 | Arduino Uno R3 |
| Build Tool | colcon |

---

## 하드웨어 목록

| 장치 | 연결 | 역할 |
|---|---|---|
| Logitech HD 웹캠 720p | USB → Raspberry Pi 4 | 피사체 추적용 영상 |
| Slamtec RPLidar C1 | USB → Raspberry Pi 4 | LiDAR 거리 측정 |
| Arduino Uno R3 | USB UART ↔ Raspberry Pi 4 | 모터/서보 제어 |
| L293D Motor Driver Shield | Arduino 위에 장착 | DC 모터 4개 구동 |
| TowerPro MG945 서보 ×2 | A0(팬), A1(틸트) → Arduino | 짐벌 상하좌우 |
| 인코더 ×2 (뒷바퀴) | GPIO 17, 22 → Raspberry Pi 4 | 오도메트리 |

---

## ROS2 패키지 구성

```
gimbal_tracking_ws/
├── Arduino/                        ← 아두이노 펌웨어
├── raspberry_pi_ws/                ← 라즈베리파이
│   └── src/
│       ├── gimbal_tracker/         ← 추적 노드 + C 시리얼 인터페이스
│       └── gimbal_odom/            ← 인코더 오도메트리 노드
└── server_ws/                      ← 서버 PC
    └── src/
        └── gimbal_launch/          ← slam_toolbox + RViz2 런치
```

---

## 전체 토픽 흐름

```
[Raspberry Pi]
  usb_cam        → /camera/image_raw → tracker_node
  tracker_node   → C 인터페이스      → Arduino UART (F/B/L/R/S/p/P/t/T)
  Arduino        → C 인터페이스      → tracker_node (pan:XX,tilt:XX)
  tracker_node   → /current_cmd      → odom_node (방향 판단용)
  odom_node      → /odom             → Server SLAM
  RPLidar        → /scan             → Server SLAM

[Server PC]
  /scan + /odom  → slam_toolbox → 맵 생성
  slam_toolbox   → RViz2        → 시각화
```

---

## ROS2 네트워크 설정

```bash
# ~/.bashrc에 추가 (양쪽 동일하게)
export ROS_DOMAIN_ID=42
```

---

## 빌드 및 실행

### Raspberry Pi

```bash
cd raspberry_pi_ws
colcon build
source install/setup.bash

ros2 run usb_cam usb_cam_node_exe
ros2 run gimbal_tracker tracker_node
ros2 run gimbal_odom odom_node
```

### Server PC

```bash
cd server_ws
colcon build
source install/setup.bash

ros2 launch gimbal_launch server.launch.py
```
