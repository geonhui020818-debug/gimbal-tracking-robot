# server_ws

Ubuntu Server PC에서 실행되는 ROS2 워크스페이스입니다.
Raspberry Pi에서 전달되는 /scan(LiDAR), /odom(인코더)을 받아 SLAM을 실행합니다.

---

## 패키지 구성

| 패키지 | 역할 |
|---|---|
| gimbal_launch | slam_toolbox + RViz2 런치 파일 |

---

## SLAM 구성

| 항목 | 내용 |
|---|---|
| SLAM 패키지 | slam_toolbox |
| 입력 | /scan (LiDAR), /odom (인코더 오도메트리) |
| 출력 | 맵 생성, RViz2 시각화 |

이 하드웨어 구성(Raspberry Pi 4 + RPLidar C1)에서 SLAM이 동작 가능한지
검증하는 것이 주 목적이었습니다.
저가 인코더 정밀도 한계로 오도메트리 오차가 누적되어 맵 품질이 낮았습니다.

장애물 감지 → /obstacle_info 연동은 향후 목표입니다.

---

## 빌드 및 실행

```bash
cd server_ws
colcon build
source install/setup.bash
ros2 launch gimbal_launch server.launch.py
```

---

## 의존 패키지

```bash
sudo apt install ros-humble-slam-toolbox
sudo apt install ros-humble-rviz2
```

---

## ROS_DOMAIN_ID

```bash
export ROS_DOMAIN_ID=42
```
