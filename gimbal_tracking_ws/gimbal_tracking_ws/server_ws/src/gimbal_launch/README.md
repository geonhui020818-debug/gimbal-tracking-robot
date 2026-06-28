# gimbal_launch

Server PC에서 slam_toolbox와 RViz2를 한 번에 실행하는 런치 파일 패키지입니다.

---

## 실행

```bash
ros2 launch gimbal_launch server.launch.py
```

## 런치 시 실행되는 노드

| 노드 | 역할 |
|---|---|
| slam_toolbox | /scan + /odom → 맵 생성 |
| rviz2 | 맵 시각화 |

## 향후 목표

장애물 감지 구현 후 /obstacle_info 토픽으로
Raspberry Pi tracker_node에 전달하는 구조 추가 예정
