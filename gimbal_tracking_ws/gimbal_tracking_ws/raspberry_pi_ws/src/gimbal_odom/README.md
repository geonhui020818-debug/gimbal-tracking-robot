# gimbal_odom

Raspberry Pi GPIO로 바퀴 인코더를 읽어 오도메트리를 publish하는 노드입니다.
Server PC의 slam_toolbox가 /scan과 함께 융합해 맵을 생성합니다.

---

## 인코더 구성

| 바퀴 | GPIO | 사용 여부 |
|---|---|---|
| 왼쪽 뒷바퀴 (M4) | GPIO 17 | ✅ |
| 오른쪽 뒷바퀴 (M1) | GPIO 22 | ✅ |
| 왼쪽 앞바퀴 (M3) | GPIO 27 | ❌ 미사용 |
| 오른쪽 앞바퀴 (M2) | GPIO 23 | ❌ 미사용 |

앞바퀴를 제외한 이유: 저가 인코더 품질 문제로 앞뒤 측정값 차이가 발생해
SLAM이 직진을 회전으로 오해하는 오류 → 뒷바퀴 2개만 사용해서 해결

---

## 동작 방식

- 단상 인코더 → 펄스 수로 거리만 측정
- 방향은 /current_cmd (tracker_node가 보낸 마지막 명령)으로 판단
- 차동 구동 모델로 x, y, yaw 계산 → /odom publish + TF broadcast

---

## 조정 필요한 파라미터

| 파라미터 | 기본값 | 설명 |
|---|---|---|
| wheel_radius | 0.033 m | 바퀴 반지름 (실측 필요) |
| wheel_base | 0.16 m | 좌우 바퀴 간격 (실측 필요) |
| encoder_ppr | 20 | 1회전당 펄스 수 (스펙 확인 필요) |

---

## 토픽

| 방향 | 토픽 | 타입 |
|---|---|---|
| Subscribe | /current_cmd | std_msgs/String |
| Publish | /odom | nav_msgs/Odometry |

---

## 실행

```bash
ros2 run gimbal_odom odom_node
```
