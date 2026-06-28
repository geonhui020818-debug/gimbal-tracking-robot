# gimbal_tracker

USB 웹캠으로 피사체를 색상 추적하고 Arduino에 명령을 전송하는 노드입니다.

---

## 구성

```
gimbal_tracker/
├── serial_interface/
│   ├── serial_interface.h   ← C 인터페이스 헤더 (uint8_t로 타입 통일)
│   └── serial_interface.c   ← 시리얼 송수신 구현
└── gimbal_tracker/
    └── tracker_node.py      ← ROS2 노드 (ctypes로 .so 호출)
```

---

## 동작 흐름

```
영상 수신 → 색상 추적 → 오차(dx, dy) 계산
                             │
              오차 방향 → 서보 명령 (p/P/t/T)
                             │
              Arduino에서 현재 각도 수신
                             │
              임계각 초과? → 베이스 명령 (F/B/L/R/S)
                             │
              C 인터페이스(uint8_t)로 전송
```

---

## C 인터페이스를 사용한 이유

Python은 문자열을 UTF-8(멀티바이트)로 처리하고 Arduino는 1바이트 char로 읽어서
타입 불일치로 명령이 오작동하는 문제가 있었습니다.
C의 `uint8_t`(명시적 1바이트)로 통일해서 해결했습니다.

---

## 피사체 식별 (✅ 동작 검증됨)

- 초기화: ROI 선택 → 상/하의 평균 HSV 색상 저장
- 추적: 매 프레임 색상 마스크로 상의+하의 블롭 쌍 탐색
- 소실: 마지막 이동 방향으로 최대 15프레임 예측 → 재탐지 시도

---

## 토픽

| 방향 | 토픽 | 타입 |
|---|---|---|
| Subscribe | /camera/image_raw | sensor_msgs/Image |
| Publish | /current_cmd | std_msgs/String |

---

## 실행

```bash
ros2 run gimbal_tracker tracker_node
```
