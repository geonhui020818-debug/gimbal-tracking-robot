# Arduino

Arduino Uno R3 펌웨어입니다.

---

## 하드웨어

| 장치 | 연결 | 설명 |
|---|---|---|
| L293D Motor Driver Shield | Arduino 위에 장착 | M1~M4 DC 모터 (AFMotor 라이브러리) |
| TowerPro MG945 팬 서보 | A0 (analogWrite) | 좌우 제어 |
| TowerPro MG945 틸트 서보 | A1 (analogWrite) | 상하 제어 |

| 모터 | 위치 |
|---|---|
| M1 | 오른쪽 뒤 |
| M2 | 오른쪽 앞 |
| M3 | 왼쪽 앞 |
| M4 | 왼쪽 뒤 |

---

## 통신 프로토콜

### 수신 (Raspberry Pi → Arduino)

| 명령 | 동작 |
|---|---|
| F | 전진 (속도 200 고정) |
| B | 후진 |
| L | 좌회전 |
| R | 우회전 |
| S | 정지 |
| p | 팬 서보 +1 |
| P | 팬 서보 -1 |
| t | 틸트 서보 +1 |
| T | 틸트 서보 -1 |

> 속도값이 없는 이유: 차체 무게로 200 이하에서는 모터가 미동작 → 200 고정

### 송신 (Arduino → Raspberry Pi, 20Hz)

```
pan:85,tilt:92\n
```

Raspberry Pi가 현재 서보 각도를 받아 임계각 초과 여부를 판단합니다.

---

## 업로드 방법

1. Arduino IDE → 라이브러리 매니저 → `Adafruit Motor Shield` 설치
2. `motor_servo_control.ino` 열기
3. 보드: `Arduino Uno`, 포트 선택 후 업로드
4. 통신 속도: **115200 baud**

> analogWrite PWM 값(PAN_MIN/MID/MAX 등)은 실제 서보 동작을 확인하며 조정 필요
