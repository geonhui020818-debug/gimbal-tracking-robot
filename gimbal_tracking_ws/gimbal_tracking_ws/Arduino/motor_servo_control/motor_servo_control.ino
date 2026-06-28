/*
  Gimbal Tracking Robot — Arduino Firmware

  [수신 명령 - Raspberry Pi → Arduino, 1바이트 char]
    'F' → 전진       'B' → 후진
    'L' → 좌회전     'R' → 우회전     'S' → 정지
    'p' → 팬 +1      'P' → 팬 -1
    't' → 틸트 +1    'T' → 틸트 -1

  [송신 - Arduino → Raspberry Pi, 매 루프마다]
    "pan:85,tilt:92\n" 형식으로 현재 서보 각도 전송
    → Raspberry Pi가 임계각 초과 여부 판단

  [하드웨어]
    - L293D Motor Shield (Arduino 위에 장착), AFMotor 라이브러리
    - TowerPro MG945 서보 ×2 → A0(팬), A1(틸트) analogWrite PWM
    - 베이스 속도 200 고정 (차체 무게상 200 이하 미동작)

  [타입 통일]
    Python↔Arduino 비트 크기 불일치 문제를 C 인터페이스(uint8_t)로 해결
    Arduino는 1바이트 char로 수신하여 정확히 일치
*/

#include <AFMotor.h>

AF_DCMotor motorM1(1);  // 오른쪽 뒤
AF_DCMotor motorM2(2);  // 오른쪽 앞
AF_DCMotor motorM3(3);  // 왼쪽 앞
AF_DCMotor motorM4(4);  // 왼쪽 뒤

const int PAN_PIN  = A0;
const int TILT_PIN = A1;

// analogWrite 범위 (실측 후 조정 필요)
const int PAN_MIN  = 133;  // 약 30°
const int PAN_MID  = 187;  // 약 90° (중앙)
const int PAN_MAX  = 241;  // 약 150°
const int TILT_MIN = 155;  // 약 45°
const int TILT_MID = 187;  // 약 90° (중앙)
const int TILT_MAX = 219;  // 약 135°

const int BASE_SPEED = 200;
const unsigned long TIMEOUT_MS = 1000;
const unsigned long SEND_INTERVAL_MS = 50;  // 20Hz로 각도 전송

int panPwm  = PAN_MID;
int tiltPwm = TILT_MID;
String inputBuf = "";
unsigned long lastCmdMs  = 0;
unsigned long lastSendMs = 0;

void setup() {
  Serial.begin(115200);
  pinMode(PAN_PIN,  OUTPUT);
  pinMode(TILT_PIN, OUTPUT);
  analogWrite(PAN_PIN,  panPwm);
  analogWrite(TILT_PIN, tiltPwm);
  stopBase();
  delay(500);
  Serial.println("READY");
  lastCmdMs = millis();
}

void loop() {
  // 시리얼 수신 (논블로킹)
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n') {
      handleCmd(inputBuf);
      inputBuf = "";
    } else if (c != '\r') {
      inputBuf += c;
    }
  }

  // 타임아웃 정지
  if (millis() - lastCmdMs > TIMEOUT_MS) stopBase();

  // 현재 각도 주기적 전송 (Raspberry Pi 임계각 판단용)
  if (millis() - lastSendMs >= SEND_INTERVAL_MS) {
    Serial.print("pan:");
    Serial.print(panPwm);
    Serial.print(",tilt:");
    Serial.println(tiltPwm);
    lastSendMs = millis();
  }
}

void handleCmd(String line) {
  if (line.length() == 0) return;
  char cmd = line.charAt(0);
  lastCmdMs = millis();

  switch (cmd) {
    case 'F': moveForward();  break;
    case 'B': moveBackward(); break;
    case 'L': turnLeft();     break;
    case 'R': turnRight();    break;
    case 'S': stopBase();     break;
    case 'p': panPwm  = constrain(panPwm  + 1, PAN_MIN,  PAN_MAX);  analogWrite(PAN_PIN,  panPwm);  break;
    case 'P': panPwm  = constrain(panPwm  - 1, PAN_MIN,  PAN_MAX);  analogWrite(PAN_PIN,  panPwm);  break;
    case 't': tiltPwm = constrain(tiltPwm + 1, TILT_MIN, TILT_MAX); analogWrite(TILT_PIN, tiltPwm); break;
    case 'T': tiltPwm = constrain(tiltPwm - 1, TILT_MIN, TILT_MAX); analogWrite(TILT_PIN, tiltPwm); break;
  }
}

void moveForward()  { setAllMotors(FORWARD);  }
void moveBackward() { setAllMotors(BACKWARD); }
void stopBase()     {
  motorM1.run(RELEASE); motorM2.run(RELEASE);
  motorM3.run(RELEASE); motorM4.run(RELEASE);
}
void turnLeft() {
  motorM1.setSpeed(BASE_SPEED); motorM1.run(FORWARD);
  motorM2.setSpeed(BASE_SPEED); motorM2.run(FORWARD);
  motorM3.setSpeed(BASE_SPEED); motorM3.run(BACKWARD);
  motorM4.setSpeed(BASE_SPEED); motorM4.run(BACKWARD);
}
void turnRight() {
  motorM1.setSpeed(BASE_SPEED); motorM1.run(BACKWARD);
  motorM2.setSpeed(BASE_SPEED); motorM2.run(BACKWARD);
  motorM3.setSpeed(BASE_SPEED); motorM3.run(FORWARD);
  motorM4.setSpeed(BASE_SPEED); motorM4.run(FORWARD);
}
void setAllMotors(int dir) {
  motorM1.setSpeed(BASE_SPEED); motorM1.run(dir);
  motorM2.setSpeed(BASE_SPEED); motorM2.run(dir);
  motorM3.setSpeed(BASE_SPEED); motorM3.run(dir);
  motorM4.setSpeed(BASE_SPEED); motorM4.run(dir);
}
