/*
  serial_interface.h
  Raspberry Pi ↔ Arduino 시리얼 통신 인터페이스

  [왜 C로 만들었나]
  Python은 문자열을 UTF-8(멀티바이트)로 처리하고
  Arduino는 1바이트 char로 읽기 때문에 타입 불일치로 명령이 오작동했음.
  C의 uint8_t(명시적 1바이트)로 통일해서 해결.

  [명령 목록]
    'F' 전진 / 'B' 후진 / 'L' 좌회전 / 'R' 우회전 / 'S' 정지
    'p' 팬+1  / 'P' 팬-1
    't' 틸트+1 / 'T' 틸트-1
*/

#ifndef SERIAL_INTERFACE_H
#define SERIAL_INTERFACE_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* 시리얼 포트 열기. 성공 시 fd 반환, 실패 시 -1 */
int  serial_open(const char* port, int baud);

/* 시리얼 포트 닫기 */
void serial_close(int fd);

/* 명령 전송 (uint8_t = 명시적 1바이트, 타입 불일치 방지) */
int  serial_send_cmd(int fd, uint8_t cmd);

/* Arduino에서 현재 서보 각도 수신. "pan:XX,tilt:XX\n" 파싱 */
int  serial_read_angles(int fd, int* pan, int* tilt);

/* Arduino READY 신호 대기 */
int  serial_wait_ready(int fd, int timeout_sec);

#ifdef __cplusplus
}
#endif

#endif
