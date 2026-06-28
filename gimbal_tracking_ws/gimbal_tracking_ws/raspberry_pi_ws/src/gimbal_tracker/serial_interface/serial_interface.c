#include "serial_interface.h"

#include <stdio.h>
#include <string.h>
#include <fcntl.h>
#include <termios.h>
#include <unistd.h>
#include <time.h>

int serial_open(const char* port, int baud) {
    int fd = open(port, O_RDWR | O_NOCTTY | O_NDELAY);
    if (fd < 0) {
        perror("serial_open: open failed");
        return -1;
    }

    struct termios tty;
    memset(&tty, 0, sizeof(tty));

    speed_t speed = (baud == 115200) ? B115200 : B9600;
    cfsetispeed(&tty, speed);
    cfsetospeed(&tty, speed);

    tty.c_cflag  = (tty.c_cflag & ~CSIZE) | CS8;
    tty.c_cflag |= (CLOCAL | CREAD);
    tty.c_iflag  = IGNPAR;
    tty.c_oflag  = 0;
    tty.c_lflag  = 0;
    tty.c_cc[VMIN]  = 0;
    tty.c_cc[VTIME] = 5;  // 0.5초 타임아웃

    if (tcsetattr(fd, TCSANOW, &tty) != 0) {
        perror("serial_open: tcsetattr failed");
        close(fd);
        return -1;
    }

    // Arduino 자동 리셋 대기
    sleep(2);
    return fd;
}

void serial_close(int fd) {
    if (fd >= 0) close(fd);
}

int serial_send_cmd(int fd, uint8_t cmd) {
    /*
      uint8_t로 명시적 1바이트 전송
      Python의 UTF-8 멀티바이트와 달리 Arduino char(1바이트)와 크기가 정확히 일치
    */
    uint8_t buf[2] = {cmd, '\n'};
    ssize_t n = write(fd, buf, 2);
    return (n == 2) ? 0 : -1;
}

int serial_read_angles(int fd, int* pan, int* tilt) {
    /* "pan:85,tilt:92\n" 형식 파싱 */
    char buf[64];
    int  idx = 0;
    char c;

    while (idx < (int)sizeof(buf) - 1) {
        ssize_t n = read(fd, &c, 1);
        if (n <= 0) break;
        if (c == '\n') break;
        buf[idx++] = c;
    }
    buf[idx] = '\0';

    if (sscanf(buf, "pan:%d,tilt:%d", pan, tilt) == 2) return 0;
    return -1;
}

int serial_wait_ready(int fd, int timeout_sec) {
    char buf[64];
    int  idx = 0;
    char c;
    time_t start = time(NULL);

    while (time(NULL) - start < timeout_sec) {
        ssize_t n = read(fd, &c, 1);
        if (n <= 0) { usleep(50000); continue; }
        if (c == '\n') {
            buf[idx] = '\0';
            if (strstr(buf, "READY")) return 0;
            idx = 0;
        } else if (idx < (int)sizeof(buf) - 1) {
            buf[idx++] = c;
        }
    }
    return -1;  // 타임아웃
}
