/*
 * rc_link.c - 라즈베리 파이 쪽 Mega 통신 (시리얼 포트, CRC16 프레임, 이름표)
 */
#define _GNU_SOURCE
#include "rc_link.h"

#include <errno.h>
#include <fcntl.h>
#include <glob.h>
#include <string.h>
#include <termios.h>
#include <time.h>
#include <unistd.h>

uint64_t now_ms(void) {
  struct timespec ts;
  clock_gettime(CLOCK_MONOTONIC, &ts);
  return (uint64_t)ts.tv_sec * 1000u + (uint64_t)ts.tv_nsec / 1000000u;
}

/* ------------------------------------------------------------ 시리얼 */

static speed_t baud_const(int baud) {
  switch (baud) {
    case 9600:   return B9600;
    case 19200:  return B19200;
    case 38400:  return B38400;
    case 57600:  return B57600;
    case 115200: return B115200;
    case 230400: return B230400;
#ifdef B500000
    case 500000: return B500000;
#endif
    default:     return B115200;
  }
}

int serial_open(const char *path, int baud) {
  int fd = open(path, O_RDWR | O_NOCTTY | O_NONBLOCK);
  if (fd < 0) return -1;
  struct termios t;
  if (tcgetattr(fd, &t) != 0) { close(fd); return -1; }
  cfmakeraw(&t);
  t.c_cflag |= CLOCAL | CREAD;
  t.c_cflag &= ~(CSTOPB | CRTSCTS);
  t.c_cc[VMIN] = 0;
  t.c_cc[VTIME] = 0;
  cfsetispeed(&t, baud_const(baud));
  cfsetospeed(&t, baud_const(baud));
  if (tcsetattr(fd, TCSANOW, &t) != 0) { close(fd); return -1; }
  tcflush(fd, TCIOFLUSH);
  return fd;
}

#ifndef SERIAL_BYID_DIR
#define SERIAL_BYID_DIR "/dev/serial/by-id"
#endif

static const char *glob_first(const char *pat, char *out, size_t cap, size_t *count) {
  glob_t g;
  const char *r = NULL;
  if (count) *count = 0;
  if (glob(pat, 0, NULL, &g) == 0 && g.gl_pathc > 0) {
    if (count) *count = g.gl_pathc;
    strncpy(out, g.gl_pathv[0], cap - 1);
    out[cap - 1] = 0;
    r = out;
  }
  globfree(&g);
  return r;
}

/* Mega를 USB 장치 이름으로 고른다. 파이에는 라이다(YDLIDAR, CP2102 -> 역시 /dev/ttyUSB*)도 꽂히므로
 * "첫 번째 ttyUSB"를 고르면 라이다 포트를 열어 버릴 수 있다 (인지 파트 통신을 망가뜨리고, Mega는 못 찾음).
 *   1) /dev/serial/by-id 에서 CH340(USB ID 1a86) 또는 정품 Arduino 이름
 *   2) by-id가 아예 없는 시스템에서만: ttyACM 첫 번째, 또는 ttyUSB가 딱 하나일 때 그것
 * 못 찾으면 NULL (--serial로 지정) */
const char *serial_find(int *ambiguous) {
  static char found[512];
  if (ambiguous) *ambiguous = 0;
  const char *byid[] = { SERIAL_BYID_DIR "/*1a86*", SERIAL_BYID_DIR "/*QinHeng*", SERIAL_BYID_DIR "/*CH34*",
                         SERIAL_BYID_DIR "/*Arduino*", SERIAL_BYID_DIR "/*arduino*" };
  for (size_t i = 0; i < sizeof(byid) / sizeof(byid[0]); i++) {
    size_t n = 0;
    if (glob_first(byid[i], found, sizeof(found), &n)) {
      if (n > 1) { if (ambiguous) *ambiguous = (int)n; return NULL; }   /* CH340이 둘 이상: 어느 것이 Mega인지 모름 */
      return found;
    }
  }
  size_t n_byid = 0;
  glob_first(SERIAL_BYID_DIR "/*", found, sizeof(found), &n_byid);
  if (n_byid > 0) return NULL;                 /* USB 시리얼은 있는데 Mega 이름이 아님 (라이다 등): 고르지 않음 */
  if (glob_first("/dev/ttyACM*", found, sizeof(found), NULL)) return found;
  size_t n_usb = 0;
  if (glob_first("/dev/ttyUSB*", found, sizeof(found), &n_usb) && n_usb == 1) return found;
  return NULL;
}

/* ------------------------------------------------------------ 프레임 */

static uint16_t crc16_buf(const uint8_t *p, size_t n) {
  uint16_t crc = 0xFFFF;
  for (size_t i = 0; i < n; i++) crc = crc16_update(crc, p[i]);
  return crc;
}

size_t frame_encode(uint8_t *out, uint8_t type, uint16_t seq, const uint8_t *payload, uint8_t len) {
  out[0] = FRAME_SOF1;
  out[1] = FRAME_SOF2;
  out[2] = type;
  out[3] = (uint8_t)(seq & 0xFF);
  out[4] = (uint8_t)(seq >> 8);
  out[5] = len;
  if (len) memcpy(out + 6, payload, len);
  uint16_t crc = crc16_buf(out + 2, (size_t)4 + len);
  out[6 + len] = (uint8_t)(crc & 0xFF);
  out[7 + len] = (uint8_t)(crc >> 8);
  return (size_t)FRAME_OVERHEAD + len;
}

void parser_feed(frame_parser_t *ps, const uint8_t *data, size_t n, frame_cb cb, void *ctx) {
  while (n > 0) {
    size_t room = sizeof(ps->buf) - ps->n;
    size_t take = n < room ? n : room;
    memcpy(ps->buf + ps->n, data, take);
    ps->n += take;
    data += take;
    n -= take;

    size_t i = 0;
    for (;;) {
      while (i + 1 < ps->n && !(ps->buf[i] == FRAME_SOF1 && ps->buf[i + 1] == FRAME_SOF2)) i++;
      if (i + 1 >= ps->n) {                        /* 시작 표시 없음: 마지막 0xAA만 남김 */
        if (ps->n && ps->buf[ps->n - 1] == FRAME_SOF1) { ps->buf[0] = FRAME_SOF1; ps->n = 1; }
        else ps->n = 0;
        i = 0;
        break;
      }
      if (ps->n - i < 6) break;
      uint8_t len = ps->buf[i + 5];
      if (len > FRAME_MAX_PAYLOAD) { ps->crc_err++; i += 2; continue; }
      size_t total = (size_t)FRAME_OVERHEAD + len;
      if (ps->n - i < total) break;
      uint16_t crc = (uint16_t)(ps->buf[i + 6 + len] | (ps->buf[i + 7 + len] << 8));
      if (crc == crc16_buf(ps->buf + i + 2, (size_t)4 + len)) {
        cb(ps->buf[i + 2], (uint16_t)(ps->buf[i + 3] | (ps->buf[i + 4] << 8)), ps->buf + i + 6, len, ctx);
        i += total;
      } else {
        ps->crc_err++;
        i += 2;
      }
    }
    if (i > 0) {                                    /* 처리한 앞부분을 버림 */
      memmove(ps->buf, ps->buf + i, ps->n - i);
      ps->n -= i;
    }
  }
}

int16_t  rd_i16(const uint8_t *p) { return (int16_t)(p[0] | (p[1] << 8)); }
uint16_t rd_u16(const uint8_t *p) { return (uint16_t)(p[0] | (p[1] << 8)); }
uint32_t rd_u32(const uint8_t *p) { return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24); }
int32_t  rd_i32(const uint8_t *p) { return (int32_t)rd_u32(p); }
void wr_i16(uint8_t *p, int16_t v) { p[0] = (uint8_t)((uint16_t)v & 0xFF); p[1] = (uint8_t)((uint16_t)v >> 8); }
void wr_i32(uint8_t *p, int32_t v) {
  uint32_t u = (uint32_t)v;
  p[0] = (uint8_t)u; p[1] = (uint8_t)(u >> 8); p[2] = (uint8_t)(u >> 16); p[3] = (uint8_t)(u >> 24);
}

/* ------------------------------------------------------------ 이름표 */

const char *msg_name(uint8_t type) {
  switch (type) {
    case MSG_HEARTBEAT:     return "heartbeat";
    case MSG_CMD_MOVE:      return "move";
    case MSG_CMD_ROTATE:    return "rotate";
    case MSG_CMD_BRAKE:     return "brake";
    case MSG_CMD_DRIVE:     return "drive";
    case MSG_CLEAR_ESTOP:   return "clear_estop";
    case MSG_SET_PARAM:     return "set";
    case MSG_CMD_CALIBRATE: return "calibrate";
    case MSG_CMD_TEST:      return "test";
    case MSG_GET_STATUS:    return "status";
    default:                return "unknown";
  }
}

const char *ack_name(uint8_t c) {
  static const char *n[] = { "OK", "BAD_LEN", "RANGE", "ESTOP", "BUSY", "SENSOR", "OBSTACLE", "NO_IMU", "I2C", "UNKNOWN", "STALE" };
  return c < sizeof(n) / sizeof(n[0]) ? n[c] : "?";
}

const char *res_name(uint8_t r) {
  static const char *n[] = { "OK", "ABORT", "FAIL" };
  return r < 3 ? n[r] : "?";
}

const char *rsn_name(uint8_t r) {
  static const char *n[] = { "NONE", "BRAKE", "PREEMPT", "AEB", "HB_LOST", "SENSOR", "STALL",
                             "OVERSPEED", "I2C", "IMU", "TIMEOUT", "DIRECTION", "OBSTACLE" };
  return r < sizeof(n) / sizeof(n[0]) ? n[r] : "?";
}

const char *ev_name(uint8_t c) {
  static const char *n[] = { "?", "AEB", "ESTOP", "STOPPED", "HB_LOST", "LINK_UP", "LINK_DOWN",
                             "IMU_FAIL", "LOW_BATT", "CAL_DONE" };
  return c < sizeof(n) / sizeof(n[0]) ? n[c] : "?";
}

const char *mode_name(uint8_t m) {
  static const char *n[] = { "IDLE", "MOVE", "ROTATE", "BRAKE", "ESTOP", "MANUAL", "CAL", "TEST" };   /* 1.7: 5 MANUAL, TEST는 7 */
  return m < sizeof(n) / sizeof(n[0]) ? n[m] : "?";
}
