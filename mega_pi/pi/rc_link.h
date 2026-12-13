/*
 * rc_link.h - 라즈베리 파이 쪽 Mega 통신 (시리얼 포트, CRC16 프레임, 이름표)
 * 프레임 규격과 메시지 번호는 ../rc_mega/protocol.h를 그대로 include 한다 (Mega와 같은 파일).
 */
#ifndef RC_LINK_H
#define RC_LINK_H

#include <stddef.h>
#include <stdint.h>
#include "protocol.h"

/* 시리얼 포트 */
int         serial_open(const char *path, int baud);     /* 성공하면 fd (non-blocking, raw 8N1), 실패 -1 */
const char *serial_find(int *ambiguous);                 /* /dev/serial/by-id의 CH340·Arduino 이름 (라이다 포트는 고르지 않음), 없으면 NULL.
                                                             후보가 둘 이상이면 NULL이고 *ambiguous에 개수 */

/* 프레임 만들기: out에 0xAA 0x55 TYPE SEQ LEN PAYLOAD CRC 를 쓰고 길이를 돌려준다 */
size_t frame_encode(uint8_t *out, uint8_t type, uint16_t seq, const uint8_t *payload, uint8_t len);

/* 프레임 받기: 바이트를 넣으면 CRC가 맞는 프레임마다 cb를 부른다 */
typedef void (*frame_cb)(uint8_t type, uint16_t seq, const uint8_t *payload, uint8_t len, void *ctx);
typedef struct {
  uint8_t  buf[1024];
  size_t   n;
  unsigned crc_err;
} frame_parser_t;
void parser_feed(frame_parser_t *ps, const uint8_t *data, size_t n, frame_cb cb, void *ctx);

/* 리틀 엔디언 읽기·쓰기 */
int16_t  rd_i16(const uint8_t *p);
uint16_t rd_u16(const uint8_t *p);
int32_t  rd_i32(const uint8_t *p);
uint32_t rd_u32(const uint8_t *p);
void     wr_i16(uint8_t *p, int16_t v);
void     wr_i32(uint8_t *p, int32_t v);

/* 코드 -> 이름 */
const char *msg_name(uint8_t type);       /* "move", "rotate", ... (JSON의 cmd 값과 같음) */
const char *ack_name(uint8_t code);       /* "OK", "RANGE", ... */
const char *res_name(uint8_t res);        /* "OK", "ABORT", "FAIL" */
const char *rsn_name(uint8_t rsn);        /* "NONE", "AEB", "HB_LOST", ... */
const char *ev_name(uint8_t code);        /* "AEB", "ESTOP", ... */
const char *mode_name(uint8_t mode);      /* "IDLE", "MOVE", ... */

uint64_t now_ms(void);                    /* 단조 시계 (ms) */

#endif
