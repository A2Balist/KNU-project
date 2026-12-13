/*
 * mcu_bridge.c - 라즈베리 파이에서 도는 제어 모듈의 상위 부분 (설계서 그림6의 McuBridge)
 *
 *   판단 모듈 (다른 파트, 파이썬 등)  --TCP, JSON 한 줄씩-->  mcu_bridge  --USB 115200 bps, CRC16 프레임-->  Mega (rc_mega)
 *
 * 하는 일
 *   - 판단 모듈이 보낸 JSON 명령을 CRC16 프레임으로 바꿔 Mega에 보내고, ACK가 없으면 같은 SEQ로 다시 보낸다
 *   - Mega에 HEARTBEAT를 25 ms마다 보낸다 (판단 모듈이 살아 있고, 포트를 연 뒤 Mega가 첫 프레임을 보낸 다음부터)
 *   - Mega가 보낸 ACK / DONE / EVENT / TELEMETRY / BOOT / STATUS / LOG를 JSON 한 줄로 바꿔 판단 모듈에 보낸다
 *   - 판단 모듈이 끊기거나 client-timeout 동안 아무것도 안 보내면 즉시 BRAKE를 보내고 HEARTBEAT를 멈춘다
 *     (Mega도 HEARTBEAT가 100 ms 끊기면 스스로 멈춘다: 이중 안전)
 *   - 처음 붙은 클라이언트만 명령을 보낼 수 있고, 나머지는 보기 전용 (기록·모니터용)
 *
 * 사용법
 *   ./mcu_bridge                                  포트 자동 찾기, TCP 5000, 판단 모듈 무응답 제한 500 ms
 *   ./mcu_bridge --serial /dev/ttyUSB0 --port 5000 --client-timeout 500 --log run.csv
 *
 * 판단 ↔ 제어 연결은 이 프로그램(TCP JSON)으로 확정 (2026-12-02). 판단 설계서 6장의
 * control/cmd(ZeroMQ PUSH/PULL)와 bridge_node는 쓰지 않으며, 설계서 수정은 SUP.10 변경 요청으로 처리한다.
 * 판단 파트와 공유하는 규격 문서: 'mcu_bridge 연결 규격 (판단 ↔ 제어)'. 메시지·상태 번호는 rc_mega/protocol.h 기준.
 */
#define _GNU_SOURCE
#include <arpa/inet.h>
#include <errno.h>
#include <fcntl.h>
#include <getopt.h>
#include <math.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <poll.h>
#include <signal.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <time.h>
#include <unistd.h>

#include "json_mini.h"
#include "rc_link.h"

#define MAX_CLIENTS     8
#define HB_PERIOD_MS    25            /* 설계서: McuBridge HEARTBEAT 25 ms */
#define ACK_TIMEOUT_MS  60            /* ACK를 이만큼 기다리고 다시 보냄 */
#define ACK_RETRIES     3
#define MAX_PENDING     32
#define SEQMAP_SIZE     256
#define OUTBUF_CAP      (256 * 1024)  /* 클라이언트가 이보다 많이 밀리면 끊음 */
#define LINE_MAX_LEN    8192

typedef struct {
  int      fd;
  int      is_ctrl;
  int      alive;                     /* 조종 클라이언트가 client-timeout 안에 무언가 보냈는지 */
  char     addr[64];
  char     in[LINE_MAX_LEN];
  size_t   in_n;
  int      skip_line;                 /* 너무 긴 줄: 줄 끝까지 버림 */
  char    *out;
  size_t   out_n;
  uint64_t last_rx_ms;
} client_t;

typedef struct {
  int      used;
  uint16_t seq;
  uint8_t  type;
  uint8_t  frame[FRAME_OVERHEAD + FRAME_MAX_PAYLOAD];
  size_t   flen;
  int      tries;
  uint64_t due_ms;
  uint64_t first_ms;
  char     id[128];                   /* 판단 모듈이 붙인 id (JSON 그대로), 없으면 "" */
} pending_t;

typedef struct { uint16_t seq; uint8_t type; char id[128]; } seqmap_t;

static struct {
  const char *serial;
  int         baud;
  const char *host;
  int         port;
  int         client_timeout_ms;
  const char *log_path;
  int         verbose;
} opt = { NULL, 115200, "0.0.0.0", 5000, 500, NULL, 0 };

static int            ser_fd = -1;
static char           ser_path[256];
static uint64_t       ser_retry_ms = 0;
static uint64_t       ser_open_ms = 0;
static int            ser_heard = 0;          /* 이 포트에서 CRC가 맞는 프레임을 받았는지 (Mega가 맞는지) */
/* 포트를 열면 Mega가 리셋되어 부트로더(stk500v2)가 약 1초 기다린다. 그동안 바이트가 들어가면 부트로더가 프로그램
 * 올리기로 알고 머물러, HEARTBEAT를 25 ms마다 보내는 동안은 펌웨어가 영영 시작되지 않는다.
 * 그래서 Mega가 첫 프레임(BOOT·TELEMETRY)을 보내기 전에는 아무것도 보내지 않는다. */
static int            mega_ready = 0;
static frame_parser_t parser;
static client_t       clients[MAX_CLIENTS];
static pending_t      pend[MAX_PENDING];
static seqmap_t       seqmap[SEQMAP_SIZE];
#define MAX_RUNNING 4
static struct { int used; uint16_t seq; uint8_t type; } running[MAX_RUNNING];   /* 수락됐고 done을 기다리는 move·rotate·brake */
static uint16_t       next_seq = 1;
static uint64_t       hb_due = 0;
static FILE          *csv = NULL;
static volatile sig_atomic_t stop_flag = 0;

/* ------------------------------------------------------------ 로그 */

static void logmsg(const char *fmt, ...) {
  time_t t = time(NULL);
  struct tm tm;
  localtime_r(&t, &tm);
  printf("%02d:%02d:%02d ", tm.tm_hour, tm.tm_min, tm.tm_sec);
  va_list ap;
  va_start(ap, fmt);
  vprintf(fmt, ap);
  va_end(ap);
  printf("\n");
  fflush(stdout);
}

/* ------------------------------------------------------------ 클라이언트 출력 */

static client_t *ctrl_client(void) {
  for (int i = 0; i < MAX_CLIENTS; i++)
    if (clients[i].fd >= 0 && clients[i].is_ctrl) return &clients[i];
  return NULL;
}

static void client_close(client_t *c, const char *why);

static void client_send(client_t *c, const char *line) {
  if (c->fd < 0) return;
  size_t n = strlen(line);
  if (c->out_n + n + 1 > OUTBUF_CAP) { client_close(c, "출력이 너무 밀림"); return; }
  memcpy(c->out + c->out_n, line, n);
  c->out[c->out_n + n] = '\n';
  c->out_n += n + 1;
}

static void broadcast(const char *line) {
  for (int i = 0; i < MAX_CLIENTS; i++)
    if (clients[i].fd >= 0) client_send(&clients[i], line);
}

static void flush_client(client_t *c) {
  while (c->fd >= 0 && c->out_n > 0) {
    ssize_t w = send(c->fd, c->out, c->out_n, MSG_DONTWAIT | MSG_NOSIGNAL);
    if (w > 0) {
      memmove(c->out, c->out + w, c->out_n - (size_t)w);
      c->out_n -= (size_t)w;
    } else {
      if (w < 0 && (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR)) return;
      client_close(c, "보내기 실패");
      return;
    }
  }
}

/* ------------------------------------------------------------ Mega로 보내기 */

static int ser_write(const uint8_t *b, size_t n) {
  if (ser_fd < 0) return -1;
  uint64_t end = now_ms() + 50;
  while (n > 0) {
    ssize_t w = write(ser_fd, b, n);
    if (w > 0) { b += w; n -= (size_t)w; continue; }
    if (w < 0 && errno != EAGAIN && errno != EINTR) return -1;
    if (now_ms() > end) return -1;
    struct pollfd pf = { ser_fd, POLLOUT, 0 };
    poll(&pf, 1, 5);
  }
  return 0;
}

static void seqmap_put(uint16_t seq, uint8_t type, const char *id) {
  seqmap_t *m = &seqmap[seq % SEQMAP_SIZE];
  m->seq = seq;
  m->type = type;
  snprintf(m->id, sizeof(m->id), "%s", id);
}

static const char *seqmap_id(uint16_t seq, uint8_t type) {
  seqmap_t *m = &seqmap[seq % SEQMAP_SIZE];
  return (m->seq == seq && m->type == type) ? m->id : "";
}

static void running_add(uint16_t seq, uint8_t type) {
  if (type != MSG_CMD_MOVE && type != MSG_CMD_ROTATE && type != MSG_CMD_BRAKE) return;   /* done이 오는 명령만 */
  int k = 0;
  for (int i = 0; i < MAX_RUNNING; i++) if (!running[i].used) { k = i; break; }
  running[k].used = 1; running[k].seq = seq; running[k].type = type;
}

static void running_del(uint16_t seq, uint8_t type) {
  for (int i = 0; i < MAX_RUNNING; i++)
    if (running[i].used && running[i].seq == seq && running[i].type == type) running[i].used = 0;
}

static void id_part(char *out, size_t cap, const char *id);

/* Mega가 끊기거나 리셋되면 실행 중이던 명령의 done은 영영 오지 않는다. 브리지가 대신 ABORT로 알린다 (C-F-06) */
static void running_abort(const char *why) {
  for (int i = 0; i < MAX_RUNNING; i++) {
    if (!running[i].used) continue;
    char line[320], idp[160];
    id_part(idp, sizeof(idp), seqmap_id(running[i].seq, running[i].type));
    snprintf(line, sizeof(line), "{\"type\":\"done\",\"seq\":%u,\"cmd\":\"%s\"%s,\"result\":\"ABORT\",\"reason\":\"%s\",\"from\":\"bridge\"}",
             running[i].seq, msg_name(running[i].type), idp, why);
    broadcast(line);
    running[i].used = 0;
  }
}

/* id 필드를 JSON 조각으로: ,"id":7  또는 빈 문자열 */
static void id_part(char *out, size_t cap, const char *id) {
  if (id && id[0]) snprintf(out, cap, ",\"id\":%s", id);
  else out[0] = 0;
}

/* 명령 하나를 보내고 ACK를 기다리는 목록에 넣는다. 돌려주는 값: SEQ (실패 0) */
static uint16_t send_command(uint8_t type, const uint8_t *payload, uint8_t len, const char *id) {
  char line[512], idp[160];
  id_part(idp, sizeof(idp), id);
  if (ser_fd < 0 || !mega_ready) {                     /* 연결 안 됨, 또는 포트를 열어 Mega가 부팅 중 */
    snprintf(line, sizeof(line), "{\"type\":\"ack\",\"cmd\":\"%s\"%s,\"ok\":false,\"code\":\"NO_MEGA\"}", msg_name(type), idp);
    broadcast(line);
    return 0;
  }
  pending_t *p = NULL;
  for (int i = 0; i < MAX_PENDING; i++) if (!pend[i].used) { p = &pend[i]; break; }
  if (!p) {
    snprintf(line, sizeof(line), "{\"type\":\"ack\",\"cmd\":\"%s\"%s,\"ok\":false,\"code\":\"BUSY_BRIDGE\"}", msg_name(type), idp);
    broadcast(line);
    return 0;
  }
  uint16_t seq = next_seq;
  next_seq = (uint16_t)(next_seq % 65535 + 1);          /* 1 ~ 65535 (0은 HEARTBEAT) */
  memset(p, 0, sizeof(*p));
  p->used = 1;
  p->seq = seq;
  p->type = type;
  p->flen = frame_encode(p->frame, type, seq, payload, len);
  p->tries = 1;
  p->first_ms = now_ms();
  p->due_ms = p->first_ms + ACK_TIMEOUT_MS;
  snprintf(p->id, sizeof(p->id), "%s", id ? id : "");
  seqmap_put(seq, type, p->id);
  if (ser_write(p->frame, p->flen) != 0) logmsg("Mega로 쓰기 실패 (seq %u)", seq);
  return seq;
}

/* 수동 조작 (CMD_DRIVE): ACK·재전송 없이 바로 보낸다 (HEARTBEAT처럼).
 * 50 ms마다 계속 오는 명령이라 하나가 빠져도 다음 것이 오고, 200 ms 동안 안 오면 Mega가 스스로 선다 (C-F-18).
 * 속도는 브리지에서도 ±300 mm/s로 한 번 더 자른다 (C-NF-07, Mega도 자름)
 * --verbose면 받은 drive마다 값과 앞 drive와의 간격을 찍는다. drive에는 ack가 없어서, 판단 파트가
 * 수동 제어 시험(연동 문서 9장: 50 ms 간격, ±300 이내, 끊기면 0, 0)을 이 화면으로 확인한다 */
#define DRIVE_VMAX 300
static void send_drive(client_t *c, double l, double r) {
  static uint64_t last_err_ms = 0, last_drive_ms = 0;
  int ok = (ser_fd >= 0 && mega_ready);
  double l0 = l, r0 = r;
  if (l >  DRIVE_VMAX) l =  DRIVE_VMAX;
  if (l < -DRIVE_VMAX) l = -DRIVE_VMAX;
  if (r >  DRIVE_VMAX) r =  DRIVE_VMAX;
  if (r < -DRIVE_VMAX) r = -DRIVE_VMAX;
  if (opt.verbose) {
    uint64_t t = now_ms();
    char gap[48], cut[64];
    if (last_drive_ms) snprintf(gap, sizeof(gap), "앞 drive 뒤 %llu ms", (unsigned long long)(t - last_drive_ms));
    else snprintf(gap, sizeof(gap), "첫 drive");
    if (l != l0 || r != r0) snprintf(cut, sizeof(cut), " (받은 값 %.0f %.0f를 ±%d으로 자름)", l0, r0, DRIVE_VMAX);
    else cut[0] = 0;
    logmsg("drive %+ld %+ld, %s%s%s", lround(l), lround(r), gap, cut, ok ? "" : " [Mega 없음: 안 보냄]");
    last_drive_ms = t;
  }
  if (!ok) {                                           /* 50 ms마다 오므로 안내는 1초에 한 번 */
    if (now_ms() - last_err_ms >= 1000) {
      last_err_ms = now_ms();
      client_send(c, "{\"type\":\"ack\",\"cmd\":\"drive\",\"ok\":false,\"code\":\"NO_MEGA\"}");
    }
    return;
  }
  uint8_t pl[4], f[FRAME_OVERHEAD + 4];
  wr_i16(pl, (int16_t)lround(l));
  wr_i16(pl + 2, (int16_t)lround(r));
  size_t n = frame_encode(f, MSG_CMD_DRIVE, 0, pl, 4);   /* SEQ 0: ACK를 기다리지 않는 프레임 (HEARTBEAT와 같음) */
  if (ser_write(f, n) != 0) logmsg("Mega로 쓰기 실패 (drive)");
}

static void bridge_brake(const char *why) {
  if (ser_fd < 0 || !mega_ready) return;
  send_command(MSG_CMD_BRAKE, NULL, 0, "\"bridge\"");
  char line[256];
  snprintf(line, sizeof(line), "{\"type\":\"bridge\",\"event\":\"brake\",\"reason\":\"%s\"}", why);
  broadcast(line);
  logmsg("BRAKE 보냄 (%s)", why);
}

/* ------------------------------------------------------------ Mega에서 온 프레임 -> JSON */

static const char *tf(int b) { return b ? "true" : "false"; }

static void on_frame(uint8_t type, uint16_t seq, const uint8_t *p, uint8_t len, void *ctx) {
  (void)seq; (void)ctx;
  char line[1024], idp[160];
  ser_heard = 1;
  if (!mega_ready) { mega_ready = 1; hb_due = 0; }    /* Mega 펌웨어가 돈다: 이제 HEARTBEAT·명령을 보냄 */
  switch (type) {
    case MSG_CMD_ACK: {
      if (len != 6) return;
      uint16_t ref = rd_u16(p);
      uint8_t rtype = p[2], code = p[3];
      pending_t *pp = NULL;
      for (int i = 0; i < MAX_PENDING; i++)
        if (pend[i].used && pend[i].seq == ref && pend[i].type == rtype) { pp = &pend[i]; break; }
      if (!pp) return;                                 /* 다시 보낸 명령의 중복 ACK는 무시 */
      id_part(idp, sizeof(idp), pp->id);
      snprintf(line, sizeof(line),
               "{\"type\":\"ack\",\"seq\":%u,\"cmd\":\"%s\"%s,\"ok\":%s,\"code\":\"%s\",\"latency_us\":%u,\"round_trip_ms\":%llu}",
               ref, msg_name(rtype), idp, tf(code == ACK_OK), ack_name(code), rd_u16(p + 4),
               (unsigned long long)(now_ms() - pp->first_ms));
      pp->used = 0;
      broadcast(line);
      if (code == ACK_OK) running_add(ref, rtype);
      if (code != ACK_OK) logmsg("거부: %s seq %u -> %s", msg_name(rtype), ref, ack_name(code));
      return;
    }
    case MSG_CMD_DONE: {
      if (len != 21) return;
      uint16_t ref = rd_u16(p);
      uint8_t rtype = p[2], res = p[3], rsn = p[4];
      int32_t tgt = rd_i32(p + 5), act = rd_i32(p + 9);
      int16_t hd = rd_i16(p + 13);
      uint16_t vmax = rd_u16(p + 15);
      uint32_t dur = rd_u32(p + 17);
      id_part(idp, sizeof(idp), seqmap_id(ref, rtype));
      int n = snprintf(line, sizeof(line), "{\"type\":\"done\",\"seq\":%u,\"cmd\":\"%s\"%s,\"result\":\"%s\",\"reason\":\"%s\"",
                       ref, msg_name(rtype), idp, res_name(res), rsn_name(rsn));
      if (rtype == MSG_CMD_MOVE) {
        char hds[32];
        if (hd == 0x7FFF) snprintf(hds, sizeof(hds), "null"); else snprintf(hds, sizeof(hds), "%.1f", hd / 10.0);
        n += snprintf(line + n, sizeof(line) - n,
                      ",\"target_mm\":%d,\"actual_mm\":%d,\"error_mm\":%d,\"heading_deg\":%s,\"vmax_mmps\":%u",
                      tgt, act, tgt - act, hds, vmax);
      } else if (rtype == MSG_CMD_ROTATE) {
        n += snprintf(line + n, sizeof(line) - n,
                      ",\"target_deg\":%.1f,\"actual_deg\":%.1f,\"error_deg\":%.1f,\"vmax_dps\":%.1f",
                      tgt / 10.0, act / 10.0, (tgt - act) / 10.0, vmax / 10.0);
      } else {
        n += snprintf(line + n, sizeof(line) - n, ",\"brake_mm\":%d,\"v0_mmps\":%u", act, vmax);
      }
      snprintf(line + n, sizeof(line) - n, ",\"duration_ms\":%u}", dur);
      running_del(ref, rtype);
      broadcast(line);
      if (opt.verbose || res != RES_OK) logmsg("DONE %s seq %u %s %s", msg_name(rtype), ref, res_name(res), rsn_name(rsn));
      return;
    }
    case MSG_TELEMETRY: {
      if (len != 42) return;
      uint32_t t = rd_u32(p);
      uint8_t mode = p[4], fl = p[5];
      int16_t front = rd_i16(p + 36), rear = rd_i16(p + 38);
      snprintf(line, sizeof(line),
               "{\"type\":\"tel\",\"t_ms\":%u,\"mode\":\"%s\",\"cmd_seq\":%u,\"v_mmps\":%d,\"vl_mmps\":%d,\"vr_mmps\":%d,"
               "\"cmd_dist_mm\":%d,\"odo_mm\":%d,\"x_mm\":%d,\"y_mm\":%d,\"yaw_deg\":%.2f,\"yaw_rate_dps\":%.1f,"
               "\"front_mm\":%d,\"rear_mm\":%d,\"batt_v\":%.1f,\"estop\":%s,\"link\":%s,\"imu_ok\":%s,"
               "\"front_ok\":%s,\"rear_ok\":%s,\"driver_ok\":%s,\"low_batt\":%s}",
               t, mode_name(mode), rd_u16(p + 6), rd_i16(p + 8), rd_i16(p + 10), rd_i16(p + 12),
               rd_i32(p + 14), rd_i32(p + 18), rd_i32(p + 22), rd_i32(p + 26), rd_i32(p + 30) / 100.0,
               rd_i16(p + 34) / 10.0, front, rear, rd_u16(p + 40) / 10.0,
               tf(fl & FL_ESTOP), tf(fl & FL_LINK_UP), tf(fl & FL_IMU_OK), tf(fl & FL_FRONT_ALIVE),
               tf(fl & FL_REAR_ALIVE), tf(fl & FL_DRIVER_OK), tf(fl & FL_LOW_BATT));
      broadcast(line);
      if (csv) {
        fprintf(csv, "%u,%s,%u,%d,%d,%d,%d,%d,%d,%d,%.2f,%.1f,%d,%d,%.1f,%u\n", t, mode_name(mode), rd_u16(p + 6),
                rd_i16(p + 8), rd_i16(p + 10), rd_i16(p + 12), rd_i32(p + 14), rd_i32(p + 18), rd_i32(p + 22),
                rd_i32(p + 26), rd_i32(p + 30) / 100.0, rd_i16(p + 34) / 10.0, front, rear, rd_u16(p + 40) / 10.0, fl);
      }
      return;
    }
    case MSG_EVENT: {
      if (len != 14) return;
      uint8_t code = p[0], arg = p[1];
      int16_t a = rd_i16(p + 2), b = rd_i16(p + 4), c = rd_i16(p + 6);
      uint16_t d = rd_u16(p + 8);
      uint32_t t = rd_u32(p + 10);
      int n = snprintf(line, sizeof(line), "{\"type\":\"event\",\"event\":\"%s\",\"t_ms\":%u", ev_name(code), t);
      switch (code) {
        case EV_AEB:
          n += snprintf(line + n, sizeof(line) - n,
                        ",\"sensor\":\"%s\",\"dist_mm\":%d,\"v_mmps\":%d,\"detect_to_stop_ms\":%.1f,\"last_to_stop_us\":%u",
                        arg == 0 ? "front" : "rear", a, b, c / 10.0, d);
          break;
        case EV_ESTOP:
          n += snprintf(line + n, sizeof(line) - n, ",\"reason\":\"%s\"", rsn_name(arg));
          break;
        case EV_STOPPED:
          n += snprintf(line + n, sizeof(line) - n, ",\"reason\":\"%s\",\"v0_mmps\":%d,\"brake_mm\":%d,\"stop_ms\":%d,\"front_mm\":%d",
                        rsn_name(arg), a, b, c, (int16_t)d);
          break;
        case EV_HB_LOST:
        case EV_LINK_DOWN:
          n += snprintf(line + n, sizeof(line) - n, ",\"silent_ms\":%d", a);
          break;
        case EV_LOW_BATT:
          n += snprintf(line + n, sizeof(line) - n, ",\"batt_v\":%.1f", a / 10.0);
          break;
        case EV_CAL_DONE:
          n += snprintf(line + n, sizeof(line) - n, ",\"ok\":%s,\"bias_dps\":%.3f,\"spread_dps\":%.2f", tf(arg), a / 1000.0, b / 100.0);
          break;
        default:
          break;
      }
      snprintf(line + n, sizeof(line) - n, "}");
      broadcast(line);
      if (code != EV_LINK_UP) logmsg("Mega 사건: %s", line);
      return;
    }
    case MSG_BOOT: {
      if (len != 14) return;
      static const char *imu[] = { "none", "ok", "unstable" };
      snprintf(line, sizeof(line),
               "{\"type\":\"boot\",\"fw\":\"%u.%u\",\"driver_ok\":%s,\"imu\":\"%s\",\"gyro_bias_dps\":%.3f,"
               "\"hb_ms\":%u,\"aeb_mm\":%u,\"tel_ms\":%u,\"reset_cause\":%u,\"sonar\":\"%s\"}",
               p[0], p[1], tf(p[2]), p[3] < 3 ? imu[p[3]] : "?", rd_i16(p + 4) / 1000.0,
               rd_u16(p + 6), rd_u16(p + 8), rd_u16(p + 10), p[12], p[13] ? "uart" : "pulse");
      for (int i = 0; i < MAX_PENDING; i++) {          /* Mega가 다시 켜졌으니 기다리던 명령은 없던 일 */
        if (!pend[i].used) continue;
        char l2[256];
        id_part(idp, sizeof(idp), pend[i].id);
        snprintf(l2, sizeof(l2), "{\"type\":\"ack\",\"seq\":%u,\"cmd\":\"%s\"%s,\"ok\":false,\"code\":\"MEGA_RESET\"}",
                 pend[i].seq, msg_name(pend[i].type), idp);
        broadcast(l2);
        pend[i].used = 0;
      }
      running_abort("MEGA_RESET");
      broadcast(line);
      logmsg("Mega 부팅: %s", line);
      return;
    }
    case MSG_STATUS: {
      if (len != 20 && len != 22) return;                 /* 22: 펌웨어 1.1부터 rot_lag_ms 추가 */
      snprintf(line, sizeof(line),
               "{\"type\":\"status\",\"tick_max_us\":%u,\"reflect_max_us\":%u,\"gyro_gap_max_us\":%u,\"enc_gap_max_us\":%u,"
               "\"i2c_fail\":%u,\"crc_err\":%u,\"tel_skip\":%u,\"rx_frames\":%u,\"gyro_bias_dps\":%.3f,\"mode\":\"%s\","
               "\"estop_reason\":\"%s\",\"rot_lag_ms\":%d,\"bridge_crc_err\":%u}",
               rd_u16(p), rd_u16(p + 2), rd_u16(p + 4), rd_u16(p + 6), rd_u16(p + 8), rd_u16(p + 10), rd_u16(p + 12),
               rd_u16(p + 14), rd_i16(p + 16) / 1000.0, mode_name(p[18]), rsn_name(p[19]),
               len >= 22 ? (int)rd_u16(p + 20) : -1, parser.crc_err);
      broadcast(line);
      return;
    }
    case MSG_LOG: {
      char esc[512];
      json_escape(esc, sizeof(esc), (const char *)p, len);
      snprintf(line, sizeof(line), "{\"type\":\"log\",\"text\":\"%s\"}", esc);
      broadcast(line);
      logmsg("Mega: %.*s", len, (const char *)p);
      return;
    }
    default:
      return;
  }
}

/* ------------------------------------------------------------ 판단 모듈 명령 처리 */

static void reply_error(client_t *c, const char *msg, const char *id) {
  char line[512], idp[160];
  id_part(idp, sizeof(idp), id);
  snprintf(line, sizeof(line), "{\"type\":\"error\"%s,\"msg\":\"%s\"}", idp, msg);
  client_send(c, line);
}

static int clamp_i16(double v, int16_t *out) {
  if (!isfinite(v) || v > 32767 || v < -32768) return 0;
  *out = (int16_t)lround(v);
  return 1;
}

static void handle_line(client_t *c, const char *s) {
  if (c->is_ctrl) {
    c->last_rx_ms = now_ms();                         /* 무엇이든 받으면 판단 모듈이 살아 있음 */
    if (!c->alive) { c->alive = 1; logmsg("판단 모듈 응답 재개: HEARTBEAT 다시 보냄"); }
  }
  while (*s == ' ' || *s == '\t') s++;
  if (!*s) return;
  jobj_t o;
  if (json_parse_flat(s, &o) != 0) { reply_error(c, "JSON 형식 오류", NULL); return; }
  const jkv_t *idkv = json_get(&o, "id");
  if (idkv && strlen(idkv->raw) >= sizeof(idkv->raw) - 1) { reply_error(c, "id가 너무 김 (126바이트 이하)", NULL); return; }
  const char *id = idkv ? idkv->raw : "";
  const char *cmd = json_str(&o, "cmd");
  if (!cmd) { reply_error(c, "cmd가 없음", id); return; }
  if (!strcmp(cmd, "ping")) return;
  if (!c->is_ctrl) { reply_error(c, "보기 전용 연결이라 명령을 보낼 수 없음", id); return; }

  uint8_t pl[8];
  double v;
  int16_t a, b;
  if (!strcmp(cmd, "move")) {
    if (!json_num(&o, "dist_mm", &v) || !clamp_i16(v, &a)) { reply_error(c, "move에는 dist_mm(정수)가 필요", id); return; }
    b = 0;
    if (json_num(&o, "speed_mmps", &v) && !clamp_i16(v, &b)) { reply_error(c, "speed_mmps 범위 오류", id); return; }
    wr_i16(pl, a); wr_i16(pl + 2, b);
    send_command(MSG_CMD_MOVE, pl, 4, id);
  } else if (!strcmp(cmd, "rotate")) {
    if (!json_num(&o, "angle_deg", &v) || !clamp_i16(v * 10.0, &a)) { reply_error(c, "rotate에는 angle_deg가 필요", id); return; }
    b = 0;
    if (json_num(&o, "rate_dps", &v) && !clamp_i16(v, &b)) { reply_error(c, "rate_dps 범위 오류", id); return; }
    wr_i16(pl, a); wr_i16(pl + 2, b);
    send_command(MSG_CMD_ROTATE, pl, 4, id);
  } else if (!strcmp(cmd, "drive")) {
    double l, r;
    if (!json_num(&o, "v_left", &l) || !json_num(&o, "v_right", &r) || !isfinite(l) || !isfinite(r)) {
      reply_error(c, "drive에는 v_left, v_right(mm/s, + 전진)가 필요", id); return;
    }
    send_drive(c, l, r);
  } else if (!strcmp(cmd, "brake")) {
    send_command(MSG_CMD_BRAKE, NULL, 0, id);
  } else if (!strcmp(cmd, "clear_estop")) {
    send_command(MSG_CLEAR_ESTOP, NULL, 0, id);
  } else if (!strcmp(cmd, "set")) {
    const char *param = json_str(&o, "param");
    int pid = !param ? 0 : !strcmp(param, "tel_ms") ? PARAM_TEL_MS : !strcmp(param, "hb_ms") ? PARAM_HB_MS
            : !strcmp(param, "aeb_mm") ? PARAM_AEB_MM : 0;
    if (!pid || !json_num(&o, "value", &v)) { reply_error(c, "set에는 param(tel_ms|hb_ms|aeb_mm)과 value가 필요", id); return; }
    if (!isfinite(v) || fabs(v) > 1e6) { reply_error(c, "set value 범위 오류", id); return; }
    pl[0] = (uint8_t)pid;
    wr_i32(pl + 1, (int32_t)lround(v));
    send_command(MSG_SET_PARAM, pl, 5, id);
  } else if (!strcmp(cmd, "calibrate")) {
    send_command(MSG_CMD_CALIBRATE, NULL, 0, id);
  } else if (!strcmp(cmd, "test")) {
    const char *k = json_str(&o, "kind");
    int kind = !k ? -1 : !strcmp(k, "wheel") ? 1 : !strcmp(k, "enc") ? 2 : !strcmp(k, "stop") ? 0 : -1;
    if (kind < 0) { reply_error(c, "test에는 kind(wheel|enc|stop)가 필요", id); return; }
    pl[0] = (uint8_t)kind;
    send_command(MSG_CMD_TEST, pl, 1, id);
  } else if (!strcmp(cmd, "status")) {
    send_command(MSG_GET_STATUS, NULL, 0, id);
  } else {
    reply_error(c, "모르는 cmd", id);
  }
}

/* ------------------------------------------------------------ 연결 관리 */

static void client_close(client_t *c, const char *why) {
  if (c->fd < 0) return;
  int was_ctrl = c->is_ctrl;
  logmsg("클라이언트 종료 %s (%s)%s", c->addr, why, was_ctrl ? " [조종]" : "");
  close(c->fd);
  c->fd = -1;
  c->is_ctrl = 0;
  c->in_n = c->out_n = 0;
  if (was_ctrl) bridge_brake("판단 모듈 연결 끊김");    /* HEARTBEAT도 여기서 멈춤 (조종 클라이언트 없음) */
}

static void accept_client(int lfd) {
  struct sockaddr_in sa;
  socklen_t sl = sizeof(sa);
  int fd = accept(lfd, (struct sockaddr *)&sa, &sl);
  if (fd < 0) return;
  client_t *c = NULL;
  for (int i = 0; i < MAX_CLIENTS; i++) if (clients[i].fd < 0) { c = &clients[i]; break; }
  if (!c) { close(fd); return; }
  int one = 1;
  setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));
  fcntl(fd, F_SETFL, fcntl(fd, F_GETFL) | O_NONBLOCK);
  c->fd = fd;
  c->is_ctrl = (ctrl_client() == NULL);
  c->alive = 1;
  c->last_rx_ms = now_ms();
  c->in_n = c->out_n = 0;
  c->skip_line = 0;
  snprintf(c->addr, sizeof(c->addr), "%s:%d", inet_ntoa(sa.sin_addr), ntohs(sa.sin_port));
  logmsg("클라이언트 연결 %s (%s)", c->addr, c->is_ctrl ? "조종" : "보기 전용");
  char line[200];
  snprintf(line, sizeof(line), "{\"type\":\"bridge\",\"event\":\"connected\",\"role\":\"%s\",\"mega\":%s,\"client_timeout_ms\":%d}",
           c->is_ctrl ? "control" : "monitor", tf(ser_fd >= 0 && mega_ready), opt.client_timeout_ms);
  client_send(c, line);
}

static void read_client(client_t *c) {
  char buf[4096];
  ssize_t r = recv(c->fd, buf, sizeof(buf), 0);
  if (r == 0) { client_close(c, "연결 닫힘"); return; }
  if (r < 0) {
    if (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR) return;
    client_close(c, "읽기 오류");
    return;
  }
  for (ssize_t i = 0; i < r && c->fd >= 0; i++) {
    char ch = buf[i];
    if (ch == '\n') {
      if (c->skip_line) { c->skip_line = 0; c->in_n = 0; continue; }
      c->in[c->in_n] = 0;
      if (c->in_n && c->in[c->in_n - 1] == '\r') c->in[c->in_n - 1] = 0;
      handle_line(c, c->in);
      c->in_n = 0;
    } else if (c->skip_line) {
      continue;
    } else if (c->in_n + 1 < sizeof(c->in)) {
      c->in[c->in_n++] = ch;
    } else {
      reply_error(c, "한 줄이 너무 김 (8 KB 이하)", NULL);
      c->in_n = 0;
      c->skip_line = 1;                              /* 나머지를 다음 명령으로 읽지 않게 줄 끝까지 버림 */
    }
  }
}

static void serial_try_open(uint64_t now) {
  if (ser_fd >= 0 || now < ser_retry_ms) return;
  ser_retry_ms = now + 1000;
  int ambiguous = 0;
  const char *path = opt.serial ? opt.serial : serial_find(&ambiguous);
  static int warned = 0;
  if (!path) {
    if (!warned && ambiguous)
      logmsg("Mega 포트를 못 고름: CH340·Arduino 장치가 %d개 있음. ls -l /dev/serial/by-path 로 Mega를 찾아 --serial로 지정", ambiguous);
    else if (!warned)
      logmsg("Mega 포트를 못 찾음: /dev/serial/by-id에 CH340(1a86)·Arduino 이름이 없음. 꽂혔는지 보거나 --serial로 지정");
    warned = 1;
    return;
  }
  warned = 0;
  int fd = serial_open(path, opt.baud);
  if (fd < 0) return;
  ser_fd = fd;
  ser_open_ms = now;
  ser_heard = 0;
  mega_ready = 0;
  snprintf(ser_path, sizeof(ser_path), "%s", path);
  parser.n = 0;
  logmsg("Mega 연결: %s %d bps (포트를 열면 Mega가 리셋됨, BOOT 대기)", ser_path, opt.baud);
  broadcast("{\"type\":\"bridge\",\"event\":\"mega_connected\"}");
}

static void serial_lost(void) {
  logmsg("Mega 연결 끊김: %s", ser_path);
  close(ser_fd);
  ser_fd = -1;
  mega_ready = 0;
  ser_retry_ms = now_ms() + 1000;
  for (int i = 0; i < MAX_PENDING; i++) {             /* 기다리던 명령마다 거부로 답함 (판단 모듈이 답 없이 기다리지 않게) */
    if (!pend[i].used) continue;
    char l2[256], idp[160];
    id_part(idp, sizeof(idp), pend[i].id);
    snprintf(l2, sizeof(l2), "{\"type\":\"ack\",\"seq\":%u,\"cmd\":\"%s\"%s,\"ok\":false,\"code\":\"MEGA_LOST\"}",
             pend[i].seq, msg_name(pend[i].type), idp);
    broadcast(l2);
    pend[i].used = 0;
  }
  running_abort("MEGA_LOST");
  broadcast("{\"type\":\"bridge\",\"event\":\"mega_lost\"}");
}

/* ------------------------------------------------------------ 주기 작업 */

static void timers(uint64_t now) {
  client_t *c = ctrl_client();

  /* 포트를 연 지 5초가 지나도 프레임이 하나도 안 오면 Mega가 아닐 수 있음 (--serial을 잘못 줌, 다른 장치) */
  if (ser_fd >= 0 && !ser_heard && now - ser_open_ms > 5000) {
    ser_heard = 1;                                     /* 한 번만 알림 */
    logmsg("경고: %s 에서 5초 동안 Mega 응답이 없음. 포트가 맞는지, 펌웨어가 올라갔는지 확인", ser_path);
    broadcast("{\"type\":\"bridge\",\"event\":\"mega_silent\"}");
  }

  /* 판단 모듈 무응답 감시: client-timeout 동안 아무것도 안 오면 BRAKE, HEARTBEAT 멈춤 */
  if (c && c->alive && opt.client_timeout_ms > 0 && now - c->last_rx_ms > (uint64_t)opt.client_timeout_ms) {
    c->alive = 0;
    char line[160];
    snprintf(line, sizeof(line), "{\"type\":\"bridge\",\"event\":\"client_timeout\",\"silent_ms\":%llu}",
             (unsigned long long)(now - c->last_rx_ms));
    broadcast(line);
    bridge_brake("판단 모듈 무응답");
  }

  /* HEARTBEAT 25 ms: Mega 펌웨어가 돌고 있고, 살아 있는 조종 클라이언트가 있을 때만 */
  if (ser_fd >= 0 && mega_ready && c && c->alive && now >= hb_due) {
    uint8_t f[FRAME_OVERHEAD];
    size_t n = frame_encode(f, MSG_HEARTBEAT, 0, NULL, 0);
    ser_write(f, n);
    hb_due = (now - hb_due > HB_PERIOD_MS) ? now + HB_PERIOD_MS : hb_due + HB_PERIOD_MS;
  }

  /* ACK 기다리기: 없으면 같은 SEQ로 다시, 끝내 없으면 TIMEOUT 통보 */
  for (int i = 0; i < MAX_PENDING; i++) {
    pending_t *p = &pend[i];
    if (!p->used || now < p->due_ms) continue;
    if (p->tries <= ACK_RETRIES) {
      p->tries++;
      p->due_ms = now + ACK_TIMEOUT_MS;
      ser_write(p->frame, p->flen);
      if (opt.verbose) logmsg("재전송 %s seq %u (%d번째)", msg_name(p->type), p->seq, p->tries);
    } else {
      char line[256], idp[160];
      id_part(idp, sizeof(idp), p->id);
      snprintf(line, sizeof(line), "{\"type\":\"ack\",\"seq\":%u,\"cmd\":\"%s\"%s,\"ok\":false,\"code\":\"TIMEOUT\"}",
               p->seq, msg_name(p->type), idp);
      broadcast(line);
      logmsg("ACK 없음: %s seq %u", msg_name(p->type), p->seq);
      p->used = 0;
      /* ACK만 못 받았을 뿐 Mega가 실행 중일 수 있다 (Mega -> 파이 방향만 끊긴 경우 등). 움직임 명령이면 세워 둔다 */
      if (p->type == MSG_CMD_MOVE || p->type == MSG_CMD_ROTATE || p->type == MSG_CMD_TEST) bridge_brake("ACK 없는 움직임 명령");
    }
  }
}

static int next_timeout_ms(uint64_t now) {
  uint64_t t = now + 20;
  client_t *c = ctrl_client();
  if (ser_fd >= 0 && mega_ready && c && c->alive && hb_due < t) t = hb_due;
  for (int i = 0; i < MAX_PENDING; i++) if (pend[i].used && pend[i].due_ms < t) t = pend[i].due_ms;
  return t > now ? (int)(t - now) : 0;
}

/* ------------------------------------------------------------ main */

static void on_signal(int s) { (void)s; stop_flag = 1; }

static void usage(const char *p) {
  fprintf(stderr,
          "사용법: %s [--serial /dev/ttyUSB0] [--baud 115200] [--host 0.0.0.0] [--port 5000]\n"
          "          [--client-timeout 500] [--log run.csv] [--verbose]\n"
          "  --client-timeout ms : 판단 모듈이 이 시간 동안 아무 줄도 안 보내면 BRAKE (0 = 끔)\n"
          "  --verbose           : 모든 done, 재전송, 받은 drive(값과 앞 drive와의 간격)를 찍음\n", p);
}

int main(int argc, char **argv) {
  static struct option lo[] = {
    { "serial", required_argument, 0, 's' }, { "baud", required_argument, 0, 'b' },
    { "host", required_argument, 0, 'H' },   { "port", required_argument, 0, 'p' },
    { "client-timeout", required_argument, 0, 't' }, { "log", required_argument, 0, 'l' },
    { "verbose", no_argument, 0, 'v' },      { "help", no_argument, 0, 'h' }, { 0, 0, 0, 0 } };
  int ch;
  while ((ch = getopt_long(argc, argv, "s:b:H:p:t:l:vh", lo, NULL)) != -1) {
    switch (ch) {
      case 's': opt.serial = optarg; break;
      case 'b': opt.baud = atoi(optarg); break;
      case 'H': opt.host = optarg; break;
      case 'p': opt.port = atoi(optarg); break;
      case 't': opt.client_timeout_ms = atoi(optarg); break;
      case 'l': opt.log_path = optarg; break;
      case 'v': opt.verbose = 1; break;
      default: usage(argv[0]); return ch == 'h' ? 0 : 2;
    }
  }
  signal(SIGINT, on_signal);
  signal(SIGTERM, on_signal);
  signal(SIGPIPE, SIG_IGN);

  for (int i = 0; i < MAX_CLIENTS; i++) {
    clients[i].fd = -1;
    clients[i].out = malloc(OUTBUF_CAP);
    if (!clients[i].out) { perror("malloc"); return 1; }
  }
  if (opt.log_path) {
    csv = fopen(opt.log_path, "w");
    if (!csv) { perror(opt.log_path); return 1; }
    fprintf(csv, "t_ms,mode,cmd_seq,v,vl,vr,cmd_dist,odo,x,y,yaw,yaw_rate,front,rear,batt,flags\n");
  }

  int lfd = socket(AF_INET, SOCK_STREAM, 0);
  int one = 1;
  setsockopt(lfd, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));
  struct sockaddr_in sa;
  memset(&sa, 0, sizeof(sa));
  sa.sin_family = AF_INET;
  sa.sin_port = htons((uint16_t)opt.port);
  if (inet_pton(AF_INET, opt.host, &sa.sin_addr) != 1) { fprintf(stderr, "주소 오류: %s\n", opt.host); return 1; }
  if (bind(lfd, (struct sockaddr *)&sa, sizeof(sa)) != 0 || listen(lfd, 4) != 0) { perror("bind/listen"); return 1; }
  fcntl(lfd, F_SETFL, fcntl(lfd, F_GETFL) | O_NONBLOCK);
  logmsg("mcu_bridge 시작: TCP %s:%d, 판단 모듈 무응답 제한 %d ms", opt.host, opt.port, opt.client_timeout_ms);

  uint64_t last_flush = 0;
  while (!stop_flag) {
    uint64_t now = now_ms();
    serial_try_open(now);

    struct pollfd pf[2 + MAX_CLIENTS];
    int map[2 + MAX_CLIENTS];
    int n = 0;
    pf[n].fd = lfd; pf[n].events = POLLIN; map[n++] = -1;
    int ser_idx = -1;
    if (ser_fd >= 0) { ser_idx = n; pf[n].fd = ser_fd; pf[n].events = POLLIN; map[n++] = -2; }
    for (int i = 0; i < MAX_CLIENTS; i++) {
      if (clients[i].fd < 0) continue;
      pf[n].fd = clients[i].fd;
      pf[n].events = POLLIN | (clients[i].out_n ? POLLOUT : 0);
      map[n++] = i;
    }
    int r = poll(pf, (nfds_t)n, next_timeout_ms(now));
    if (r < 0 && errno != EINTR) { perror("poll"); break; }

    if (r > 0) {
      if (pf[0].revents & POLLIN) accept_client(lfd);
      if (ser_idx >= 0 && pf[ser_idx].revents) {
        uint8_t buf[2048];
        ssize_t got = read(ser_fd, buf, sizeof(buf));
        if (got > 0) parser_feed(&parser, buf, (size_t)got, on_frame, NULL);
        else if (got == 0 || (errno != EAGAIN && errno != EINTR)) serial_lost();
      }
      for (int k = 0; k < n; k++) {
        if (map[k] < 0) continue;
        client_t *c = &clients[map[k]];
        if (c->fd < 0) continue;
        if (pf[k].revents & (POLLIN | POLLHUP | POLLERR)) read_client(c);
        if (c->fd >= 0 && (pf[k].revents & POLLOUT)) flush_client(c);
      }
    }
    timers(now_ms());
    for (int i = 0; i < MAX_CLIENTS; i++) if (clients[i].fd >= 0 && clients[i].out_n) flush_client(&clients[i]);
    if (csv && now_ms() - last_flush > 1000) { fflush(csv); last_flush = now_ms(); }
  }

  logmsg("종료");
  if (ser_fd >= 0) {
    uint8_t f[FRAME_OVERHEAD];
    size_t fl = frame_encode(f, MSG_CMD_BRAKE, next_seq, NULL, 0);
    ser_write(f, fl);
    usleep(50000);
    close(ser_fd);
  }
  if (csv) fclose(csv);
  return 0;
}
