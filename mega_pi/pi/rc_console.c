/*
 * rc_console.c - 제어 모듈 시험용 콘솔 (판단 모듈 없이 사람이 명령을 넣어 봄)
 *
 * mcu_bridge에 TCP로 붙어, 짧게 친 명령을 JSON 한 줄로 바꿔 보내고 받은 JSON을 보여 준다.
 * 판단 모듈 담당자에게는 "이렇게 주고받으면 된다"는 예시도 된다.
 *
 *   ./rc_console                       127.0.0.1:5000
 *   ./rc_console 192.168.0.10 5000     다른 기기에서 브리지에 접속
 *   ./rc_console --monitor             보기 전용
 */
#define _GNU_SOURCE
#include <arpa/inet.h>
#include <errno.h>
#include <netdb.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <poll.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <time.h>
#include <unistd.h>

#include "json_mini.h"

static const char *HELP =
  "  m <mm> [mm/s]       이동 (음수 = 후진)          예) m 1000 200\n"
  "  r <도> [도/s]       제자리 회전 (+왼쪽/-오른쪽)   예) r 90\n"
  "  d <왼> <오> [초]    수동 주행: 좌/우 바퀴 mm/s를 50 ms마다 [초] 동안 (기본 1초), 끝나면 0 0   예) d 150 150 2\n"
  "  b  또는  x  또는 Enter   제동 (수동 주행도 멈춤)\n"
  "  clr                 비상 정지 해제\n"
  "  set tel|hb|aeb <값>  보고 주기 ms / 생존 신호 제한 ms / AEB 거리 mm\n"
  "  cal                 자이로 영점 다시 잡기 (서 있을 때)\n"
  "  stat                주기·지연 측정값\n"
  "  wheel / enc         바퀴 방향 점검 (바퀴를 띄우고!) / 엔코더 확인 (끝낼 때 b)\n"
  "  tel <초>            상태 보고를 몇 초마다 표시 (0 = 끔, 기본 0.5)\n"
  "  raw on|off          받은 JSON을 모두 그대로 표시\n"
  "  ping on|off         살아 있음 신호 (끄면 판단 모듈 무응답 시험)\n"
  "  j <JSON>            JSON 한 줄을 그대로 보냄   예) j {\"cmd\":\"move\",\"dist_mm\":300,\"id\":1}\n"
  "  q                   끝내기\n";

static int sock = -1;
static double tel_period = 0.5;
static int raw_all = 0, ping_on = 1, monitor = 0;
static long drive_l = 0, drive_r = 0;          /* d 명령: 수동 주행 값과 끝나는 시각 */
static double drive_end = 0, drive_last = 0;

static double mono(void) {
  struct timespec ts;
  clock_gettime(CLOCK_MONOTONIC, &ts);
  return ts.tv_sec + ts.tv_nsec / 1e9;
}

static void send_line(const char *s) {
  char buf[1100];
  int n = snprintf(buf, sizeof(buf), "%s\n", s);
  if (send(sock, buf, (size_t)n, MSG_NOSIGNAL) < 0) { perror("send"); exit(1); }
}

/* 사람이 읽기 쉬운 한국어 설명 */
static const char *ko(const char *code) {
  static const char *t[][2] = {
    { "RANGE", "범위 초과" }, { "BAD_LEN", "형식 오류" }, { "ESTOP", "비상 정지 중 (clr 필요)" },
    { "BUSY", "점검·보정·제동·수동 주행 중" }, { "SENSOR", "초음파 응답 없음" }, { "OBSTACLE", "장애물이 가까움" },
    { "NO_IMU", "자이로 없음" }, { "I2C", "모터 드라이버 통신 실패" }, { "TIMEOUT", "Mega 응답 없음 (움직임 명령이면 브리지가 BRAKE)" },
    { "NO_MEGA", "Mega 연결 안 됨 (또는 부팅 중)" }, { "MEGA_RESET", "Mega 리셋" }, { "MEGA_LOST", "Mega 연결 끊김" }, { "BRAKE", "제동 명령" },
    { "PREEMPT", "새 명령으로 중단" }, { "AEB", "초음파 긴급 제동" }, { "HB_LOST", "통신 두절" },
    { "STALL", "바퀴 걸림" }, { "OVERSPEED", "과속" }, { "IMU", "자이로 고장" },
    { "DIRECTION", "방향 이상 (설정 확인)" },
    { "STALE", "늦게 온 재전송이라 실행 안 함" } };
  for (size_t i = 0; i < sizeof(t) / sizeof(t[0]); i++) if (!strcmp(t[i][0], code)) return t[i][1];
  return NULL;
}

static void show(const char *line) {
  static double last_tel = 0;
  jobj_t o;
  if (json_parse_flat(line, &o) != 0) { printf("<< %s\n", line); return; }
  const char *type = json_str(&o, "type");
  if (type && !strcmp(type, "tel") && !raw_all) {
    if (tel_period <= 0 || mono() - last_tel < tel_period) return;
    last_tel = mono();
    double v = 0, vl = 0, vr = 0, cd = 0, odo = 0, x = 0, y = 0, yaw = 0, rate = 0, fr = 0, rr = 0, bt = 0;
    json_num(&o, "v_mmps", &v); json_num(&o, "vl_mmps", &vl); json_num(&o, "vr_mmps", &vr);
    json_num(&o, "cmd_dist_mm", &cd); json_num(&o, "odo_mm", &odo); json_num(&o, "x_mm", &x); json_num(&o, "y_mm", &y);
    json_num(&o, "yaw_deg", &yaw); json_num(&o, "yaw_rate_dps", &rate);
    json_num(&o, "front_mm", &fr); json_num(&o, "rear_mm", &rr); json_num(&o, "batt_v", &bt);
    const char *mode = json_str(&o, "mode");
    printf("   [%-6s] v %4.0f (L %4.0f R %4.0f) mm/s | 명령후 %5.0f mm | 누적 %6.0f mm | (%5.0f,%5.0f) | yaw %7.1f도 (%6.1f도/s) | 전방 %4.0f 후방 %4.0f | %.1f V\n",
           mode ? mode : "?", v, vl, vr, cd, odo, x, y, yaw, rate, fr, rr, bt);
    return;
  }
  const char *hint = NULL;
  const char *code = json_str(&o, "code");
  const char *reason = json_str(&o, "reason");
  if (code && strcmp(code, "OK")) hint = ko(code);
  else if (reason && strcmp(reason, "NONE")) hint = !strcmp(reason, "TIMEOUT") ? "너무 오래 걸림 (바퀴·설정 확인)" : ko(reason);
  if (hint) printf("<< %s   <- %s\n", line, hint);
  else printf("<< %s\n", line);
}

static void command(char *in) {
  char a[64] = "", b[64] = "", c[64] = "", d[64] = "", out[1100];
  int n = sscanf(in, "%63s %63s %63s %63s", a, b, c, d);
  if (n <= 0 || !strcmp(a, "b") || !strcmp(a, "x")) { drive_end = 0; send_line("{\"cmd\":\"brake\"}"); return; }
  if (!strcmp(a, "d") && n >= 3) {               /* 50 ms마다 보내는 것은 main 반복문이 함 */
    drive_l = strtol(b, NULL, 10); drive_r = strtol(c, NULL, 10);
    double sec = n >= 4 ? strtod(d, NULL) : 1.0;
    if (sec <= 0 || sec > 60) sec = 1.0;
    drive_end = mono() + sec; drive_last = 0;
    return;
  }
  if (!strcmp(a, "help")) { fputs(HELP, stdout); return; }
  if (!strcmp(a, "m") && n >= 2) {
    snprintf(out, sizeof(out), "{\"cmd\":\"move\",\"dist_mm\":%ld,\"speed_mmps\":%ld}", strtol(b, NULL, 10), n >= 3 ? strtol(c, NULL, 10) : 0L);
  } else if (!strcmp(a, "r") && n >= 2) {
    snprintf(out, sizeof(out), "{\"cmd\":\"rotate\",\"angle_deg\":%g,\"rate_dps\":%ld}", strtod(b, NULL), n >= 3 ? strtol(c, NULL, 10) : 0L);
  } else if (!strcmp(a, "clr")) {
    snprintf(out, sizeof(out), "{\"cmd\":\"clear_estop\"}");
  } else if (!strcmp(a, "set") && n >= 3) {
    const char *p = !strcmp(b, "tel") ? "tel_ms" : !strcmp(b, "hb") ? "hb_ms" : !strcmp(b, "aeb") ? "aeb_mm" : NULL;
    if (!p) { puts("set tel|hb|aeb <값>"); return; }
    snprintf(out, sizeof(out), "{\"cmd\":\"set\",\"param\":\"%s\",\"value\":%ld}", p, strtol(c, NULL, 10));
  } else if (!strcmp(a, "cal")) {
    snprintf(out, sizeof(out), "{\"cmd\":\"calibrate\"}");
  } else if (!strcmp(a, "stat")) {
    snprintf(out, sizeof(out), "{\"cmd\":\"status\"}");
  } else if (!strcmp(a, "wheel") || !strcmp(a, "enc")) {
    snprintf(out, sizeof(out), "{\"cmd\":\"test\",\"kind\":\"%s\"}", a);
  } else if (!strcmp(a, "tel")) {
    tel_period = n >= 2 ? strtod(b, NULL) : 0.5; return;
  } else if (!strcmp(a, "raw")) {
    raw_all = !strcmp(b, "on"); return;
  } else if (!strcmp(a, "ping")) {
    ping_on = strcmp(b, "off") != 0; printf("ping %s\n", ping_on ? "켬" : "끔"); return;
  } else if (!strcmp(a, "j")) {
    const char *js = strchr(in, 'j');
    send_line(js + 1); return;
  } else {
    puts("모르는 명령. help"); return;
  }
  send_line(out);
}

int main(int argc, char **argv) {
  const char *host = "127.0.0.1", *port = "5000";
  int pos = 0;
  for (int i = 1; i < argc; i++) {
    if (!strcmp(argv[i], "--monitor")) monitor = 1;
    else if (pos == 0) { host = argv[i]; pos++; }
    else if (pos == 1) { port = argv[i]; pos++; }
  }
  struct addrinfo hints = { 0 }, *res;
  hints.ai_family = AF_INET;
  hints.ai_socktype = SOCK_STREAM;
  if (getaddrinfo(host, port, &hints, &res) != 0) { fprintf(stderr, "주소를 찾을 수 없음: %s\n", host); return 1; }
  sock = socket(res->ai_family, res->ai_socktype, 0);
  if (connect(sock, res->ai_addr, res->ai_addrlen) != 0) { perror("connect (mcu_bridge가 실행 중인가요?)"); return 1; }
  freeaddrinfo(res);
  int one = 1;
  setsockopt(sock, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));
  if (monitor) ping_on = 0;
  printf("mcu_bridge %s:%s 연결\n%s", host, port, HELP);

  char rx[16384], kb[2048];
  size_t rx_n = 0, kb_n = 0;
  double last_ping = 0;
  for (;;) {
    struct pollfd pf[2] = { { 0, POLLIN, 0 }, { sock, POLLIN, 0 } };
    int r = poll(pf, 2, drive_end > 0 ? 10 : 50);
    if (r < 0 && errno != EINTR) break;
    if (drive_end > 0) {                           /* 수동 주행: 50 ms마다 drive, 끝나면 0 0 한 번 */
      char js[128];
      if (mono() >= drive_end) {
        drive_end = 0;
        send_line("{\"cmd\":\"drive\",\"v_left\":0,\"v_right\":0}");
      } else if (mono() - drive_last >= 0.05) {
        snprintf(js, sizeof(js), "{\"cmd\":\"drive\",\"v_left\":%ld,\"v_right\":%ld}", drive_l, drive_r);
        send_line(js);
        drive_last = mono();
      }
    }
    if (ping_on && mono() - last_ping >= 0.1) { send_line("{\"cmd\":\"ping\"}"); last_ping = mono(); }
    if (pf[1].revents & (POLLIN | POLLHUP)) {
      ssize_t g = recv(sock, rx + rx_n, sizeof(rx) - rx_n - 1, 0);
      if (g <= 0) { puts("!! 브리지 연결이 끊겼어요"); break; }
      rx_n += (size_t)g;
      char *start = rx, *nl;
      while ((nl = memchr(start, '\n', rx_n - (size_t)(start - rx)))) {
        *nl = 0;
        show(start);
        start = nl + 1;
      }
      rx_n -= (size_t)(start - rx);
      memmove(rx, start, rx_n);
      if (rx_n >= sizeof(rx) - 1) rx_n = 0;
      fflush(stdout);
    }
    if (pf[0].revents & (POLLIN | POLLHUP)) {
      /* fgets는 여러 줄을 한꺼번에 버퍼에 담아 poll이 다음 줄을 놓치므로, read로 직접 줄을 나눈다 */
      ssize_t g = read(0, kb + kb_n, sizeof(kb) - kb_n - 1);
      if (g <= 0) break;
      kb_n += (size_t)g;
      int quit = 0;
      char *start = kb, *nl;
      while (!quit && (nl = memchr(start, '\n', kb_n - (size_t)(start - kb)))) {
        *nl = 0;
        start[strcspn(start, "\r")] = 0;
        if (!strcmp(start, "q")) quit = 1;
        else if (monitor && strncmp(start, "tel", 3) && strncmp(start, "raw", 3)) puts("보기 전용입니다");
        else command(start);
        start = nl + 1;
      }
      if (quit) break;
      kb_n -= (size_t)(start - kb);
      memmove(kb, start, kb_n);
      if (kb_n >= sizeof(kb) - 1) kb_n = 0;
    }
  }
  if (!monitor) send_line("{\"cmd\":\"brake\"}");
  close(sock);
  return 0;
}
