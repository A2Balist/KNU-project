// 시뮬레이션 Mega를 가상 시리얼(PTY)로 내보낸다: 진짜 mcu_bridge를 붙여 끝에서 끝까지 시험하기 위함
//   - 시뮬레이터 시각을 실제 시각에 맞춰 돌림
//   - 포트를 연 순간 Mega가 리셋되는 것과 Mega 2560 부트로더(stk500v2)를 흉내 냄:
//       리셋 뒤 1초 안에 바이트가 오면 부트로더에 머물고, 바이트가 3초 동안 끊겨야 펌웨어가 시작됨
#include "Arduino.h"
#include "sim.h"
#include "protocol.h"
extern "C" {
#include "rc_link.h"
}
#include <fcntl.h>
#include <poll.h>
#include <signal.h>
#include <stdlib.h>
#include <termios.h>
#include <time.h>
#include <unistd.h>
#include <string>

static uint64_t real_us() { timespec ts; clock_gettime(CLOCK_MONOTONIC, &ts); return (uint64_t)ts.tv_sec * 1000000ULL + ts.tv_nsec / 1000; }
static int mfd = -1;
static void from_bridge(uint8_t type, uint16_t seq, const uint8_t *p, uint8_t len, void *) {
  bridge_send(type, p, len, seq);
}
int main(int argc, char **argv) {
  const char *link = argc > 1 ? argv[1] : "/tmp/megapty";
  double front = argc > 2 ? atof(argv[2]) : -1;
  bool drop_ack = argc > 3 && !strcmp(argv[3], "dropack");     // Mega -> 파이 방향에서 ACK만 사라지는 고장
  W.front_obs_x = front;
  g_hb_on = false;
  mfd = posix_openpt(O_RDWR | O_NOCTTY);
  grantpt(mfd); unlockpt(mfd);
  const char *sl = ptsname(mfd);
  int sfd = open(sl, O_RDWR | O_NOCTTY);          // 슬레이브를 하나 열어 둠 (raw로 맞추고, 브리지가 닫아도 EOF가 안 나게)
  termios t; tcgetattr(sfd, &t); cfmakeraw(&t); tcsetattr(sfd, TCSANOW, &t);
  unlink(link); symlink(sl, link);
  fcntl(mfd, F_SETFL, fcntl(mfd, F_GETFL) | O_NONBLOCK);
  fprintf(stderr, "[megapty] %s -> %s\n", link, sl);
  uint64_t t0 = real_us();
  const uint64_t OPEN_US = 300000;                 // 브리지가 이때쯤 포트를 열었다고 봄 (= Mega 리셋)
  bool booted = false, stuck = false; uint64_t last_rx = 0, boot_real = 0; size_t sent = 0;
  frame_parser_t ps = {}; 
  for (;;) {
    pollfd pf = { mfd, POLLIN, 0 };
    poll(&pf, 1, 1);
    uint64_t now = real_us() - t0;
    uint8_t buf[512];
    ssize_t n = read(mfd, buf, sizeof buf);
    if (n > 0) {
      if (!booted) {
        if (now >= OPEN_US && now < OPEN_US + 1000000 && !stuck) { stuck = true; fprintf(stderr, "[megapty] 부트로더 대기 중 바이트 받음 -> 부트로더에 머묾\n"); }
        last_rx = now;
      } else parser_feed(&ps, buf, (size_t)n, from_bridge, nullptr);
    }
    if (!booted && now >= OPEN_US + 1000000 && (!stuck || now - last_rx >= 3000000)) {
      if (stuck) fprintf(stderr, "[megapty] 3초 조용해서 펌웨어 시작 (%.1f s)\n", now / 1e6);
      booted = true; boot_real = now; sim_boot();
    }
    if (booted) {
      uint64_t st = now - boot_real;
      if (sim_now_us() < st) sim_run_until(st);
      while (sent < g_rx.size() && g_rx[sent].t <= st) {
        Msg &m = g_rx[sent++];
        if (drop_ack && m.type == MSG_CMD_ACK) continue;
        uint8_t f[FRAME_OVERHEAD + FRAME_MAX_PAYLOAD];
        size_t fl = frame_encode(f, m.type, m.seq, m.p.data(), (uint8_t)m.p.size());
        if (write(mfd, f, fl) < 0) {}
      }
    }
  }
}
