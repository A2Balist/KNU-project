// 요구사항별 시험 시나리오. 사용법: ./simtest <시나리오> [인자...]   (전부: ./run_all.sh)
// 펌웨어(rc_mega.ino)를 고치지 않고 그대로 컴파일해, 가짜 Yahboom 드라이버·MPU-6050·US-100·차량과 가짜 브리지에 붙인다.
// [OK]/[FAIL]은 정답값(시뮬레이터가 아는 실제 위치·각도·시각) 기준이다. 시간 값은 simcore.cpp의 AVR 비용 모델에 따른 추정치.
#include "sim.h"
#include "protocol.h"
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <cmath>
#include <string>
#include <algorithm>

unsigned sim_rx_overflow();
void sim_echo_open(int i);
uint64_t sim_wdt_worst();
extern unsigned g_drv_read_after_stop;

static const uint64_t MS = 1000;
static int fails = 0;
static void check(bool ok, const char *what) { printf("  [%s] %s\n", ok ? "OK" : "FAIL", what); if (!ok) fails++; }

void sim_reset_overflow();
static void boot_and_settle() {
  sim_boot();
  sim_reset_overflow();
  sim_run_until(sim_now_us() + 300 * MS);      // 링크·초음파 안정
}

static double ack_code(uint16_t seq) { const Msg *a = find_ack(seq); return a ? a->p[3] : -1; }

// 명령 프레임 도착 -> 드라이버에 속도가 써질 때까지 (정답)
static double reflect_ms(uint64_t arrive) {
  for (auto &s : g_speed_writes) if (s.t_done >= arrive) return (s.t_done - arrive) / 1000.0;
  return -1;
}

static double max_gap_ms(const std::vector<uint64_t> &v, uint64_t from) {
  double m = 0; uint64_t prev = 0;
  for (auto t : v) { if (t < from) continue; if (prev) m = std::max(m, (t - prev) / 1000.0); prev = t; }
  return m;
}

// ------------------------------------------------------------------ 시나리오
static void sc_boot() {
  boot_and_settle();
  const Msg *b = nullptr;
  for (auto &m : g_rx) if (m.type == MSG_BOOT) b = &m;
  check(b != nullptr, "BOOT 수신");
  if (b) printf("  fw %u.%u drv=%u imu=%u bias=%d mdps\n", b->p[0], b->p[1], b->p[2], b->p[3], g16(*b, 4));
}

static void sc_move(int dist, int speed) {
  boot_and_settle();
  uint16_t s = send_move(dist, speed);
  uint64_t arr = bridge_last_arrival_us();
  bool ok = wait_done(s, 40000 * MS);
  const Msg *d = find_done(s);
  print_done(d);
  Truth t = truth();
  printf("  실제 이동 %.1f mm (오차 %.1f), 헤딩 %.2f deg, 반영 %.2f ms\n", t.dist_signed, dist - t.dist_signed, t.yaw_deg, reflect_ms(arr));
  check(ok && d && d->p[3] == RES_OK, "MOVE 완료 OK");
  check(fabs(dist - t.dist_signed) < 100, "C-NF-04 실제 오차 < 0.1 m");
}

static void sc_rotate(double deg, int rate) {
  boot_and_settle();
  uint16_t s = send_rotate(deg, rate);
  uint64_t t0 = sim_now_us();
  double wmax = 0;
  while (!find_done(s) && sim_now_us() - t0 < 30000 * MS) {
    sim_run_until(sim_now_us() + 2 * MS);
    wmax = std::max(wmax, fabs(truth().yaw_rate_dps));
  }
  const Msg *d = find_done(s);
  print_done(d);
  Truth t = truth();
  printf("  실제 회전 %.2f deg (오차 %.2f), 최대 각속도 %.1f deg/s, 위치 이동 (%.1f, %.1f)\n", t.yaw_deg, deg - t.yaw_deg, wmax, t.x, t.y);
  printf("ROT err=%.2f wmax=%.1f dur=%u\n", deg - t.yaw_deg, wmax, d ? gu32(*d, 17) : 0);
  check(d && d->p[3] == RES_OK, "ROTATE 완료 OK");
  check(fabs(deg - t.yaw_deg) < 10, "C-NF-05 실제 오차 < 10 deg");
  check(wmax <= rate * 1.1 + 1, "C-NF-03 최대 각속도가 명령의 110% 이내");
}

// C-F-01, C-F-02, C-F-09: 주기
static void sc_periods() {
  boot_and_settle();
  uint64_t from = sim_now_us();
  uint16_t s = send_move(2000, 300);
  wait_done(s, 20000 * MS);
  s = send_rotate(180, 90);
  wait_done(s, 20000 * MS);
  double eg = 0;
  for (int c = 0; c < 4; c++) eg = std::max(eg, max_gap_ms(g_enc_reads[c], from));
  double gg = max_gap_ms(g_gyro_reads, from);
  std::vector<uint64_t> tel;
  for (auto &m : g_rx) if (m.type == MSG_TELEMETRY && m.t >= from) tel.push_back(m.t);
  double tg = max_gap_ms(tel, from);
  for (size_t i = 1; i < tel.size(); i++) if (tel[i] - tel[i-1] > 25000) {
    printf("  보고 빠짐: %.1f ~ %.1f ms 사이 메시지:", tel[i-1]/1000.0, tel[i]/1000.0);
    for (auto &m : g_rx) if (m.t > tel[i-1] - 25000 && m.t < tel[i]) printf(" 0x%02x@%.1f", m.type, m.t/1000.0);
    printf("\n");
  }
  double span = (tel.back() - tel.front()) / 1000.0;
  printf("  엔코더 바퀴별 최대 간격 %.2f ms, 자이로 최대 간격 %.2f ms\n", eg, gg);
  printf("  TELEMETRY %zu개 / %.0f ms (평균 %.2f ms), 최대 간격 %.2f ms\n", tel.size(), span, span / (tel.size() - 1), tg);
  check(eg <= 20, "C-F-01 선속도·거리 산출 간격 20 ms 이하");
  check(gg <= 10, "C-F-02 각속도·회전각 산출 간격 10 ms 이하");
  check(tg <= 25, "C-F-09 상태 보고 간격 (20 ms 목표, 최대 25 ms)");
}

// C-NF-01: 명령 도착 시점을 여러 위상으로 바꿔 가며 반영 시간 (정답 기준)과 펌웨어가 보고한 latency_us 비교
static void sc_latency(int n) {
  boot_and_settle();
  double worst = 0, worst_rep = 0, sum = 0; int cnt = 0, under = 0;
  for (int i = 0; i < n; i++) {
    sim_run_until(sim_now_us() + 137 * MS + (i * 377) % 10000);   // 위상 흩뜨리기
    uint16_t s = (i % 3 == 0) ? send_rotate((i % 2) ? 30 : -30, 60) : send_move((i % 2) ? 300 : -300, 200);
    uint64_t arr = bridge_last_arrival_us();
    sim_run_until(arr + 30 * MS);
    double r = reflect_ms(arr);
    const Msg *a = find_ack(s);
    double rep = a ? gu16(*a, 4) / 1000.0 : -1;
    if (a && a->p[3] == ACK_OK && r >= 0) {
      worst = std::max(worst, r); worst_rep = std::max(worst_rep, rep); sum += r; cnt++;
      if (rep + 0.05 < r) under++;
    }
    wait_done(s, 10000 * MS);
  }
  printf("  수락 %d건: 실제 반영 평균 %.2f ms, 최대 %.2f ms / 펌웨어 보고 최대 %.2f ms, 보고가 실제보다 작은 경우 %d건\n",
         cnt, sum / std::max(cnt, 1), worst, worst_rep, under);
  check(worst <= 10, "C-NF-01 명령 반영 10 ms 이내 (프레임 도착 -> 드라이버 출력)");
  check(under == 0, "펌웨어가 보고한 latency_us가 실제 반영 시간 이상 (증거로 쓸 수 있음)");
}

// C-F-07: 수락·거부
static void sc_accept() {
  boot_and_settle();
  struct { const char *name; uint16_t seq; int expect; } t[16]; int n = 0;
  t[n++] = { "범위 밖 거리 6000", send_move(6000, 200), ACK_RANGE };
  t[n++] = { "범위 밖 속도 500", send_move(1000, 500), ACK_RANGE };
  t[n++] = { "범위 밖 각속도 100", send_rotate(90, 100), ACK_RANGE };
  t[n++] = { "거리 0", send_move(0, 200), ACK_RANGE };
  uint8_t bad[3] = {1, 2, 3};
  t[n++] = { "길이 틀림", bridge_send(MSG_CMD_MOVE, bad, 3), ACK_BAD_LEN };
  t[n++] = { "모르는 명령", bridge_send(0x30, nullptr, 0), ACK_UNKNOWN };
  sim_run_until(sim_now_us() + 100 * MS);
  for (int i = 0; i < n; i++) { printf("  %-18s -> code %.0f\n", t[i].name, ack_code(t[i].seq)); check(ack_code(t[i].seq) == t[i].expect, t[i].name); }
}

static void sc_accept_obstacle() {
  int near = AEB_DIST_DEFAULT * 2 / 3;   // AEB 거리 안쪽 (config.h 300이면 200 mm)
  W.front_obs_x = 150 + near;            // 범퍼 앞 near mm
  boot_and_settle();
  uint16_t s = send_move(500, 200);
  sim_run_until(sim_now_us() + 50 * MS);
  printf("  전방 장애물 %d mm (AEB %d mm)\n", near, AEB_DIST_DEFAULT);
  check(ack_code(s) == ACK_OBSTACLE, "AEB 거리 안 전방 장애물: MOVE 거부 OBSTACLE");
  s = send_move(-500, 200);
  sim_run_until(sim_now_us() + 50 * MS);
  check(ack_code(s) == ACK_OK, "후진은 수락");
  wait_done(s, 10000 * MS);
}

static void sc_accept_sensor_dead() {
  W.front_dead = true;
  boot_and_settle();
  uint16_t s = send_move(500, 200);
  sim_run_until(sim_now_us() + 50 * MS);
  check(ack_code(s) == ACK_SENSOR, "전방 초음파 무응답: MOVE 거부 SENSOR");
}

static void sc_accept_no_imu() {
  W.imu_present = false;
  boot_and_settle();
  uint16_t s = send_rotate(90, 45);
  sim_run_until(sim_now_us() + 50 * MS);
  check(ack_code(s) == ACK_NO_IMU, "자이로 없음: ROTATE 거부 NO_IMU");
}

// C-F-08 / C-F-05: 실행 중 새 명령
static void sc_preempt() {
  boot_and_settle();
  printf(" (a) 같은 방향 MOVE 이어 가기\n");
  uint16_t a = send_move(2000, 200);
  sim_run_until(sim_now_us() + 2000 * MS);
  double d0 = truth().dist_signed;
  uint16_t b = send_move(500, 200);
  wait_done(b, 20000 * MS);
  const Msg *da = find_done(a), *db = find_done(b);
  print_done(da); print_done(db);
  printf("  두 번째 명령 받을 때 위치 %.0f mm, 끝 위치 %.0f mm\n", d0, truth().dist_signed);
  check(da && da->p[3] == RES_ABORT && da->p[4] == RSN_PREEMPT && db && db->p[3] == RES_OK, "이어 가기: 앞 명령 ABORT(PREEMPT), 뒤 명령 OK");

  printf(" (b) MOVE 중 ROTATE\n");
  a = send_move(2000, 200);
  sim_run_until(sim_now_us() + 1500 * MS);
  b = send_rotate(90, 45);
  wait_done(b, 20000 * MS);
  da = find_done(a); db = find_done(b);
  print_done(da); print_done(db);
  check(ack_code(b) == ACK_OK && da && da->p[4] == RSN_PREEMPT && db && db->p[3] == RES_OK, "회전으로 선점");

  printf(" (c) 전진 MOVE 중 후진 MOVE (방향 바꾸기)\n");
  a = send_move(2000, 200);
  sim_run_until(sim_now_us() + 1500 * MS);
  b = send_move(-500, 200);
  sim_run_until(sim_now_us() + 50 * MS);
  printf("  후진 명령 ACK code %.0f\n", ack_code(b));
  check(ack_code(b) == ACK_OK, "방향을 바꾸는 새 명령을 수락");
  if (ack_code(b) == ACK_OK) { wait_done(b, 20000 * MS); print_done(find_done(b)); }
  else wait_done(a, 20000 * MS);

  printf(" (d) MOVE 중 BRAKE\n");
  a = send_move(2000, 300);
  sim_run_until(sim_now_us() + 1500 * MS);
  uint64_t tb = sim_now_us();
  double v0 = truth().v;
  b = send_simple(MSG_CMD_BRAKE);
  uint64_t arr = bridge_last_arrival_us();
  double d_at = truth().dist_signed;
  wait_done(b, 5000 * MS);
  da = find_done(a); db = find_done(b);
  print_done(da); print_done(db);
  printf("  제동 시작 속도 %.0f mm/s, 반영 %.2f ms, 제동 거리 %.0f mm\n", v0, reflect_ms(arr), truth().dist_signed - d_at);
  check(da && da->p[4] == RSN_BRAKE && db && db->p[3] == RES_OK, "C-F-05 제동: 앞 명령 ABORT(BRAKE), 제동 OK");
  (void)tb;
}

// 방향 바꾸기: 뒤에 장애물이 있으면 받기는 하되 멈춘 뒤 출발하지 않고 DONE FAIL(OBSTACLE)
static void sc_reverse_blocked() {
  // 뒤 범퍼(x-150)에서 벽까지 = x - 150 - rear_obs_x. 380 mm 근처에서 AEB 거리의 2/3 (config.h 300이면 200 mm)
  W.rear_obs_x = 380 - 150 - AEB_DIST_DEFAULT * 2 / 3.0;
  boot_and_settle();
  uint16_t a = send_move(380, 200);   // 380 mm 근처에서 아직 움직이는 중에 후진 명령
  sim_run_until(sim_now_us() + 1900 * MS);
  printf("  후진 명령 때 위치 %.0f mm (뒤 장애물까지 %.0f mm, AEB %d mm)\n", truth().x, truth().x - 150 - W.rear_obs_x, AEB_DIST_DEFAULT);
  uint16_t b = send_move(-300, 200);
  wait_done(b, 10000 * MS);
  const Msg *db = find_done(b);
  print_done(find_done(a)); print_done(db);
  printf("  후진 ACK %.0f, 끝 위치 %.0f mm\n", ack_code(b), truth().x);
  check(ack_code(b) == ACK_OK && db && db->p[3] == RES_FAIL && db->p[4] == RSN_OBSTACLE, "받은 뒤 멈추고, 뒤가 막혀 DONE FAIL(OBSTACLE)");
  check(truth().x > 150 + 100, "뒤로 출발하지 않음");
}

// ------------------------------------------------------------------ 배선도대로 연결한 차 (Yahboom 드라이버 문서 대조)
static std::string logs_since(size_t from) {
  std::string s;
  for (size_t i = from; i < g_rx.size(); i++) if (g_rx[i].type == MSG_LOG) { s.append(g_rx[i].p.begin(), g_rx[i].p.end()); s += "\n"; }
  return s;
}
static void print_logs(size_t from) {
  for (size_t i = from; i < g_rx.size(); i++) if (g_rx[i].type == MSG_LOG) printf("  LOG %.*s\n", (int)g_rx[i].p.size(), (const char *)g_rx[i].p.data());
}
static int be16v(const std::vector<uint8_t> &d) { return (int16_t)((d[0] << 8) | d[1]); }

// 드라이버(0x26)와 주고받는 모든 I2C를 Yahboom "1.2 Control command" IIC 표와 대조
static void sc_drv_config() {
  boot_and_settle();
  uint16_t s = send_move(500, 200); wait_done(s, 10000 * MS);
  s = send_rotate(90, 45); wait_done(s, 10000 * MS);
  // 1) 켤 때 설정: 레지스터, 길이, 바이트 순서, 값, 간격
  struct Exp { uint8_t reg; size_t len; const char *name; double val; } exp[] = {
    {0x01, 1, "모터 종류 (uint8, 1 = 520 계열)", 1}, {0x04, 2, "감속비 (uint16 빅 엔디언)", 40},
    {0x03, 2, "자석 링 선 수 (uint16 빅 엔디언)", 11}, {0x05, 4, "바퀴 지름 (float 리틀 엔디언, mm)", 67},
    {0x02, 2, "데드존 (uint16 빅 엔디언)", 1900} };
  size_t k = 0; uint64_t prev_t = 0; bool order_ok = true, gap_ok = true;
  for (auto &x : g_i2c_log) {
    if (x.read || x.data.empty() || x.reg > 0x05) continue;
    if (k >= 5) { order_ok = false; break; }
    double v = 0;
    if (x.reg != exp[k].reg || x.data.size() != exp[k].len) order_ok = false;
    else if (x.reg == 0x01) v = x.data[0];
    else if (x.reg == 0x05) { float f; memcpy(&f, x.data.data(), 4); v = f; }
    else v = be16v(x.data);
    printf("  0x%02x %-34s 보낸 값 %-6g 문서 값 %g\n", x.reg, exp[k].name, v, exp[k].val);
    if (v != exp[k].val) order_ok = false;
    if (prev_t && x.t - prev_t < 100 * MS) gap_ok = false;
    prev_t = x.t; k++;
  }
  check(order_ok && k == 5, "설정 레지스터·길이·바이트 순서·값이 Yahboom 문서(L형 520 = 예제 MOTOR_TYPE 5)와 같음");
  check(gap_ok, "설정 사이 100 ms 간격 (Yahboom 예제와 같음)");
  // 2) 운전 중: 쓰기는 0x06/0x07 8바이트(빅 엔디언, 범위 안), 읽기는 0x08·0x20~0x27 2바이트만
  bool w_ok = true, r_ok = true; int nw = 0, nr = 0, vmax = 0;
  for (auto &x : g_i2c_log) {
    if (!x.read && !x.data.empty() && (x.reg == 0x06 || x.reg == 0x07)) {
      nw++;
      if (x.data.size() != 8) w_ok = false;
      for (int i = 0; i < 4 && x.data.size() == 8; i++) {
        int v = (int16_t)((x.data[2 * i] << 8) | x.data[2 * i + 1]);
        vmax = std::max(vmax, abs(v));
        if (x.reg == 0x06 && abs(v) > 1000) w_ok = false;
      }
    } else if (!x.read && !x.data.empty() && x.reg > 0x07) w_ok = false;
    if (x.read) {
      nr++;
      bool known = x.reg == 0x08 || (x.reg >= 0x10 && x.reg <= 0x13) || (x.reg >= 0x20 && x.reg <= 0x27);
      if (!known || x.data.size() != 2) r_ok = false;
    }
  }
  printf("  운전 중 속도·PWM 쓰기 %d번 (최대 |값| %d), 읽기 %d번\n", nw, vmax, nr);
  check(w_ok, "속도(0x06)·PWM(0x07)은 4채널 8바이트 빅 엔디언, 속도는 문서 범위 ±1000 안");
  check(r_ok, "읽기는 문서에 있는 레지스터(배터리 0x08, 누적 엔코더 0x21/0x23/0x25/0x27)에서 2바이트씩");
  printf("  STOP 뒤에 새로 읽은 횟수 %u\n", g_drv_read_after_stop);
  check(g_drv_read_after_stop == 0, "읽기는 레지스터 번호 뒤 STOP 없이 이어 읽기 (Yahboom 예제와 같음, STOP 뒤 읽으면 실차에서 0)");
}

// 바퀴 점검 (바퀴를 띄우고 test wheel): 정상 배선
static void sc_wheel_test() {
  boot_and_settle();
  size_t from = g_rx.size();
  uint8_t k = 1; bridge_send(MSG_CMD_TEST, &k, 1);
  sim_run_until(sim_now_us() + 7000 * MS);
  print_logs(from);
  std::string L = logs_since(from);
  check(L.find("바퀴 점검 끝") != std::string::npos && L.find("폭주") == std::string::npos, "4채널 차례로 돌고 정상 끝");
}

// 배선 변수 1: 오른쪽 모터가 거울 대칭으로 달려 +명령에 뒤로 돎 (config.h WHEEL_SIGN을 안 고친 상태)
static void sc_mirror() {
  for (int i : {1, 3}) W.mount[i] = -W.mount[i];   // config.h WHEEL_SIGN과 반대로 달린 차
  boot_and_settle();
  size_t from = g_rx.size();
  uint16_t a = send_move(1000, 200);
  sim_run_until(sim_now_us() + 3000 * MS);
  const Msg *d = find_done(a); print_done(d); print_logs(from);
  Truth t = truth();
  printf("  실제: 앞으로 %.0f mm, 옆 %.0f mm, 헤딩 %.1f도, 지금 속도 %.0f mm/s\n", t.x, t.y, t.yaw_deg, t.v);
  check(d && d->p[3] == RES_ABORT && d->p[4] == RSN_DIRECTION, "곧바로 DIRECTION으로 멈추고 이유를 알림 (WHEEL_SIGN 고치라는 신호)");
  check(fabs(t.yaw_deg) < 40 && fabs(t.v) < 20, "크게 돌기 전에 섬");
}

// 배선 변수 2: 엔코더 선이 DRV_MOTOR_TYPE과 반대 (예: 듀폰선 A->A인데 1로 둠) -> 드라이버 PID 폭주
static void sc_runaway_move() {
  for (int i = 0; i < 4; i++) W.enc_inv[i] = true;
  W.front_obs_x = 6000;                 // 6 m 앞 벽
  boot_and_settle();
  size_t from = g_rx.size();
  uint16_t a = send_move(1000, 200);
  double vmax = 0;
  for (int i = 0; i < 400; i++) { sim_run_until(sim_now_us() + 10 * MS); vmax = std::max(vmax, fabs(truth().v)); }
  print_done(find_done(a)); print_logs(from);
  Truth t = truth();
  double wmax = 0; for (int c = 0; c < 4; c++) wmax = std::max(wmax, fabs(wheel_speed(c)));
  printf("  최고 %.0f mm/s, 4초 뒤 차 속도 %.0f mm/s, 바퀴 최대 %.0f mm/s, 간 거리 %.0f mm\n", vmax, t.v, wmax, t.x);
  check(find_done(a) && find_done(a)->p[3] == RES_ABORT, "E-STOP으로 명령 중단");
  check(wmax < 30, "E-STOP 뒤 바퀴가 멈춤 (속도 0 명령이 안 먹으면 모터 전원을 끊음)");
}

static void sc_runaway_test() {
  for (int i = 0; i < 4; i++) W.enc_inv[i] = true;
  boot_and_settle();
  size_t from = g_rx.size();
  uint8_t k = 1; bridge_send(MSG_CMD_TEST, &k, 1);
  sim_run_until(sim_now_us() + 3000 * MS);
  print_logs(from);
  double wmax = 0; for (int c = 0; c < 4; c++) wmax = std::max(wmax, fabs(wheel_speed(c)));
  printf("  3초 뒤 바퀴 최대 %.0f mm/s\n", wmax);
  check(logs_since(from).find("폭주") != std::string::npos && wmax < 30, "바퀴 점검에서 폭주를 알아채고 모터 전원을 끊음");
}

// SET_PARAM으로 안전 기능을 끌 수 없음
static void sc_param_guard() {
  boot_and_settle();
  auto setp = [](uint8_t id, int32_t v) {
    uint8_t p[5] = { id, (uint8_t)(v & 0xFF), (uint8_t)((v >> 8) & 0xFF), (uint8_t)((v >> 16) & 0xFF), (uint8_t)((v >> 24) & 0xFF) };
    return bridge_send(MSG_SET_PARAM, p, 5);
  };
  uint16_t a = setp(PARAM_HB_MS, 0), b = setp(PARAM_TEL_MS, 0), c = setp(PARAM_HB_MS, 5000), d = setp(PARAM_HB_MS, 150), e = setp(PARAM_TEL_MS, 50);
  sim_run_until(sim_now_us() + 100 * MS);
  printf("  hb 0 -> %.0f, tel 0 -> %.0f, hb 5000 -> %.0f, hb 150 -> %.0f, tel 50 -> %.0f\n", ack_code(a), ack_code(b), ack_code(c), ack_code(d), ack_code(e));
  check(ack_code(a) == ACK_RANGE && ack_code(b) == ACK_RANGE && ack_code(c) == ACK_RANGE, "통신 두절 감시·상태 보고를 끄거나 1초 넘게 늘릴 수 없음");
  check(ack_code(d) == ACK_OK && ack_code(e) == ACK_OK, "정상 범위 값은 받음");
}

// 드라이버 속도 응답이 느린 차 (시정수 0.5 s): 정상 제동을 '폭주'로 오인하면 안 됨
static void sc_slow_stop(double tau) {
  W.wheel_tau_s = tau; W.wheel_acc = 800;
  printf("  바퀴 응답 시정수 %.1f s\n", tau);
  W.front_obs_x = 2500;
  boot_and_settle();
  size_t from = g_rx.size();
  printf(" (a) 400 mm/s에서 AEB\n");
  uint16_t a = send_move(3000, 400);
  wait_done(a, 20000 * MS);
  sim_run_until(sim_now_us() + 3000 * MS);
  print_done(find_done(a)); print_logs(from);
  bool released = logs_since(from).find("모터 끔") != std::string::npos;
  const Msg *st = find_event(EV_STOPPED, from);
  double left_mm = W.front_obs_x - truth().x - 150;
  printf("  정지 거리 %d mm, 남은 거리 %.0f mm\n", st ? g16(*st, 4) : -1, left_mm);
  if (left_mm < 0) printf("  (벽에 닿음: 이렇게 느린 드라이버에는 aeb_mm 300이 짧음. README '알아 둘 한계' 참고)\n");
  check(find_done(a) && find_done(a)->p[4] == RSN_AEB, "AEB로 정지");
  check(!released, "정상 제동(느린 드라이버)을 폭주로 오인해 모터 전원을 끊지 않음");
  printf(" (b) 통신 두절로 E-STOP 직후 판단 모듈이 바로 clear_estop\n");
  W.front_obs_x = -1;
  send_simple(MSG_CLEAR_ESTOP); sim_run_until(sim_now_us() + 300 * MS);
  size_t from2 = g_rx.size();
  uint16_t b = send_move(-3000, 400);
  sim_run_until(sim_now_us() + 3000 * MS);
  g_hb_on = false; sim_run_until(sim_now_us() + 150 * MS); g_hb_on = true;
  sim_run_until(sim_now_us() + 30 * MS);
  uint16_t c = send_simple(MSG_CLEAR_ESTOP);
  sim_run_until(sim_now_us() + 2500 * MS);
  print_done(find_done(b)); print_logs(from2);
  const Msg *es = nullptr; for (size_t i = from2; i < g_rx.size(); i++) if (g_rx[i].type == MSG_EVENT && g_rx[i].p[0] == EV_ESTOP) es = &g_rx[i];
  int n_estop = 0; for (size_t i = from2; i < g_rx.size(); i++) if (g_rx[i].type == MSG_EVENT && g_rx[i].p[0] == EV_ESTOP) n_estop++;
  printf("  clear ack %.0f, E-STOP 횟수 %d (마지막 이유 %d)\n", ack_code(c), n_estop, es ? es->p[1] : -1);
  check(n_estop == 1, "clear_estop 뒤 감속 중인 바퀴를 '서 있는데 돎'으로 오인하지 않음");
  check(logs_since(from2).find("모터 끔") == std::string::npos, "모터 전원을 끊지 않음");
}

// 배선 불량: 전방 Echo 선이 빠진 채로 켬 / 달리는 중에 빠짐. 센서 고장(SENSOR)으로 잡아야 한다
static void sc_echo_open(bool while_moving) {
  W.front_obs_x = 1000;                 // 범퍼 앞 850 mm에 벽 (Echo가 빠져 못 봄)
  if (!while_moving) W.front_echo_open = true;
  boot_and_settle();
  sim_run_until(sim_now_us() + 400 * MS);
  uint16_t a = send_move(1500, 200);
  if (while_moving) { sim_run_until(sim_now_us() + 1000 * MS); sim_echo_open(0); }
  sim_run_until(sim_now_us() + 6000 * MS);
  const Msg *d = find_done(a);
  int16_t last_front = -2;
  for (auto &m : g_rx) if (m.type == MSG_TELEMETRY) last_front = g16(m, 36);
  printf("  MOVE ack %.0f, 마지막 전방 거리 보고 %d mm, 차 위치 %.0f mm (벽 범퍼 앞 %.0f mm)\n",
         ack_code(a), last_front, truth().x, W.front_obs_x - truth().x - 150);
  print_done(d);
  bool caught = (ack_code(a) == ACK_SENSOR) || (d && d->p[4] == RSN_SENSOR);
  check(caught, "Echo 선이 빠지면 센서 고장으로 거부·정지");
  check(W.front_obs_x - truth().x - 150 > 0, "벽에 닿지 않음");
}

// C-F-11: 통신 두절
static void sc_hb_loss() {
  boot_and_settle();
  uint16_t a = send_move(3000, 300);
  sim_run_until(sim_now_us() + 1500 * MS);
  g_hb_on = false;
  uint64_t last_hb = bridge_last_arrival_us();
  sim_run_until(sim_now_us() + 1000 * MS);
  uint64_t stop_t = 0;
  for (auto &s : g_speed_writes) if (s.t_done > last_hb && s.m[0] == 0 && s.m[1] == 0) { stop_t = s.t_done; break; }
  const Msg *e = find_event(EV_HB_LOST);
  print_done(find_done(a));
  printf("  마지막 HEARTBEAT 도착 -> 정지 명령 %.1f ms, 차 속도 %.0f mm/s\n", (stop_t - last_hb) / 1000.0, truth().v);
  check(e && stop_t && (stop_t - last_hb) <= 120 * MS, "C-F-11 HEARTBEAT 끊김 후 약 100 ms 안에 정지 명령");
}

// C-NF-02: 과속 감시 (외란으로 실제 속도가 한계를 넘음)
static void sc_overspeed() {
  boot_and_settle();
  uint16_t a = send_move(3000, 400);
  sim_run_until(sim_now_us() + 1500 * MS);
  W.extra_push_mmps = 200;
  sim_run_until(sim_now_us() + 1000 * MS);
  const Msg *d = find_done(a);
  print_done(d);
  int16_t mx = 0;
  for (auto &s : g_speed_writes) for (int i = 0; i < 4; i++) mx = std::max<int16_t>(mx, (int16_t)abs(s.m[i]));
  printf("  드라이버에 쓴 최대 바퀴 속도 %d mm/s\n", mx);
  check(mx <= 400, "C-NF-02 바퀴 속도 명령이 400 mm/s를 넘지 않음");
  check(d && d->p[4] == RSN_OVERSPEED, "C-NF-02 실제 과속 감지 -> 정지");
}

// C-NF-06: 2 m 직진 헤딩
static void sc_heading(double kr, double bias) {
  W.k_right = kr; W.gyro_bias_dps = bias;
  boot_and_settle();
  uint16_t a = send_move(2000, 200);
  wait_done(a, 30000 * MS);
  const Msg *d = find_done(a);
  print_done(d);
  Truth t = truth();
  printf("  오른쪽 바퀴 %.0f%% 큼, 자이로 치우침 %.1f deg/s: 실제 헤딩 %.2f deg, 옆으로 %.1f mm\n", (kr - 1) * 100, bias, t.yaw_deg, t.y);
  check(fabs(t.yaw_deg) <= 5, "C-NF-06 2 m 직진 헤딩 5도 이내");
}

// C-F-10: 영점 보정 (켤 때 + 서 있는 동안 치우침이 변함 + CALIBRATE)
static void sc_gyro_cal() {
  W.gyro_bias_dps = 3.0;
  boot_and_settle();
  W.gyro_bias_drift_dps_per_s = 0.02;       // 20초 동안 0.4 deg/s 변함
  sim_run_until(sim_now_us() + 20000 * MS);
  W.gyro_bias_drift_dps_per_s = 0;
  uint16_t a = send_move(2000, 200);
  wait_done(a, 30000 * MS);
  Truth t = truth();
  printf("  켤 때 3 deg/s + 서 있는 동안 0.4 deg/s 변화 뒤 2 m 직진: 실제 헤딩 %.2f deg\n", t.yaw_deg);
  check(fabs(t.yaw_deg) < 2, "C-F-10 영점 보정 뒤 헤딩 2도 이내");
  uint16_t c = send_simple(MSG_CMD_CALIBRATE);
  sim_run_until(sim_now_us() + 1500 * MS);
  const Msg *e = find_event(EV_CAL_DONE);
  check(ack_code(c) == ACK_OK && e && e->p[1] == 1, "CALIBRATE 명령 성공");
}

// C-F-12 (설계서 2쪽): AEB
static void sc_aeb(int speed) {
  W.front_obs_x = 1500;
  boot_and_settle();
  uint16_t a = send_move(3000, speed);
  wait_done(a, 30000 * MS);
  sim_run_until(sim_now_us() + 500 * MS);
  const Msg *e = find_event(EV_AEB);
  for (auto &m : g_rx) if (m.type == MSG_EVENT) printf("  EVENT code=%u arg=%u a=%d b=%d c=%d d=%u t=%.1f\n", m.p[0], m.p[1], g16(m,2), g16(m,4), g16(m,6), gu16(m,8), m.t/1000.0);
  print_done(find_done(a));
  Truth t = truth();
  double gap = W.front_obs_x - t.x - 150;
  if (e) printf("  AEB: 측정 %d mm, 속도 %d, 감지->정지 명령 %.1f ms / 정지 후 남은 거리 %.0f mm\n", g16(*e, 2), g16(*e, 4), g16(*e, 6) / 10.0, gap);
  check(e && g16(*e, 6) <= 500, "C-F-12 AEB 감지 -> 정지 명령 50 ms 이내");
  check(logs_since(0).find("끊음") == std::string::npos, "정상 제동에서는 모터 전원을 끊지 않음 (능동 제동 유지)");
  check(gap > 0, "장애물에 닿지 않음");
}

// 중복·순서: ACK가 늦거나 잃어버린 명령이 다른 명령 뒤에 다시 도착
static void sc_stale_retransmit() {
  boot_and_settle();
  printf(" (a) MOVE 프레임을 잃어버린 뒤, BRAKE가 먼저 실행되고 MOVE 재전송이 도착\n");
  uint8_t p[4] = { 0xE8, 0x03, 200, 0 };     // 1000 mm, 200 mm/s
  uint16_t sm = bridge_send(MSG_CMD_MOVE, p, 4, -1, true);    // 첫 전송은 잃어버림
  uint16_t sb = send_simple(MSG_CMD_BRAKE);
  sim_run_until(sim_now_us() + 60 * MS);
  bridge_send(MSG_CMD_MOVE, p, 4, sm);                        // 같은 SEQ로 재전송
  sim_run_until(sim_now_us() + 3000 * MS);
  printf("  BRAKE ack %.0f, 재전송된 이전 MOVE ack %.0f, 차가 움직인 거리 %.0f mm\n", ack_code(sb), ack_code(sm), truth().dist_signed);
  check(fabs(truth().dist_signed) < 5, "BRAKE보다 오래된 MOVE는 실행하지 않음");

  printf(" (b) MOVE ACK를 잃어버림 -> 그 사이 다른 명령 -> MOVE 재전송\n");
  double d0 = truth().dist_signed;
  uint16_t s1 = send_move(300, 200);
  sim_run_until(sim_now_us() + 20 * MS);
  uint16_t s2 = send_simple(MSG_GET_STATUS);
  sim_run_until(sim_now_us() + 40 * MS);
  uint8_t p2[4] = { 0x2C, 0x01, 200, 0 };
  bridge_send(MSG_CMD_MOVE, p2, 4, s1);                       // ACK를 못 받은 브리지가 재전송
  sim_run_until(sim_now_us() + 5000 * MS);
  int dones = 0;
  for (auto &m : g_rx) if (m.type == MSG_CMD_DONE && gu16(m, 0) == s1) dones++;
  printf("  status ack %.0f, MOVE 300 mm 한 번 보냈는데 실제 이동 %.0f mm, DONE %d개\n", ack_code(s2), truth().dist_signed - d0, dones);
  check(fabs(truth().dist_signed - d0 - 300) < 30 && dones == 1, "재전송된 같은 명령은 한 번만 실행");
}

// AEB로 멈춘 뒤 판단 모듈이 다시 움직이라고 할 때
//   a 감속 중 바로 후진 / b 선 뒤 후진 / c 감속 중 clear_estop + 후진 / d 선 뒤 장애물 쪽으로 전진 (장애물 그대로)
//   e 장애물 치운 뒤 전진 / f 선 뒤 회전 / h 감속 중 바로 회전 / g 통신 두절 E-STOP 뒤 move (AEB가 아닌 E-STOP)
// c 말고는 clear_estop을 보내지 않는다
static void sc_aeb_resume(char v) {
  printf(" (%c) ", v);
  if (v == 'g') {
    printf("통신 두절로 E-STOP -> clear_estop 없이 move\n");
    boot_and_settle();
    uint16_t a = send_move(3000, 300);
    sim_run_until(sim_now_us() + 1500 * MS);
    g_hb_on = false; sim_run_until(sim_now_us() + 300 * MS); g_hb_on = true;
    sim_run_until(sim_now_us() + 1500 * MS);
    print_done(find_done(a));
    double x0 = truth().x;
    uint16_t b = send_move(500, 200);
    sim_run_until(sim_now_us() + 2000 * MS);
    printf("  move ack %.0f, 움직인 거리 %.0f mm\n", ack_code(b), truth().x - x0);
    check(ack_code(b) == ACK_ESTOP && fabs(truth().x - x0) < 5, "AEB가 아닌 E-STOP은 그대로 clear_estop이 있어야 움직임");
    return;
  }
  W.front_obs_x = 1500;
  boot_and_settle();
  size_t from = g_rx.size();
  uint16_t a = send_move(3000, 300);
  wait_done(a, 15000 * MS);                          // AEB done: 정지 명령 순간에 옴 (차는 아직 감속 중)
  const Msg *ad = find_done(a);
  printf("%s\n", v == 'a' ? "AEB done을 받자마자 후진 move" : v == 'b' ? "선 뒤에 후진 move" :
                 v == 'c' ? "AEB done을 받자마자 clear_estop + 후진 move (README 순서)" :
                 v == 'd' ? "선 뒤에 장애물 쪽으로 전진 move (장애물 그대로)" :
                 v == 'e' ? "선 뒤 장애물을 치우고 전진 move" : v == 'f' ? "선 뒤에 회전" : "AEB done을 받자마자 회전");
  print_done(ad);
  check(ad && ad->p[3] == RES_ABORT && ad->p[4] == RSN_AEB, "앞 명령은 AEB로 멈춤");
  if (v != 'a' && v != 'c' && v != 'h') sim_run_until(sim_now_us() + 1000 * MS);
  if (v == 'e') { W.front_obs_x = -1; sim_run_until(sim_now_us() + 200 * MS); }
  Truth t0 = truth();
  uint16_t c = 0, b;
  if (v == 'c') c = send_simple(MSG_CLEAR_ESTOP);
  if (v == 'f' || v == 'h') b = send_rotate(90, 45);
  else b = send_move((v == 'd' || v == 'e') ? 500 : -500, 200);
  wait_done(b, 10000 * MS);
  sim_run_until(sim_now_us() + 300 * MS);
  const Msg *d = find_done(b);
  print_done(d); print_logs(from);
  int n_aeb = 0; for (size_t i = from; i < g_rx.size(); i++) if (g_rx[i].type == MSG_EVENT && g_rx[i].p[0] == EV_AEB) n_aeb++;
  Truth t = truth();
  printf("  %sack %.0f, done %d/%d, 움직인 거리 %.0f mm, 회전 %.1f deg, AEB 횟수 %d, 벽까지 %.0f mm\n",
         v == 'c' ? (c && ack_code(c) == ACK_OK ? "clear ok, " : "clear ?, ") : "", ack_code(b),
         d ? d->p[3] : -1, d ? d->p[4] : -1, t.x - t0.x, t.yaw_deg - t0.yaw_deg, n_aeb, W.front_obs_x < 0 ? -1.0 : W.front_obs_x - t.x - 150);
  if (v == 'd') {
    check(ack_code(b) == ACK_OBSTACLE && fabs(t.x - t0.x) < 5, "장애물이 그대로면 그쪽 move는 OBSTACLE로 거부하고 움직이지 않음");
  } else if (v == 'f' || v == 'h') {
    check(ack_code(b) == ACK_OK && d && d->p[3] == RES_OK && fabs(t.yaw_deg - t0.yaw_deg - 90) < 10, "AEB로 멈춘 뒤 회전 명령을 받으면 회전함");
  } else {
    double want = (v == 'e') ? 500 : -500;
    check(ack_code(b) == ACK_OK && d && d->p[3] == RES_OK && fabs(t.x - t0.x - want) < 60 && n_aeb == 1,
          v == 'e' ? "장애물을 치우면 clear_estop 없이 전진 move로 출발" : "AEB로 멈춘 뒤 후진 move를 받으면 벽에서 물러남 (AEB 다시 안 걸림)");
  }
}

// ===================================================== 수동 주행 (CMD_DRIVE, C-F-17·C-F-18·C-NF-07)
// handoff/dependencies/mega_cmd_drive_patch.md 규칙대로 되는지 본다
static uint64_t g_last_drive_t = 0;                 // 마지막 DRIVE 프레임이 Mega에 도착한 시각
static void send_drive(int l, int r) {
  uint8_t p[4] = { (uint8_t)(l & 0xFF), (uint8_t)((uint16_t)l >> 8), (uint8_t)(r & 0xFF), (uint8_t)((uint16_t)r >> 8) };
  bridge_send(MSG_CMD_DRIVE, p, 4, 0);              // ACK 없는 명령: SEQ 0 (HEARTBEAT처럼)
  g_last_drive_t = bridge_last_arrival_us();
}
static void drive_for(int l, int r, int dur_ms) {   // 조이스틱을 잡고 있는 동안: 50 ms마다
  uint64_t end = sim_now_us() + (uint64_t)dur_ms * MS;
  while (sim_now_us() < end) { send_drive(l, r); sim_run_until(sim_now_us() + 50 * MS); }
}
static int tel_mode_at(size_t from) {               // from 뒤 마지막 상태 보고의 mode
  int m = -1;
  for (size_t i = from; i < g_rx.size(); i++) if (g_rx[i].type == MSG_TELEMETRY) m = g_rx[i].p[4];
  return m;
}
static bool tel_mode_seen(size_t from, int mode) {
  for (size_t i = from; i < g_rx.size(); i++) if (g_rx[i].type == MSG_TELEMETRY && g_rx[i].p[4] == mode) return true;
  return false;
}
static int count_type(size_t from, uint8_t type) {
  int n = 0; for (size_t i = from; i < g_rx.size(); i++) if (g_rx[i].type == type) n++; return n;
}
static const SpeedWrite *first_write(uint64_t after, bool nonzero) {
  for (auto &w : g_speed_writes) {
    if (w.t_done <= after || w.pwm) continue;
    bool z = !w.m[0] && !w.m[1] && !w.m[2] && !w.m[3];
    if (nonzero != z) return &w;
  }
  return nullptr;
}

static void sc_manual(char v) {
  printf(" (%c) ", v);
  if (v == 'a') {
    printf("200 mm/s로 2초 수동 주행 -> 입력 끊김\n");
    boot_and_settle();
    size_t from = g_rx.size();
    double x0 = truth().x;
    send_drive(200, 200);
    uint64_t t_first = g_last_drive_t;
    sim_run_until(sim_now_us() + 50 * MS);
    const SpeedWrite *w = first_write(t_first, true);
    double lat = w ? (w->t_done - t_first) / 1000.0 : -1;
    drive_for(200, 200, 2000);
    double v_run = truth().v;
    bool manual = tel_mode_at(from) == MODE_MANUAL;
    uint64_t t_last = g_last_drive_t;
    size_t from2 = g_rx.size();
    sim_run_until(sim_now_us() + 1500 * MS);
    const SpeedWrite *z = first_write(t_last, false);
    double dead = z ? (z->t_done - t_last) / 1000.0 : -1;
    printf("  첫 DRIVE -> 바퀴 출력 %.2f ms | 주행 속도 %.0f mm/s, 상태 %s | 마지막 DRIVE -> 정지 명령 %.1f ms | 간 거리 %.0f mm\n",
           lat, v_run, manual ? "MANUAL" : "?", dead, truth().x - x0);
    print_logs(from2);
    check(lat >= 0 && lat < 10, "DRIVE를 받으면 10 ms 안에 바퀴 출력 (C-NF-01)");
    check(manual && fabs(v_run - 200) < 20, "수동 주행 중 상태 5 MANUAL, 속도 200 mm/s 근처 (C-F-17)");
    check(dead >= 195 && dead <= 225, "DRIVE가 200 ms 안 오면 정지 명령 (데드맨, C-F-18)");
    check(tel_mode_seen(from2, MODE_BRAKE) && tel_mode_at(from2) == MODE_IDLE && fabs(truth().v) < 5,
          "데드맨은 제동(BRAKE)으로 서고 IDLE로 돌아감");
    check(count_type(from, MSG_CMD_DONE) == 0 && count_type(from, MSG_CMD_ACK) == 0, "수동 주행에는 ACK·DONE이 없음");
  } else if (v == 'b') {
    printf("손을 뗌: 0, 0이 한 번 옴\n");
    boot_and_settle();
    drive_for(200, 200, 1000);
    send_drive(0, 0);
    uint64_t t0 = g_last_drive_t;
    sim_run_until(sim_now_us() + 40 * MS);
    const SpeedWrite *z = first_write(t0, false);
    sim_run_until(sim_now_us() + 1500 * MS);
    printf("  0, 0 -> 정지 명령 %.2f ms, 지금 속도 %.0f mm/s\n", z ? (z->t_done - t0) / 1000.0 : -1, truth().v);
    check(z && z->t_done - t0 < 10 * MS && fabs(truth().v) < 5, "0, 0을 받으면 바로 정지 명령");
  } else if (v == 'c') {
    printf("속도 제한: 500, 500을 보냄\n");
    boot_and_settle();
    size_t nw = g_speed_writes.size();
    drive_for(500, 500, 2000);
    int mx = 0;
    for (size_t i = nw; i < g_speed_writes.size(); i++) for (int k = 0; k < 4; k++) mx = std::max(mx, abs(g_speed_writes[i].m[k]));
    printf("  드라이버에 쓴 최대 %d mm/s, 실제 %.0f mm/s\n", mx, truth().v);
    check(mx <= MANUAL_V_MAX && truth().v < MANUAL_V_MAX + 10, "바퀴마다 300 mm/s로 자름 (C-NF-07)");
  } else if (v == 'd') {
    printf("제자리 회전 최대: -300, +300\n");
    boot_and_settle();
    size_t from = g_rx.size();
    double y0 = truth().yaw_deg, rmax = 0;
    uint64_t end = sim_now_us() + 2000 * MS;
    while (sim_now_us() < end) { send_drive(-300, 300); for (int k = 0; k < 5; k++) { sim_run_until(sim_now_us() + 10 * MS); rmax = std::max(rmax, fabs(truth().yaw_rate_dps)); } }
    printf("  최대 각속도 %.1f 도/s, 2초에 %.0f도, E-STOP %d번\n", rmax, truth().yaw_deg - y0, count_type(from, MSG_EVENT) ? (int)(find_event(EV_ESTOP, from) != nullptr) : 0);
    check(!find_event(EV_ESTOP, from) && rmax <= W_LIMIT + OVERROT_MARGIN && truth().yaw_deg - y0 > 30,
          "조이스틱을 끝까지 돌려도 회전 과속으로 서지 않고 돎 (C-NF-03)");
  } else if (v == 'e') {
    printf("MANUAL에서 move·rotate·set은 BUSY, brake는 받음\n");
    boot_and_settle();
    drive_for(150, 150, 1000);
    uint16_t m = send_move(300, 200);
    uint16_t r = send_rotate(90, 45);
    uint8_t pl[5] = { PARAM_AEB_MM, 200, 0, 0, 0 };
    uint16_t st = bridge_send(MSG_SET_PARAM, pl, 5);
    send_drive(150, 150);
    sim_run_until(sim_now_us() + 30 * MS);
    printf("  move ack %.0f, rotate ack %.0f, set ack %.0f\n", ack_code(m), ack_code(r), ack_code(st));
    check(ack_code(m) == ACK_BUSY && ack_code(r) == ACK_BUSY && ack_code(st) == ACK_BUSY, "MANUAL에서 MOVE·ROTATE·SET_PARAM 거부 (BUSY)");
    size_t from = g_rx.size();
    uint16_t b = send_simple(MSG_CMD_BRAKE);
    double xb = truth().x;
    for (int k = 0; k < 3; k++) { send_drive(150, 150); sim_run_until(sim_now_us() + 50 * MS); }   // 제동 중 DRIVE는 무시
    wait_done(b, 3000 * MS);
    const Msg *d = find_done(b);
    print_done(d);
    printf("  제동 뒤 간 거리 %.0f mm, 상태 %d\n", truth().x - xb, tel_mode_at(from));
    check(ack_code(b) == ACK_OK && d && d->p[3] == RES_OK && truth().x - xb < 60, "MANUAL에서 BRAKE를 받아 서고, 그동안 DRIVE는 무시");
    sim_run_until(sim_now_us() + 100 * MS);
    check(tel_mode_at(from) == MODE_IDLE, "제동 뒤 IDLE");
  } else if (v == 'f') {
    printf("수동 주행 중 벽 (600 mm 앞): AEB\n");
    W.front_obs_x = 150 + 600;
    boot_and_settle();
    size_t from = g_rx.size();
    drive_for(200, 200, 4000);
    const Msg *ae = find_event(EV_AEB, from);
    double wall = W.front_obs_x - truth().x - 150;
    printf("  AEB %s, 벽까지 %.0f mm, 상태 %d\n", ae ? "걸림" : "없음", wall, tel_mode_at(from));
    check(ae && wall > 0 && tel_mode_at(from) == MODE_ESTOP, "수동 주행 중에도 AEB로 섬 (E-STOP)");
    double x1 = truth().x;
    drive_for(-150, -150, 1000);
    printf("  E-STOP 중 후진 입력: %.0f mm\n", truth().x - x1);
    check(fabs(truth().x - x1) < 5, "E-STOP 중 DRIVE는 무시 (clear_estop 필요)");
    uint16_t c = send_simple(MSG_CLEAR_ESTOP);
    sim_run_until(sim_now_us() + 100 * MS);
    double x2 = truth().x;
    drive_for(150, 150, 1000);
    double fwd = truth().x - x2;
    drive_for(-150, -150, 1000);
    printf("  clear %.0f, 벽 쪽 입력 %.0f mm, 뒤로 %.0f mm\n", ack_code(c), fwd, truth().x - x2 - fwd);
    check(ack_code(c) == ACK_OK && fabs(fwd) < 5 && truth().x - x2 - fwd < -80, "해제 뒤 벽 쪽 입력은 막고, 뒤로는 감");
  } else if (v == 'g') {
    printf("서 있는데 앞 60 mm에 벽\n");
    W.front_obs_x = 150 + 60;
    boot_and_settle();
    size_t from = g_rx.size();
    double x0 = truth().x, y0 = truth().yaw_deg;
    drive_for(150, 150, 1000);
    double fwd = truth().x - x0;
    drive_for(-100, 100, 1000);
    double turn = truth().yaw_deg - y0;
    printf("  앞으로 %.0f mm, 제자리 회전 %.0f도, E-STOP %s\n", fwd, turn, find_event(EV_ESTOP, from) ? "있음" : "없음");
    print_logs(from);
    check(fabs(fwd) < 5 && turn > 10 && !find_event(EV_ESTOP, from), "막힌 쪽 입력은 0, 제자리 회전은 허용 (E-STOP 없이)");
  } else if (v == 'h') {
    printf("수동 주행 중 통신 두절 (브리지가 멈춤)\n");
    boot_and_settle();
    size_t from = g_rx.size();
    drive_for(200, 200, 1000);
    g_hb_on = false;
    uint64_t t_last = bridge_last_arrival_us();        // 마지막으로 도착한 프레임 (HEARTBEAT 포함)
    sim_run_until(sim_now_us() + 400 * MS);
    const Msg *es = find_event(EV_ESTOP, from);
    double t_es = es ? (es->t - t_last) / 1000.0 : -1;
    printf("  마지막 수신 -> E-STOP %.1f ms (이유 %d)\n", t_es, es ? es->p[1] : -1);
    check(es && es->p[1] == RSN_HB_LOST && t_es < 130, "수동 주행 중 통신 두절이면 100 ms 뒤 E-STOP (HB_LOST)");
    g_hb_on = true;
    sim_run_until(sim_now_us() + 600 * MS);
    size_t from2 = g_rx.size();
    uint16_t old = bridge_send(0x13, nullptr, 0);      // 예전 CLEAR_ESTOP 번호(0x13, 길이 0)로 온 프레임
    sim_run_until(sim_now_us() + 30 * MS);
    const Msg *oa = nullptr;
    for (size_t i = from2; i < g_rx.size(); i++) if (g_rx[i].type == MSG_CMD_ACK && gu16(g_rx[i], 0) == old) oa = &g_rx[i];
    bool still_estop = false;
    for (size_t i = from2; i < g_rx.size(); i++) if (g_rx[i].type == MSG_TELEMETRY) still_estop = (g_rx[i].p[5] & FL_ESTOP) != 0;
    printf("  예전 번호 0x13 (길이 0): ack %d, E-STOP %s\n", oa ? oa->p[3] : -1, still_estop ? "그대로" : "풀림");
    check(oa && oa->p[3] == ACK_BAD_LEN && still_estop, "예전 CLEAR_ESTOP 번호로 온 프레임은 DRIVE 형식 오류로 거부 (E-STOP 그대로)");
    uint8_t bad[4] = { 0, 0, 0, 0 };
    uint16_t bc = bridge_send(MSG_CLEAR_ESTOP, bad, 4);
    uint16_t c = send_simple(MSG_CLEAR_ESTOP);
    sim_run_until(sim_now_us() + 50 * MS);
    double x1 = truth().x;
    drive_for(150, 150, 1000);
    printf("  CLEAR_ESTOP 길이 4: ack %.0f, 길이 0: ack %.0f, 그 뒤 수동 주행 %.0f mm\n", ack_code(bc), ack_code(c), truth().x - x1);
    check(ack_code(bc) == ACK_BAD_LEN && ack_code(c) == ACK_OK && truth().x - x1 > 100, "CLEAR_ESTOP(0x18)으로 풀고 다시 수동 주행");
  }
}

int main(int argc, char **argv) {
  if (argc < 2) { fprintf(stderr, "시나리오 이름\n"); return 2; }
  std::string sc = argv[1];
  auto A = [&](int i, double d) { return argc > i ? atof(argv[i]) : d; };
  if (argc > 2 && sc == "seed") W.seed = (uint32_t)atoi(argv[2]);
  printf("== %s\n", sc.c_str());
  if (sc == "boot") sc_boot();
  else if (sc == "move") { W.wheel_tau_s = A(4, 0.05); W.k_right = A(5, 1.0); sc_move((int)A(2, 1000), (int)A(3, 200)); }
  else if (sc == "rotate") { W.slip = A(4, 1.3); W.gyro_scale = A(5, 1.0); W.wheel_tau_s = A(6, 0.05); sc_rotate(A(2, 90), (int)A(3, 45)); }
  else if (sc == "periods") sc_periods();
  else if (sc == "latency") sc_latency((int)A(2, 60));
  else if (sc == "accept") sc_accept();
  else if (sc == "obstacle") sc_accept_obstacle();
  else if (sc == "sensor_dead") sc_accept_sensor_dead();
  else if (sc == "no_imu") sc_accept_no_imu();
  else if (sc == "preempt") sc_preempt();
  else if (sc == "hb") sc_hb_loss();
  else if (sc == "reverse_blocked") sc_reverse_blocked();
  else if (sc == "echo_open") sc_echo_open(false);
  else if (sc == "echo_open_moving") sc_echo_open(true);
  else if (sc == "drv_config") sc_drv_config();
  else if (sc == "wheel_test") sc_wheel_test();
  else if (sc == "mirror") sc_mirror();
  else if (sc == "runaway_move") sc_runaway_move();
  else if (sc == "slow_stop") sc_slow_stop(A(2, 0.5));
  else if (sc == "param_guard") sc_param_guard();
  else if (sc == "runaway_test") sc_runaway_test();
  else if (sc == "rotlag") {
    W.wheel_tau_s = A(2, 0.2);
    boot_and_settle();
    for (int i = 0; i < 4; i++) {
      double y0 = truth().yaw_deg;
      uint16_t s = send_rotate(90, 90); wait_done(s, 20000 * MS);
      const Msg *d = find_done(s);
      uint16_t q = send_simple(MSG_GET_STATUS); sim_run_until(sim_now_us() + 50 * MS);
      int lag = -1; for (auto &m : g_rx) if (m.type == MSG_STATUS) lag = gu16(m, 20);
      printf("  %d번째 90도: 실제 %.2f도, 걸린 시간 %u ms, 학습된 정지 지연 %d ms\n", i + 1, truth().yaw_deg - y0, d ? gu32(*d, 17) : 0, lag);
      (void)q;
    }
  }
  else if (sc == "overspeed") sc_overspeed();
  else if (sc == "heading") sc_heading(A(2, 1.03), A(3, 0.0));
  else if (sc == "gyrocal") sc_gyro_cal();
  else if (sc == "aeb") sc_aeb((int)A(2, 200));
  else if (sc == "aeb_resume") sc_aeb_resume(argc > 2 ? argv[2][0] : 'a');
  else if (sc == "manual") sc_manual(argc > 2 ? argv[2][0] : 'a');
  else if (sc == "stale") sc_stale_retransmit();
  else { fprintf(stderr, "모르는 시나리오\n"); return 2; }
  printf("  (Mega 수신 버퍼 넘침 %u, 워치독 최대 간격 %.1f ms)\n", sim_rx_overflow(), sim_wdt_worst() / 1000.0);
  return fails ? 1 : 0;
}
