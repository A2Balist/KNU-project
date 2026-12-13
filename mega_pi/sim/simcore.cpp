// Arduino API 흉내 + 차량·센서 세계 + 가짜 브리지
#include "Arduino.h"
#include "Wire.h"
#include "avr/wdt.h"
#include "sim.h"
#include "protocol.h"
#include <deque>
#include <random>
#include <cassert>

WorldCfg W;
static uint64_t g_us = 0;
static std::mt19937 rng(1);
static double gauss(double s) { std::normal_distribution<double> d(0.0, s); return s > 0 ? d(rng) : 0.0; }

// ---------------------------------------------------------------- 기록
std::vector<SpeedWrite> g_speed_writes;
std::vector<I2cXfer> g_i2c_log;
std::vector<uint64_t> g_enc_reads[4];
std::vector<uint64_t> g_gyro_reads;
std::vector<uint64_t> g_loop_gaps_comm;
std::vector<Msg> g_rx;
bool g_hb_on = true;
uint64_t g_hb_period_us = 25000;

// ---------------------------------------------------------------- 물리
static double wv[4] = {0, 0, 0, 0};     // 바퀴 테두리 속도 (mm/s)
static double ws[4] = {0, 0, 0, 0};     // 속도 명령
static bool   released = true;
static double cnt[4] = {0, 0, 0, 0};    // 엔코더 카운트
static double X = 0, Y = 0, YAW = 0, V = 0, YR = 0, DIST = 0;   // YAW rad, YR rad/s
static double gyro_bias_now = 0;
static uint64_t phys_t = 0;
static const double CPR = 1760.0, WD = 67.0;

static void phys_step(double dt) {
  for (int i = 0; i < 4; i++) {
    if (released) {
      wv[i] -= wv[i] * std::min(1.0, dt / W.coast_tau_s);
    } else {
      // 드라이버 속도 PI: 엔코더가 거꾸로 꽂혔으면 드라이버가 재는 속도의 부호가 반대라 되먹임이 양으로 걸려 폭주
      double meas = W.enc_inv[i] ? -wv[i] : wv[i];
      double dv = (ws[i] - meas) * std::min(1.0, dt / W.wheel_tau_s);
      double lim = W.wheel_acc * dt;
      if (dv > lim) dv = lim;
      if (dv < -lim) dv = -lim;
      wv[i] += dv;
      if (wv[i] > W.wheel_max) wv[i] = W.wheel_max;
      if (wv[i] < -W.wheel_max) wv[i] = -W.wheel_max;
    }
  }
  double rim[4];
  for (int i = 0; i < 4; i++) rim[i] = wv[i] + W.mount[i] * W.extra_push_mmps;   // 외란은 차 앞쪽으로
  for (int i = 0; i < 4; i++) cnt[i] += (W.enc_inv[i] ? -1 : 1) * rim[i] * dt * CPR / (M_PI * WD);
  double vL = 0.5 * (W.mount[0] * rim[0] + W.mount[2] * rim[2]) * W.k_left;
  double vR = 0.5 * (W.mount[1] * rim[1] + W.mount[3] * rim[3]) * W.k_right;
  V = 0.5 * (vL + vR);
  YR = (vR - vL) / W.track_mm / W.slip;
  X += V * dt * cos(YAW);
  Y += V * dt * sin(YAW);
  DIST += V * dt;
  YAW += YR * dt;
  gyro_bias_now += W.gyro_bias_drift_dps_per_s * dt;
}

static void phys_to(uint64_t t) {
  while (phys_t < t) {
    uint64_t step = std::min<uint64_t>(t - phys_t, 200);
    phys_step(step * 1e-6);
    phys_t += step;
  }
}

Truth truth() {
  phys_to(g_us);
  return Truth{X, Y, YAW * 180.0 / M_PI, V, YR * 180.0 / M_PI, DIST};
}
double wheel_set(int ch) { return ws[ch]; }
double wheel_speed(int ch) { phys_to(g_us); return wv[ch]; }

// ---------------------------------------------------------------- 이벤트
struct Ev { uint64_t t; int kind; int a; int b; };   // kind 0: rx byte(a), 1: echo edge(sensor a, level b)
struct EvCmp { bool operator()(const Ev &x, const Ev &y) const { return x.t > y.t; } };
#include <queue>
static std::priority_queue<Ev, std::vector<Ev>, EvCmp> evq;

// UART0 (파이 <-> Mega)
static const double BYTE_US = 10.0 * 1e6 / 115200.0;   // 86.8 us
static std::deque<uint8_t> rx_ring;                   // Mega 수신 버퍼 (63바이트)
static unsigned rx_overflow = 0;
static std::deque<uint8_t> tx_ring;                   // Mega 송신 버퍼 (63바이트)
static bool tx_busy = false;
static uint64_t tx_done_t = 0;
static uint8_t tx_cur = 0;

// 핀·인터럽트
static int pin_level[70];
static int pin_mode[70];
static void (*isr_fn[8])(void) = {0};
static uint64_t trig_high_t[2] = {0, 0};
static bool echo_high[2] = {false, false};

// 가짜 브리지
static uint64_t line_free_t = 0;
static uint64_t last_arrival_t = 0;
static uint16_t next_seq = 1;
static uint64_t hb_next = 0;

// 파이 쪽 프레임 해석
static int ps_state = 0; static uint8_t ps_type, ps_len, ps_pos; static uint16_t ps_seq, ps_crc, ps_calc;
static std::vector<uint8_t> ps_buf;
static void pi_feed(uint8_t c, uint64_t t) {
  switch (ps_state) {
    case 0: if (c == FRAME_SOF1) ps_state = 1; break;
    case 1: ps_state = (c == FRAME_SOF2) ? 2 : (c == FRAME_SOF1 ? 1 : 0); break;
    case 2: ps_type = c; ps_calc = crc16_update(0xFFFF, c); ps_state = 3; break;
    case 3: ps_seq = c; ps_calc = crc16_update(ps_calc, c); ps_state = 4; break;
    case 4: ps_seq |= (uint16_t)c << 8; ps_calc = crc16_update(ps_calc, c); ps_state = 5; break;
    case 5: ps_len = c; ps_calc = crc16_update(ps_calc, c); ps_buf.clear(); ps_pos = 0;
            ps_state = ps_len ? 6 : 7; if (ps_len > FRAME_MAX_PAYLOAD) ps_state = 0; break;
    case 6: ps_buf.push_back(c); ps_calc = crc16_update(ps_calc, c); if (++ps_pos >= ps_len) ps_state = 7; break;
    case 7: ps_crc = c; ps_state = 8; break;
    case 8: ps_crc |= (uint16_t)c << 8; ps_state = 0;
            if (ps_crc == ps_calc) g_rx.push_back(Msg{t, ps_type, ps_seq, ps_buf});
            else fprintf(stderr, "[sim] 파이 쪽 CRC 오류\n");
            break;
  }
}

static void tx_kick(uint64_t now) {
  if (!tx_busy && !tx_ring.empty()) {
    tx_cur = tx_ring.front(); tx_ring.pop_front();
    tx_busy = true;
    tx_done_t = now + (uint64_t)BYTE_US;
  }
}

static uint16_t frame_out(uint8_t type, uint16_t seq, const uint8_t *pl, uint8_t len, bool drop) {
  uint8_t f[FRAME_OVERHEAD + FRAME_MAX_PAYLOAD];
  f[0] = FRAME_SOF1; f[1] = FRAME_SOF2; f[2] = type; f[3] = seq & 0xFF; f[4] = seq >> 8; f[5] = len;
  if (len) memcpy(f + 6, pl, len);
  uint16_t crc = 0xFFFF;
  for (int i = 2; i < 6 + len; i++) crc = crc16_update(crc, f[i]);
  f[6 + len] = crc & 0xFF; f[7 + len] = crc >> 8;
  int n = FRAME_OVERHEAD + len;
  uint64_t t0 = std::max<uint64_t>(g_us + (uint64_t)W.usb_latency_us, line_free_t);
  for (int i = 0; i < n; i++) {
    uint64_t ta = t0 + (uint64_t)((i + 1) * BYTE_US);
    if (!drop) evq.push(Ev{ta, 0, f[i], 0});
    last_arrival_t = ta;
  }
  line_free_t = t0 + (uint64_t)(n * BYTE_US);
  return seq;
}

static double sonar_dist(int i) {
  phys_to(g_us);
  double d;
  if (i == 0) d = (W.front_obs_x < 0) ? -1 : (W.front_obs_x - X - 150.0);
  else        d = (W.rear_obs_x < -1e8) ? -1 : (X - W.rear_obs_x - 150.0);
  return d;
}

static void schedule_echo(int i, uint64_t t) {
  if (i == 0 && W.front_dead) return;
  if (i == 1 && W.rear_dead) return;
  if (i == 0 ? W.front_echo_open : W.rear_echo_open) return;
  double d = sonar_dist(i);
  double width;
  if (d < 0 || d > 4500) width = 30000;
  else width = std::max(20.0, d + gauss(W.sonar_noise_mm)) / 0.1715;
  uint64_t rise = t + 250;
  evq.push(Ev{rise, 1, i, 1});
  evq.push(Ev{rise + (uint64_t)width, 1, i, 0});
}

static const int ECHO_PIN_[2] = {2, 3};
static const int TRIG_PIN_[2] = {4, 5};

static uint64_t wdt_last = 0; static bool wdt_on = false; static uint64_t wdt_worst = 0;

static void process_until(uint64_t t) {
  for (;;) {
    uint64_t next = t;
    if (g_hb_on && hb_next < g_us) hb_next = g_us;   // HEARTBEAT를 껐다 다시 켜면 지금부터 (밀린 것을 과거 시각으로 몰아 보내지 않음)
    if (!evq.empty() && evq.top().t < next) next = evq.top().t;
    if (tx_busy && tx_done_t < next) next = tx_done_t;
    if (g_hb_on && hb_next < next) next = hb_next;
    if (next >= t && !(next == t && ((!evq.empty() && evq.top().t == t) || (tx_busy && tx_done_t == t)))) break;
    phys_to(next);
    g_us = next;
    if (tx_busy && tx_done_t <= next) {
      tx_busy = false;
      pi_feed(tx_cur, tx_done_t);
      tx_kick(tx_done_t);
      continue;
    }
    if (g_hb_on && hb_next <= next) {
      frame_out(MSG_HEARTBEAT, 0, nullptr, 0, false);
      hb_next += g_hb_period_us;
      continue;
    }
    if (!evq.empty() && evq.top().t <= next) {
      Ev e = evq.top(); evq.pop();
      if (e.kind == 0) {
        if (rx_ring.size() < 63) rx_ring.push_back((uint8_t)e.a); else rx_overflow++;
      } else if (e.kind == 2) {                 // 떠 있는 Echo 핀의 잡음 (반주기 8.3 ms, 흔들림 있음)
        int pin = ECHO_PIN_[e.a];
        if (pin_mode[pin] == INPUT_PULLUP) { pin_level[pin] = 1; continue; }
        pin_level[pin] = e.b;
        if (isr_fn[e.a + 4]) isr_fn[e.a + 4]();
        evq.push(Ev{next + 8333 + (uint64_t)(rng() % 1000), 2, e.a, !e.b});
      } else {
        if (e.a == 0 ? W.front_echo_open : W.rear_echo_open) continue;
        pin_level[ECHO_PIN_[e.a]] = e.b;
        echo_high[e.a] = e.b;
        if (isr_fn[e.a + 4]) isr_fn[e.a + 4]();
      }
      continue;
    }
  }
  phys_to(t);
  g_us = t;
}

void sim_cpu(uint32_t us) { process_until(g_us + us); }
// 달리는 중에 Echo 선이 빠짐: 핀 상태는 펌웨어가 고른 입력 모드(INPUT / INPUT_PULLUP)를 따른다
void sim_echo_open(int i) {
  (i ? W.rear_echo_open : W.front_echo_open) = true;
  int pin = ECHO_PIN_[i];
  pin_level[pin] = (pin_mode[pin] == INPUT_PULLUP) ? 1 : 0;
  if (pin_mode[pin] != INPUT_PULLUP) evq.push(Ev{g_us + 3000, 2, i, 1});
}
uint64_t sim_now_us() { return g_us; }

// ---------------------------------------------------------------- Arduino API
uint8_t MCUSR = 0;
uint32_t millis(void) { return (uint32_t)(g_us / 1000); }
uint32_t micros(void) { return (uint32_t)g_us; }
void delay(unsigned long ms) { process_until(g_us + ms * 1000ULL); }
void delayMicroseconds(unsigned int us) { process_until(g_us + us); }
void pinMode(uint8_t pin, uint8_t mode) {
  pin_mode[pin] = mode;
  for (int i = 0; i < 2; i++) if (pin == ECHO_PIN_[i] && (i ? W.rear_echo_open : W.front_echo_open)) {
    pin_level[pin] = (mode == INPUT_PULLUP) ? 1 : 0;
    if (mode != INPUT_PULLUP) evq.push(Ev{g_us + 3000, 2, i, 1});   // 떠 있는 입력: 전원 잡음(60 Hz)으로 오르내림
  }
}
void digitalWrite(uint8_t pin, uint8_t v) {
  if (pin == 13) { sim_cpu(W.cpu_tick_us); }     // ledUpdate는 10 ms 주기 끝에 한 번: 그 주기의 부동소수점 계산 비용
  for (int i = 0; i < 2; i++) if (pin == TRIG_PIN_[i]) {
    if (v) trig_high_t[i] = g_us;
    else if (pin_level[pin] && g_us - trig_high_t[i] >= 10 && !echo_high[i]) schedule_echo(i, g_us);
  }
  pin_level[pin] = v;
  sim_cpu(2);
}
int digitalRead(uint8_t pin) { sim_cpu(2); return pin_level[pin]; }
int digitalPinToInterrupt(uint8_t pin) { return pin == 2 ? 4 : pin == 3 ? 5 : -1; }
void attachInterrupt(int irq, void (*fn)(void), int) { if (irq >= 0 && irq < 8) isr_fn[irq] = fn; }
void noInterrupts(void) {}
void interrupts(void) {}
void wdt_enable(int) { wdt_on = true; wdt_last = g_us; }
void wdt_disable(void) { wdt_on = false; }
void wdt_reset(void) {
  if (wdt_on) {
    uint64_t gap = g_us - wdt_last;
    if (gap > wdt_worst) wdt_worst = gap;
    if (gap > 500000) fprintf(stderr, "[sim] 워치독 시간 초과 %llu us\n", (unsigned long long)gap);
  }
  wdt_last = g_us;
}

HardwareSerial Serial(0), Serial2(2), Serial3(3);
void HardwareSerial::begin(unsigned long) {}
int HardwareSerial::available(void) { if (port) return 0; sim_cpu(1); return (int)rx_ring.size(); }
int HardwareSerial::read(void) {
  if (port || rx_ring.empty()) return -1;
  uint8_t c = rx_ring.front(); rx_ring.pop_front();
  sim_cpu(5);
  return c;
}
size_t HardwareSerial::write(uint8_t b) {
  if (port) return 1;
  while (tx_ring.size() >= 63) process_until(tx_done_t);   // 버퍼가 차면 막힘 (실제 Arduino와 같음)
  tx_ring.push_back(b);
  tx_kick(g_us);
  sim_cpu(2);
  return 1;
}
size_t HardwareSerial::write(const uint8_t *b, size_t n) { for (size_t i = 0; i < n; i++) write(b[i]); return n; }
int HardwareSerial::availableForWrite(void) { return port ? 63 : 63 - (int)tx_ring.size(); }

// ---------------------------------------------------------------- I2C
TwoWire Wire;
static uint8_t tw_addr; static std::vector<uint8_t> tw_buf;
static uint8_t drv_ptr = 0, mpu_ptr = 0;
static bool drv_ptr_stopped = false;   // 드라이버 레지스터 번호를 STOP으로 끝냈는지
unsigned g_drv_read_after_stop = 0;    // STOP 뒤에 새로 읽은 횟수 (실차에서는 0이 돌아옴)
static std::deque<uint8_t> tw_rd;
void TwoWire::begin(void) {}
void TwoWire::setClock(uint32_t) {}
void TwoWire::setWireTimeout(uint32_t, bool) {}
void TwoWire::beginTransmission(uint8_t a) { tw_addr = a; tw_buf.clear(); }
size_t TwoWire::write(uint8_t b) { tw_buf.push_back(b); return 1; }

static bool present(uint8_t a) {
  if (a == 0x26) return W.driver_present;
  if (a == 0x68) return W.imu_present;
  return false;
}
static int16_t be16(const uint8_t *p) { return (int16_t)(((uint16_t)p[0] << 8) | p[1]); }

uint8_t TwoWire::endTransmission(void) { return endTransmission((uint8_t)1); }
uint8_t TwoWire::endTransmission(uint8_t sendStop) {
  sim_cpu(20 + (uint32_t)((1 + tw_buf.size()) * 90));
  if (!present(tw_addr)) return 2;
  if (tw_buf.empty()) return 0;
  uint8_t reg = tw_buf[0];
  if (tw_addr == 0x26) g_i2c_log.push_back(I2cXfer{g_us, tw_addr, false, reg, std::vector<uint8_t>(tw_buf.begin() + 1, tw_buf.end())});
  if (tw_addr == 0x26) {
    drv_ptr = reg;
    drv_ptr_stopped = (sendStop != 0);
    if (reg == 0x06 && tw_buf.size() == 9) {
      phys_to(g_us);
      SpeedWrite s; s.t_done = g_us; s.pwm = false;
      for (int i = 0; i < 4; i++) { s.m[i] = be16(&tw_buf[1 + 2 * i]); ws[i] = s.m[i]; }
      released = false;
      g_speed_writes.push_back(s);
    } else if (reg == 0x07 && tw_buf.size() == 9) {
      phys_to(g_us);
      SpeedWrite s; s.t_done = g_us; s.pwm = true;
      bool zero = true;
      for (int i = 0; i < 4; i++) { s.m[i] = be16(&tw_buf[1 + 2 * i]); if (s.m[i]) zero = false; }
      if (zero) { released = true; for (int i = 0; i < 4; i++) ws[i] = 0; }
      g_speed_writes.push_back(s);
    }
  } else if (tw_addr == 0x68) {
    mpu_ptr = reg;
  }
  return 0;
}

uint8_t TwoWire::requestFrom(uint8_t a, uint8_t len) {
  sim_cpu(20 + (uint32_t)((1 + len) * 90));
  tw_rd.clear();
  if (!present(a)) return 0;
  phys_to(g_us);
  if (a == 0x26 && drv_ptr_stopped) {
    // 실차 Yahboom 드라이버: 레지스터 번호를 STOP으로 끝낸 뒤 새로 읽으면 빈 값(0)을 돌려준다 (Yahboom 예제는 STOP 없이 이어 읽음)
    g_drv_read_after_stop++;
    for (int i = 0; i < len; i++) tw_rd.push_back(0);
  } else if (a == 0x26) {
    if (drv_ptr >= 0x21 && drv_ptr <= 0x27 && ((drv_ptr - 0x21) % 2 == 0)) {
      int ch = (drv_ptr - 0x21) / 2;
      uint16_t c = (uint16_t)(int32_t)floor(cnt[ch]);
      tw_rd.push_back(c >> 8); tw_rd.push_back(c & 0xFF);
      g_enc_reads[ch].push_back(g_us);
    } else if (drv_ptr == 0x08) {
      tw_rd.push_back(0); tw_rd.push_back(118);
    } else {
      for (int i = 0; i < len; i++) tw_rd.push_back(0);
    }
  } else if (a == 0x68) {
    if (mpu_ptr == 0x47) {
      sim_cpu(W.cpu_gyro_us);
      double dps = W.gyro_sign * YR * 180.0 / M_PI * W.gyro_scale + W.gyro_bias_dps + gyro_bias_now + gauss(W.gyro_noise_dps);
      double raw = dps * 65.5;
      if (raw > 32767) raw = 32767;
      if (raw < -32768) raw = -32768;
      int16_t r = (int16_t)lround(raw);
      tw_rd.push_back((uint16_t)r >> 8); tw_rd.push_back(r & 0xFF);
      g_gyro_reads.push_back(g_us);
    } else {
      for (int i = 0; i < len; i++) tw_rd.push_back(0);
    }
  }
  while ((int)tw_rd.size() > len) tw_rd.pop_back();
  if (a == 0x26) g_i2c_log.push_back(I2cXfer{g_us, a, true, drv_ptr, std::vector<uint8_t>(tw_rd.begin(), tw_rd.end())});
  return (uint8_t)tw_rd.size();
}
int TwoWire::read(void) { if (tw_rd.empty()) return -1; int c = tw_rd.front(); tw_rd.pop_front(); return c; }

// ---------------------------------------------------------------- 실행
extern void setup(void);
extern void loop(void);
void sim_boot() {
  rng.seed(W.seed);
  hb_next = 0;
  setup();
}
void sim_run_until(uint64_t t) {
  while (g_us < t) {
    loop();
    sim_cpu(W.cpu_loop_us);
  }
}

// ---------------------------------------------------------------- 브리지 API
uint16_t bridge_send(uint8_t type, const uint8_t *pl, uint8_t len, int force_seq, bool drop) {
  uint16_t seq;
  if (force_seq >= 0) seq = (uint16_t)force_seq;
  else { seq = next_seq; next_seq = (uint16_t)(next_seq % 65535 + 1); }
  return frame_out(type, seq, pl, len, drop);
}
uint64_t bridge_last_arrival_us() { return last_arrival_t; }
uint16_t send_move(int dist, int speed) {
  uint8_t p[4] = { (uint8_t)(dist & 0xFF), (uint8_t)((uint16_t)dist >> 8), (uint8_t)(speed & 0xFF), (uint8_t)((uint16_t)speed >> 8) };
  return bridge_send(MSG_CMD_MOVE, p, 4);
}
uint16_t send_rotate(double deg, int rate) {
  int a = (int)lround(deg * 10);
  uint8_t p[4] = { (uint8_t)(a & 0xFF), (uint8_t)((uint16_t)a >> 8), (uint8_t)(rate & 0xFF), (uint8_t)((uint16_t)rate >> 8) };
  return bridge_send(MSG_CMD_ROTATE, p, 4);
}
uint16_t send_simple(uint8_t type) { return bridge_send(type, nullptr, 0); }

int16_t  g16(const Msg &m, int o) { return (int16_t)(m.p[o] | (m.p[o + 1] << 8)); }
uint16_t gu16(const Msg &m, int o) { return (uint16_t)(m.p[o] | (m.p[o + 1] << 8)); }
uint32_t gu32(const Msg &m, int o) { return (uint32_t)m.p[o] | ((uint32_t)m.p[o + 1] << 8) | ((uint32_t)m.p[o + 2] << 16) | ((uint32_t)m.p[o + 3] << 24); }
int32_t  g32(const Msg &m, int o) { return (int32_t)gu32(m, o); }
const Msg *find_ack(uint16_t seq, size_t from) {
  for (size_t i = from; i < g_rx.size(); i++) if (g_rx[i].type == MSG_CMD_ACK && gu16(g_rx[i], 0) == seq) return &g_rx[i];
  return nullptr;
}
const Msg *find_done(uint16_t seq, size_t from) {
  for (size_t i = from; i < g_rx.size(); i++) if (g_rx[i].type == MSG_CMD_DONE && gu16(g_rx[i], 0) == seq) return &g_rx[i];
  return nullptr;
}
const Msg *find_event(uint8_t code, size_t from) {
  for (size_t i = from; i < g_rx.size(); i++) if (g_rx[i].type == MSG_EVENT && g_rx[i].p[0] == code) return &g_rx[i];
  return nullptr;
}
bool wait_done(uint16_t seq, uint64_t timeout_us) {
  uint64_t end = g_us + timeout_us;
  while (g_us < end) {
    sim_run_until(g_us + 5000);
    if (find_done(seq)) { sim_run_until(g_us + 20000); return true; }
  }
  return false;
}
void print_done(const Msg *d) {
  if (!d) { printf("  DONE 없음\n"); return; }
  printf("  DONE seq=%u type=0x%02x result=%u reason=%u target=%d actual=%d heading=%d vmax=%u dur=%u\n",
         gu16(*d, 0), d->p[2], d->p[3], d->p[4], g32(*d, 5), g32(*d, 9), g16(*d, 13), gu16(*d, 15), gu32(*d, 17));
}
unsigned sim_rx_overflow() { return rx_overflow; }
void sim_reset_overflow() { rx_overflow = 0; }
uint64_t sim_wdt_worst() { return wdt_worst; }
