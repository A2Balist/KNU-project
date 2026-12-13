// 시뮬레이션 세계 + 가짜 브리지 (시험 드라이버용)
#pragma once
#include <stdint.h>
#include <vector>
#include <string>
#include <functional>
#include "config.h"     // 시뮬레이션 차는 config.h에 적힌 대로 조립된 차 (바퀴 방향·자이로 방향)

// ---------------- 세계 설정
struct WorldCfg {
  // 차량
  double track_mm = 170.0;          // 펌웨어 TRACK_MM과 같은 실제 바퀴 간격
  double slip = 1.3;                // 제자리 회전 미끄럼: 실제 회전 = 운동학 회전 / slip
  double k_left = 1.0, k_right = 1.0;   // 좌/우 실제 굴림 반지름 비 (엔코더 대비 실제 이동)
  double wheel_tau_s = 0.05;        // Yahboom 속도 PI 응답 시정수
  double wheel_acc = 2000.0;        // 바퀴 최대 가감속 (mm/s^2)
  double coast_tau_s = 0.15;        // PWM 0 (풀림) 때 감속 시정수
  double extra_push_mmps = 0.0;     // 외란: 모든 바퀴에 더해지는 속도 (내리막 등)
  // 배선 변수 (채널 좌우는 config.h WHEEL_SIDE_INIT { 0, 1, 0, 1 }과 같음)
  int    mount[4] = WHEEL_SIGN_INIT;   // 드라이버가 + 방향으로 돌릴 때 그 바퀴가 차를 앞으로 미는지(+1) 뒤로 미는지(-1)
  bool   enc_inv[4] = {false, false, false, false};   // 엔코더 A/B가 드라이버 모터 종류 설정과 반대로 꽂힘 -> 드라이버 PID 폭주
  double wheel_max = 1000.0;        // 모터 최고 속도 (L형 520 무부하 300 rpm x 67 mm 바퀴 = 약 1050 mm/s)
  // 자이로
  double gyro_bias_dps = 0.0;       // 켤 때 치우침
  double gyro_bias_drift_dps_per_s = 0.0;
  double gyro_noise_dps = 0.03;
  double gyro_scale = 1.0;
  int    gyro_sign = GYRO_Z_SIGN;  // MPU 칩 방향: 위를 보면 1, 뒤집혔으면 -1 (칩이 재는 Z축 = 이 값 x 실제 회전)
  bool   imu_present = true;
  // 초음파 (차 중심에서 범퍼까지 150 mm, 장애물이 없으면 <0)
  double front_obs_x = -1;          // 세계 x 좌표 (차가 +x로 출발)
  double rear_obs_x = -1e9;         // 이 값보다 작으면 없음
  bool   front_dead = false, rear_dead = false;
  bool   front_echo_open = false, rear_echo_open = false;   // Echo 선이 빠짐: INPUT이면 60 Hz 잡음, INPUT_PULLUP이면 HIGH
  double sonar_noise_mm = 3.0;
  // 배선
  bool   driver_present = true;
  // CPU 비용 모델 (us)
  uint32_t cpu_loop_us = 12, cpu_tick_us = 450, cpu_gyro_us = 40, cpu_frame_us = 60;
  // 통신
  double usb_latency_us = 1000;     // 파이 -> Mega 바이트가 도착하기까지
  uint32_t seed = 1;
};
extern WorldCfg W;

// ---------------- 시각
uint64_t sim_now_us();
void     sim_run_until(uint64_t t_us);       // loop()를 돌리며 시간을 진행
void     sim_boot();                          // setup()

// ---------------- 실제 상태 (정답값)
struct Truth { double x, y, yaw_deg, v, yaw_rate_dps, dist_signed; };
Truth truth();
double wheel_set(int ch);                    // 드라이버에 마지막으로 쓰인 속도 명령

// ---------------- 기록 (정답 측정용)
struct SpeedWrite { uint64_t t_done; int16_t m[4]; bool pwm; };
extern std::vector<SpeedWrite> g_speed_writes;
struct I2cXfer { uint64_t t; uint8_t addr; bool read; uint8_t reg; std::vector<uint8_t> data; };
extern std::vector<I2cXfer> g_i2c_log;       // 드라이버(0x26)와 주고받은 것 전부 (규격 대조용)
double wheel_speed(int ch);                  // 바퀴 실제 테두리 속도 (mm/s)
extern std::vector<uint64_t> g_enc_reads[4];
extern std::vector<uint64_t> g_gyro_reads;
extern std::vector<uint64_t> g_loop_gaps_comm;   // commService 사이 간격 (근사: loop 간격)

// ---------------- 가짜 브리지
struct Msg {
  uint64_t t;           // 마지막 바이트가 Mega UART를 떠난 시각
  uint8_t type; uint16_t seq;
  std::vector<uint8_t> p;
};
extern std::vector<Msg> g_rx;                 // Mega -> 파이 메시지 전부
extern bool g_hb_on;
extern uint64_t g_hb_period_us;
uint16_t bridge_send(uint8_t type, const uint8_t *pl, uint8_t len, int force_seq = -1, bool drop = false);
uint64_t bridge_last_arrival_us();            // 마지막으로 보낸 프레임의 마지막 바이트 도착 시각
uint16_t send_move(int dist, int speed);
uint16_t send_rotate(double deg, int rate);
uint16_t send_simple(uint8_t type);

// 메시지 해석 도우미
int16_t  g16(const Msg &m, int o);
uint16_t gu16(const Msg &m, int o);
int32_t  g32(const Msg &m, int o);
uint32_t gu32(const Msg &m, int o);
const Msg *find_ack(uint16_t seq, size_t from = 0);
const Msg *find_done(uint16_t seq, size_t from = 0);
const Msg *find_event(uint8_t code, size_t from = 0);
bool wait_done(uint16_t seq, uint64_t timeout_us);
void print_done(const Msg *d);
