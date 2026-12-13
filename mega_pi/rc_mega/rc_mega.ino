/*
 * rc_mega.ino  -  종프 5조 제어 모듈 (Arduino Mega 2560 + 라즈베리 파이 4)
 *
 * 라즈베리 파이의 mcu_bridge(C, pi/ 폴더)가 USB 시리얼(115200 bps)로 보내는 CRC16 프레임 명령을 받아
 * 수행하고, 결과와 상태를 같은 길로 돌려보낸다. 판단 모듈은 mcu_bridge에 소켓으로 붙는다.
 * 통신 규격: protocol.h (mcu_bridge도 이 파일을 그대로 include) / 설정값: config.h
 *
 * 설계서 그림6 컴포넌트
 *   C-01 CommHandler      프레임 수신·CRC16·중복 SEQ·형식/범위 검사, ACK/DONE/EVENT/BOOT/TELEMETRY 송신
 *   C-02 SafetyMonitor    유일한 출력 경로(gateWrite), HB 100 ms 감시, AEB-L0 초음파 직접 제동,
 *                         스톨·센서·I2C·과속 감시, E-STOP 래치, 워치독
 *   C-03 MotionController 명령 상태기계, 속도 프로파일, 차동 분배, 헤딩 보정, 완료 판정
 *   C-04 WheelSpeedPID    Yahboom 드라이버 내장 속도 PI 사용 (좌/우 2채널 속도 명령)
 *   C-05 StateEstimator   엔코더 10 ms, 자이로 5 ms, 누적·명령 기준 거리, yaw, 위치(x, y), 영점 보정
 *   C-06 Drivers          I2C(드라이버 0x26, MPU 0x68), US-100 (펄스 또는 UART2/3), 워치독
 *
 * 요구사항 추적
 *   C-F-01  readEncoderPair() 바퀴마다 10 ms   C-F-02  readGyro() 5 ms마다   C-F-03  MOVE
 *   C-F-04  ROTATE (좌우 반대 회전)       C-F-05  BRAKE                    C-F-06  sendDone()
 *   C-F-07  handleFrame() -> sendAck()   C-F-08  startMotion() 선점 규칙   C-F-09  sendTelemetry() 20 ms
 *   C-F-10  gyroCalibrate()/CALIBRATE/정지 중 영점 추적                     C-F-11  safetyChecks() HB
 *   C-NF-01 명령을 받으면 그 자리에서 바퀴 출력 (ACK latency_us)            C-NF-02/03 V_LIMIT, W_LIMIT
 *   C-NF-04 감속 프로파일 + 잔여 거리      C-NF-05 자이로 회전각             C-NF-06 직진 헤딩 보정
 *   C-F-12  EV_AEB (감지 ~ 정지 명령 시간)
 *
 * 1.1 (요구사항 점검 뒤 수정)
 *   - C-F-08  전진 중 후진 MOVE(방향 바꾸기)를 SENSOR로 거부하던 문제: 받아 두고, 멈춘 뒤 그쪽 초음파를 확인하고 출발
 *   - C-F-07/08 재전송된 명령이 다른 명령 뒤에 도착하면 다시 실행되던 문제: 최근 ACK 8개 기억 + 오래된 움직임 명령 거부(STALE)
 *   - C-F-09  DONE·EVENT 바로 뒤의 TELEMETRY가 빠지던 문제: 버리지 않고 송신 버퍼가 비는 대로 보냄
 *   - C-NF-01 ACK latency_us가 기다린 시간을 빼고 재던 문제: 프레임이 들어왔을 수 있는 가장 이른 시각부터 잼 (상한)
 *   - C-NF-03 미끄럼이 적은 바닥에서 목표 각속도를 15% 넘던 문제: 피드포워드 1.0 + 적분이 양쪽으로 보정
 *   - C-NF-05 바퀴 응답이 느리면 회전이 목표를 지나치던 문제: 멈춘 뒤 2도 넘게 남으면 천천히 다시 맞춤, 자이로 감도 보정값
 *
 * 1.2 (배선도 대조 뒤 수정)
 *   - 모터 설정(종류·감속비·선 수·데드존)을 config.h로 (엔코더 선을 꽂는 방법에 따라 종류 1/2가 달라짐)
 *   - 엔코더 선과 모터 종류가 어긋나 드라이버 속도 제어가 폭주하면 속도 0 명령이 안 먹으므로,
 *     E-STOP 뒤 바퀴가 줄지 않으면 모터 전원을 끊음(PWM 0). 바퀴 점검·정지 중 폭주도 잡아냄
 *
 * 1.3 (배선도 대조 2차)
 *   - 초음파 Echo 핀 풀업: 선이 빠지면 떠 있는 핀이 잡음을 가짜 거리로 읽어 AEB가 꺼지던 문제 -> SENSOR로 정지
 *
 * 1.4 (코드 검토)
 *   - 드라이버 응답이 느린 차에서 정상 제동을 '폭주'로 오인해 모터 전원을 끊고 DRV_MOTOR_TYPE을 의심하라고 알리던 문제:
 *     E-STOP 뒤·정지 중 폭주 판정을 '0.3초 동안 거의 줄지 않음(90% 이상)'으로 좁힘
 *   - 회전 정지 지연 학습: 1.5초 안에 서지 않은 경우의 값은 배우지 않음
 *   - SET_PARAM으로 상태 보고·통신 두절 감시를 끌 수 없게 함 (tel 10~1000 ms, hb 20~1000 ms, 0 거부)
 *   - LOG 글자가 64바이트에서 잘릴 때 한글 글자 중간에서 끊지 않음
 *
 * 실차 점검 반영 (2026-11-30, rc_demo_turnfix.ino와 제어·엔코더 읽기를 맞춤)
 *   - 드라이버 읽기를 STOP 없이 이어 읽기(반복 시작)로: STOP 후 읽으면 엔코더·배터리가 늘 0이던 문제 (실차 enc_test)
 *   - config.h: WHEEL_SIGN_INIT { +1, -1, -1, +1 }, GYRO_Z_SIGN -1 (실차 점검 값)
 *   - 회전 다시 맞추기: 덜 돈 경우만 같은 방향으로 천천히(ROT_FIX_DPS) 마저 돈다. 지나친 회전은 되돌리지 않음
 *     (멈춘 뒤 반대로 잠깐 도는 모습 방지). 마저 도는 구간은 비례항 없이 출발, 정지 지연 학습·'거의 안 돎' 감시에서 뺌.
 *     본 회전은 ROT_EARLY_DEG만큼 일찍 멈춰 모자라게 끝나는 쪽으로
 *   - 이동도 정지 명령 뒤 더 간 거리를 재서 다음 정지 시점에 씀 (MOVE_LAG_S는 처음 값)
 *
 * 1.5 (mega_pi_1.5_changes.zip의 펌웨어 변경을 합침)
 *   - AEB done을 받자마자 clear_estop + 후진을 보내면, 아직 감속 중인 차에 AEB가 다시 걸려 후진이 취소되던 문제:
 *     새 명령이 앞 움직임이 멈추길 기다리는 중(PH_PRE)에는 지금 진행 방향 센서로 AEB를 다시 걸지 않음
 *
 * 1.6 (2026-12-02, AEB 뒤 다시 출발)
 *   - 위 '실차 점검 반영'을 포함해 펌웨어 번호를 올림
 *   - AEB로 선 뒤 판단 모듈이 MOVE·ROTATE를 보내면 clear_estop 없이 받아 출발한다 (그 명령이 해제를 겸함).
 *     예전에는 clear_estop을 먼저 받지 않으면 ACK ESTOP으로 거부해 차가 움직이지 않았다.
 *     장애물이 그대로인 쪽으로 가는 MOVE는 지금처럼 ACK OBSTACLE로 거부한다 (받은 명령이 거부되면 E-STOP도 그대로).
 *     AEB가 아닌 E-STOP(통신 두절·센서 고장·걸림·과속·I2C·설정 오류)과 AEB 뒤 모터 전원을 끊은 경우는 지금처럼 clear_estop 필요
 *   - 1.5의 AEB 예외를 ROTATE에도: AEB 직후 바로 회전을 보내도 감속 중 AEB가 다시 걸려 취소되지 않음
 *
 * 1.7 (2026-12-02, 수동 조작: handoff/dependencies/mega_cmd_drive_patch.md, C-F-17·C-F-18·C-NF-07)
 *   - CMD_DRIVE(0x13, i16 왼쪽·오른쪽 mm/s): IDLE·MANUAL에서만 받아 MODE_MANUAL(5)로 바로 반영 (C-F-17).
 *     정상이면 ACK 없음, 길이가 4가 아니면 ACK BAD_LEN만. 바퀴마다 ±300 mm/s (C-NF-07)
 *   - 데드맨 (C-F-18): 200 ms 동안 안 오면 BRAKE로 서고 IDLE로 (기존 제동 경로, DONE은 보내지 않음)
 *   - MANUAL에서 MOVE·ROTATE·SET_PARAM은 ACK BUSY, BRAKE는 받음 (제동 뒤 IDLE). E-STOP·제동 중 DRIVE는 무시
 *   - 통신 두절·AEB·초음파 고장·걸림·과속 감시를 MANUAL에도 (패치 문서 6: 수동 주행에도 걸려야 함)
 *   - 패치 문서에 더한 것: 제자리 회전 성분은 90 도/s에 해당하는 바퀴 속도까지 (C-NF-03. ±300으로 제자리 돌면 회전 과속 감시에 걸림),
 *     막혔거나 응답 없는 쪽 초음파 방향으로 가는 입력은 0 (출발 전 AEB-L0. 반대쪽·제자리 회전은 허용)
 *   - 번호 충돌 정리: 0x13과 상태 5가 기존 CLEAR_ESTOP·TEST와 겹쳐 CLEAR_ESTOP을 0x18, TEST를 7로 옮김
 *     (0x13은 제어 설계서 메시지 표에서 빈 번호, bridge_cmd_drive_patch.py). CLEAR_ESTOP은 길이 0만 받음
 */

#include <Wire.h>
#include <string.h>
#include <stdlib.h>
#include <stdarg.h>
#include <stdio.h>
#include <math.h>
#include <avr/wdt.h>
#include <avr/pgmspace.h>
#include "config.h"
#include "protocol.h"

#define FW_MAJOR          1
#define FW_MINOR          7

#define TICK_MS           10UL      // 설계서: 10 ms 고정 틱 (제어·엔코더)
#define GYRO_US           5000UL    // 자이로는 5 ms마다 (C-F-02 10 ms 이하를 여유 있게)
#define US_PERIOD_MS      30UL      // 펄스 모드 초음파 발사 간격
#define US_UART_GAP_MS    10UL      // UART 모드: 응답 뒤 다음 측정까지 쉬는 시간
#define US_UART_WAIT_MS   80UL      // UART 모드: 응답을 이만큼 기다림
#define SETTLE_V          10.0f
#define SETTLE_W          3.0f
#define SETTLE_MS         200UL
#define SETTLE_MAX_MS     1500UL
#define PRE_MAX_MS        1500UL
#define NO_OBJECT_MM      9999
#define NO_DATA_MM        (-1)
#define RX_FRAME_TIMEOUT_MS 20UL

#define DRV_ADDR          0x26
#define REG_TYPE          0x01
#define REG_DEADZONE      0x02
#define REG_LINE          0x03
#define REG_PHASE         0x04
#define REG_WHEEL         0x05
#define REG_SPEED         0x06
#define REG_PWM           0x07
#define REG_BATT          0x08
#define REG_ENC_LOW(ch)   (0x21 + 2 * (ch))

#define MPU_ADDR          0x68
#define GYRO_LSB_PER_DPS  65.5f     // +-500 deg/s
#define LED_PIN           13

const float MM_PER_COUNT = 3.14159265f * WHEEL_DIA_MM / COUNTS_PER_REV;
const float DEG2RAD      = 0.0174532925f;

const uint8_t WHEEL_SIDE[4] = WHEEL_SIDE_INIT;
const int8_t  WHEEL_SIGN[4] = WHEEL_SIGN_INIT;

/* ======================================================= 형 정의 (함수보다 먼저) */

enum Phase : uint8_t { PH_PRE, PH_RUN, PH_POST };    // 이전 동작 정지 대기 / 실행 / 정지 확인

struct Cmd {
  uint16_t seq;
  uint8_t  type;        // MSG_CMD_MOVE / ROTATE / BRAKE
  uint8_t  phase;
  int8_t   dir;
  float    target;      // mm 또는 deg (부호 포함)
  float    rate;        // mm/s 또는 deg/s
  float    ref;         // 속도 프로파일 현재값
  float    rot_i;       // 회전 적분항
  float    base;        // 시작 시점 거리 또는 yaw
  float    yaw0;        // MOVE 기준 헤딩
  float    goal;        // ROTATE 목표 yaw (절대값)
  float    seg0;        // ROTATE 이번 구간 시작 yaw (다시 맞추기 포함)
  float    stop_meas;   // 정지 명령 때 거리(MOVE) 또는 yaw(ROTATE)
  float    stop_v;      // 정지 명령 때 속도 (mm/s 또는 deg/s, 진행 방향 +)
  uint8_t  fixes;       // ROTATE 다시 맞춘 횟수 (덜 돈 만큼 마저 돈 횟수)
  float    vmax_seen;
  uint32_t t_start_ms, t_phase_ms, t_limit_ms;
};

// 리틀 엔디언으로 payload를 채우는 도우미
struct Pack {
  uint8_t b[FRAME_MAX_PAYLOAD];
  uint8_t n;
  Pack() : n(0) {}
  void u8(uint8_t v)   { if (n < FRAME_MAX_PAYLOAD) b[n++] = v; }
  void u16(uint16_t v) { u8((uint8_t)(v & 0xFF)); u8((uint8_t)(v >> 8)); }
  void i16(int16_t v)  { u16((uint16_t)v); }
  void u32(uint32_t v) { u16((uint16_t)(v & 0xFFFF)); u16((uint16_t)(v >> 16)); }
  void i32(int32_t v)  { u32((uint32_t)v); }
};

/* ======================================================= 전역 상태 */

static uint8_t  mode = MODE_IDLE;
static Cmd      cur;

// C-01
static uint8_t  rx_state = 0, rx_type = 0, rx_len = 0, rx_pos = 0;
static uint16_t rx_seq = 0, rx_crc = 0, rx_crc_calc = 0;
static uint8_t  rx_buf[FRAME_MAX_PAYLOAD];
static uint32_t rx_start_ms = 0;
static uint16_t tx_seq = 0;
static uint32_t last_rx_ms = 0;
static bool     link_up = false;
static uint16_t hb_timeout_ms = HB_TIMEOUT_DEFAULT;
static uint16_t tel_ms = TEL_MS_DEFAULT;
static uint16_t aeb_dist_mm = AEB_DIST_DEFAULT;
static uint16_t tel_tick_ctr = 0;   // 상태 보고: 제어 주기(10 ms)를 세어 보냄
static bool     tel_due = false;    // 보낼 차례인데 송신 버퍼가 차서 아직 못 보냄
static uint32_t reflect_us = 0;
static uint32_t comm_idle_us = 0;   // 직전 commService가 수신 버퍼를 다 비운 시각 (C-NF-01 측정 기준)

// 중복·순서 처리: 최근 ACK 기록 (재전송이면 같은 ACK만 다시), 마지막으로 받은 움직임 명령 SEQ
#define ACK_HIST 8
struct AckRec { uint16_t seq; uint8_t type, code; uint16_t lat; uint32_t ms; bool used; };
static AckRec   ack_hist[ACK_HIST];
static uint8_t  ack_hist_pos = 0;
static bool     mseq_valid = false;
static uint16_t mseq = 0;
static uint32_t mseq_ms = 0;

// C-02
static bool     estop = false;
static uint8_t  estop_why = RSN_NONE;
static uint32_t estop_t_ms = 0;
static float    estop_d0 = 0, estop_v0 = 0;
static float    estop_side0 = 0;      // E-STOP 순간 좌/우 중 빠른 쪽 바퀴 속도
static bool     estop_stop_reported = true;
static uint32_t stop_write_us = 0;
static uint8_t  i2c_streak = 0;
static bool     driver_ok = false;
static uint32_t stall_since[2] = { 0, 0 };
static uint32_t over_since = 0, wrong_turn_since = 0, idle_spin_since = 0;
static float    idle_spin_v0 = 0;
static uint8_t  aeb_cnt[2] = { 0, 0 };
static uint32_t aeb_first_us = 0;
static int16_t  out_l = 0, out_r = 0;
static bool     out_valid = false;
static bool     drv_released = false;   // E-STOP 뒤에도 바퀴가 돌아 모터 전원을 끊은 상태 (clear_estop까지 PWM 0 유지)
static uint8_t  out_refresh = 0;
static float    req_l = 0, req_r = 0;

// C-05
static uint16_t enc_prev[4];
static float    wheel_v[4];
static float    v_left = 0, v_right = 0, v_center = 0;
static float    dist_mm = 0, odo_mm = 0, cmd_d0 = 0, pos_x = 0, pos_y = 0;
static uint32_t enc_t[4] = { 0, 0, 0, 0 };
static float    enc_pend[4] = { 0, 0, 0, 0 };
static uint8_t  enc_ok_cnt = 0;
static bool     imu_present = false, imu_ok = false;
static float    gyro_bias = 0, rate_dps = 0, gyro_raw = 0, yaw_deg = 0;
static uint32_t gyro_last_us = 0;
static uint8_t  imu_fail = 0;
static bool     wheels_still = false, still_now = false;
static uint32_t wheels_still_since = 0, still_since = 0;
static uint16_t batt_dv = 0;
static uint8_t  batt_low_cnt = 0;
static bool     batt_low = false;

// 자이로 영점 다시 잡기 (CALIBRATE, 멈추지 않고 10 ms마다 모음)
static uint8_t  cal_prev_mode = MODE_IDLE;
static uint8_t  cal_n = 0;
static float    cal_sum = 0, cal_min = 0, cal_max = 0;

// 정지 명령 뒤 바퀴가 서기까지 더 가는 시간 (C-NF-04/05). ROT_LAG_S·MOVE_LAG_S에서 시작해
// 회전·이동이 끝날 때마다 실제로 더 간 양으로 고쳐 간다
static float    rot_lag_s = ROT_LAG_S;
static float    move_lag_s = MOVE_LAG_S;

// 수동 주행 (CMD_DRIVE)
static float    drv_l = 0, drv_r = 0;        // 마지막으로 받은 좌/우 목표 (자르고 막은 뒤)
static uint32_t drive_last_ms = 0;           // 마지막 CMD_DRIVE를 받은 시각 (데드맨)
static uint32_t drive_note_ms = 0;           // 무시한 이유 안내 (1초에 한 번)

// 점검 모드
static uint8_t  test_kind = 0, test_ch = 0;
static bool     test_running = false;
static uint32_t test_phase_ms = 0;
static long     test_counts[4];

// 측정 (STATUS)
static uint16_t st_tick_max = 0, st_reflect_max = 0, st_gyro_gap_max = 0, st_enc_gap_max = 0;
static uint16_t st_i2c_fail = 0, st_crc_err = 0, st_tel_skip = 0, st_rx_frames = 0;
static uint32_t tick_count = 0, fast_count = 0;
static uint32_t next_fast_us = 0;
static uint8_t  reset_cause = 0;

static uint16_t sat16u(uint32_t v) { return v > 65535UL ? 65535 : (uint16_t)v; }
static int16_t  sat16(float v) {
  if (v > 32767.0f) return 32767;
  if (v < -32768.0f) return -32768;
  return (int16_t)(v >= 0 ? v + 0.5f : v - 0.5f);
}
static int32_t  r32(float v) { return (int32_t)(v >= 0 ? v + 0.5f : v - 0.5f); }
static int16_t  rd16(const uint8_t *p) { return (int16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8)); }
static int32_t  rd32(const uint8_t *p) {
  return (int32_t)((uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24));
}

/* ======================================================= C-01 CommHandler: 송신 */

static void sendFrame(uint8_t type, const uint8_t *p, uint8_t len) {
  uint8_t h[6];
  h[0] = FRAME_SOF1; h[1] = FRAME_SOF2; h[2] = type;
  h[3] = (uint8_t)(tx_seq & 0xFF); h[4] = (uint8_t)(tx_seq >> 8); h[5] = len;
  tx_seq++;
  uint16_t crc = 0xFFFF;
  for (uint8_t i = 2; i < 6; i++) crc = crc16_update(crc, h[i]);
  for (uint8_t i = 0; i < len; i++) crc = crc16_update(crc, p[i]);
  uint8_t c[2] = { (uint8_t)(crc & 0xFF), (uint8_t)(crc >> 8) };
  Serial.write(h, 6);
  if (len) Serial.write(p, len);
  Serial.write(c, 2);
}

static void sendPack(uint8_t type, const Pack &pk) { sendFrame(type, pk.b, pk.n); }

// 사람이 읽는 안내 (콘솔에 그대로 표시)
static void logText(const char *fmt_P, ...) {
  char buf[FRAME_MAX_PAYLOAD];
  va_list ap;
  va_start(ap, fmt_P);
  vsnprintf_P(buf, sizeof(buf), fmt_P, ap);
  va_end(ap);
  uint8_t n = (uint8_t)strlen(buf);
  if (n == sizeof(buf) - 1) {                        // 잘렸으면 한글(3바이트) 중간에서 끊기지 않게 글자 앞까지 줄임
    uint8_t k = n;
    while (k > 0 && ((uint8_t)buf[k - 1] & 0xC0) == 0x80) k--;   // 이어지는 바이트를 건너
    if (k > 0 && ((uint8_t)buf[k - 1] & 0x80)) {                 // 글자의 첫 바이트: 그 글자가 다 들어왔는지
      uint8_t lead = (uint8_t)buf[k - 1];
      uint8_t need = (lead >= 0xF0) ? 4 : (lead >= 0xE0) ? 3 : 2;
      if (n - (k - 1) < need) n = k - 1;
    }
  }
  sendFrame(MSG_LOG, (const uint8_t *)buf, n);
}
#define LOGF(fmt, ...) logText(PSTR(fmt), ##__VA_ARGS__)

// C-F-07 수락·거부 응답
static void sendAck(uint16_t ref_seq, uint8_t ref_type, uint8_t code, uint32_t lat_us) {
  uint16_t lat = sat16u(lat_us);
  if (code == ACK_OK && lat > st_reflect_max) st_reflect_max = lat;
  Pack pk;
  pk.u16(ref_seq); pk.u8(ref_type); pk.u8(code); pk.u16(lat);
  sendPack(MSG_CMD_ACK, pk);
  AckRec &r = ack_hist[ack_hist_pos];
  ack_hist_pos = (uint8_t)((ack_hist_pos + 1) % ACK_HIST);
  r.seq = ref_seq; r.type = ref_type; r.code = code; r.lat = lat; r.ms = millis(); r.used = true;
}

static void sendEvent(uint8_t code, uint8_t arg, int16_t a, int16_t b, int16_t c, uint16_t d) {
  Pack pk;
  pk.u8(code); pk.u8(arg); pk.i16(a); pk.i16(b); pk.i16(c); pk.u16(d); pk.u32(millis());
  sendPack(MSG_EVENT, pk);
}

/* ======================================================= C-06 Drivers: I2C */

static bool i2cWrite(uint8_t addr, uint8_t reg, const uint8_t *data, uint8_t len) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  for (uint8_t i = 0; i < len; i++) Wire.write(data[i]);
  if (Wire.endTransmission() == 0) return true;
  st_i2c_fail++;
  return false;
}

// 레지스터 번호를 보내고 STOP 없이 이어서 읽는다 (Yahboom 공식 예제 bsp_motor_iic.cpp와 같은 방식)
// STOP 후 새로 읽으면 드라이버가 빈 값(0)을 돌려줘 엔코더·배터리가 늘 0으로 읽혔다 (실차 enc_test로 확인, rc_demo와 같음)
static bool i2cRead(uint8_t addr, uint8_t reg, uint8_t *buf, uint8_t len, bool slow) {
  (void)slow;                                       // 예전 지연용 인자. 호출부를 그대로 두려고 남겨 둠
  Wire.beginTransmission(addr);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) { st_i2c_fail++; return false; }
  if (Wire.requestFrom(addr, len) != len) { st_i2c_fail++; return false; }
  for (uint8_t i = 0; i < len; i++) buf[i] = (uint8_t)Wire.read();
  return true;
}

static void put16be(uint8_t *b, int16_t v) {             // 드라이버 레지스터는 빅 엔디언
  b[0] = (uint8_t)((uint16_t)v >> 8);
  b[1] = (uint8_t)((uint16_t)v & 0xFF);
}

static int16_t toI16(float v) {
  if (v > 1000.0f)  v = 1000.0f;
  if (v < -1000.0f) v = -1000.0f;
  return (int16_t)(v >= 0 ? v + 0.5f : v - 0.5f);
}

/* ======================================================= C-06 Drivers: 모터 드라이버 */

static bool drvWrite4(uint8_t reg, const int16_t m[4]) {
  uint8_t b[8];
  for (uint8_t i = 0; i < 4; i++) put16be(&b[2 * i], m[i]);
  return i2cWrite(DRV_ADDR, reg, b, 8);
}

static bool drvSides(int16_t l, int16_t r) {
  int16_t m[4];
  for (uint8_t i = 0; i < 4; i++) m[i] = (int16_t)((WHEEL_SIDE[i] ? r : l) * WHEEL_SIGN[i]);
  return drvWrite4(REG_SPEED, m);
}

static bool drvRelease(void) {
  int16_t m[4] = { 0, 0, 0, 0 };
  return drvWrite4(REG_PWM, m);
}

// 모터 설정 (config.h, Yahboom 예제와 같은 순서·간격). 기본값은 L형 520 = Yahboom 예제 MOTOR_TYPE 5
static bool drvConfigure(void) {
  uint8_t b[4];
  bool ok = true;
  b[0] = DRV_MOTOR_TYPE;     ok = i2cWrite(DRV_ADDR, REG_TYPE, b, 1) && ok;     delay(100);
  put16be(b, DRV_GEAR_RATIO); ok = i2cWrite(DRV_ADDR, REG_PHASE, b, 2) && ok;   delay(100);
  put16be(b, DRV_ENC_LINES); ok = i2cWrite(DRV_ADDR, REG_LINE, b, 2) && ok;     delay(100);
  float d = WHEEL_DIA_MM;
  memcpy(b, &d, 4);          ok = i2cWrite(DRV_ADDR, REG_WHEEL, b, 4) && ok;    delay(100);   // float, 리틀 엔디언
  put16be(b, DRV_DEADZONE);  ok = i2cWrite(DRV_ADDR, REG_DEADZONE, b, 2) && ok; delay(100);
  return ok;
}

static void readBattery(void) {
  uint8_t b[2];
  if (!i2cRead(DRV_ADDR, REG_BATT, b, 2, true)) return;
  batt_dv = (uint16_t)(((uint16_t)b[0] << 8) | b[1]);      // 0.1 V 단위
  if (batt_dv > 0 && batt_dv < LOW_BATT_DV) {
    if (batt_low_cnt < 255) batt_low_cnt++;
    if (batt_low_cnt == 3 && !batt_low) {                    // 3초 연속이면 경고 (순간 전압 강하 무시)
      batt_low = true;
      sendEvent(EV_LOW_BATT, 0, (int16_t)batt_dv, 0, 0, 0);
    }
  } else {
    batt_low_cnt = 0;
    if (batt_dv >= LOW_BATT_DV + 3) batt_low = false;
  }
}

/* ======================================================= C-06 Drivers: MPU-6050 */

static bool gyroRawDps(float *dps) {
  uint8_t b[2];
  if (!i2cRead(MPU_ADDR, 0x47, b, 2, false)) return false;    // GYRO_ZOUT
  int16_t raw = (int16_t)(((uint16_t)b[0] << 8) | b[1]);
  *dps = GYRO_Z_SIGN * raw / (GYRO_LSB_PER_DPS * GYRO_SCALE);
  return true;
}

static bool mpuInit(void) {
  Wire.beginTransmission(MPU_ADDR);
  if (Wire.endTransmission() != 0) return false;
  uint8_t v;
  v = 0x01; i2cWrite(MPU_ADDR, 0x6B, &v, 1);    // 깨우고 자이로 클록 사용
  v = 0x00; i2cWrite(MPU_ADDR, 0x19, &v, 1);    // 1 kHz
  v = 0x03; i2cWrite(MPU_ADDR, 0x1A, &v, 1);    // 저역 필터 약 42 Hz
  v = 0x08; i2cWrite(MPU_ADDR, 0x1B, &v, 1);    // +-500 deg/s
  delay(100);
  float d;
  return gyroRawDps(&d);
}

// C-F-10: 부팅 때 정지 상태 1초 평균을 영점으로 (흔들리면 최대 3번)
static bool gyroCalibrate(float *spread_out) {
  float mean = 0, spread = 99;
  for (uint8_t attempt = 0; attempt < 3; attempt++) {
    float sum = 0, mn = 1e9, mx = -1e9;
    uint8_t n = 0;
    for (uint8_t i = 0; i < 200; i++) {
      float d;
      if (gyroRawDps(&d)) { sum += d; n++; if (d < mn) mn = d; if (d > mx) mx = d; }
      delay(5);
    }
    if (n < 150) { *spread_out = 99; return false; }
    mean = sum / n;
    spread = mx - mn;
    if (spread < 2.0f) break;
  }
  gyro_bias = mean;
  *spread_out = spread;
  return spread < 2.0f;
}

/* ======================================================= C-06 Drivers: 초음파 US-100 */

static int16_t  sonar_mm[2]      = { NO_DATA_MM, NO_DATA_MM };    // 0 전방, 1 후방
static uint32_t sonar_last_ms[2] = { 0, 0 };

static bool sonarAlive(uint8_t i, uint32_t now) {
  return sonar_last_ms[i] != 0 && (now - sonar_last_ms[i]) <= SENSOR_TIMEOUT_MS;
}

static bool sonarBlocked(uint8_t i) {
  return sonar_mm[i] != NO_DATA_MM && sonar_mm[i] != NO_OBJECT_MM && sonar_mm[i] <= (int16_t)aeb_dist_mm;
}

#if SONAR_UART
// 설계서 방식: 0x55를 보내면 거리(mm)를 2바이트(상위, 하위)로 돌려준다. 9600 bps.
HardwareSerial *const SONAR_PORT[2] = { &Serial2, &Serial3 };
static bool     su_wait[2] = { false, false };
static uint32_t su_t_req[2] = { 0, 0 };
static uint32_t su_next[2] = { 0, 0 };

static void sonarInit(void) {
  Serial2.begin(9600);
  Serial3.begin(9600);
}
#else
// 펄스 모드: Trig에 10 us 펄스, Echo가 HIGH인 시간 = 소리가 왕복한 시간
const uint8_t TRIG_PIN[2] = { 4, 5 };
const uint8_t ECHO_PIN[2] = { 2, 3 };       // 외부 인터럽트 핀 (INT4, INT5)
volatile uint32_t echo_rise_us[2], echo_end_us[2], echo_width_us[2];
volatile bool     echo_done[2];
static uint8_t  sonar_next = 0;
static uint32_t sonar_trig_ms = 0;

static void echoEdge(uint8_t i) {
  uint32_t t = micros();
  if (digitalRead(ECHO_PIN[i])) {
    echo_rise_us[i] = t;
  } else {
    echo_width_us[i] = t - echo_rise_us[i];
    echo_end_us[i] = t;
    echo_done[i] = true;
  }
}
static void echoIsrFront(void) { echoEdge(0); }
static void echoIsrRear(void)  { echoEdge(1); }

static void sonarInit(void) {
  for (uint8_t i = 0; i < 2; i++) {
    pinMode(TRIG_PIN[i], OUTPUT);
    digitalWrite(TRIG_PIN[i], LOW);
    // 풀업: Echo 선이 빠지면 핀이 떠서 전원 잡음을 '1.4 m 앞이 비었음' 같은 가짜 거리로 읽는다 (AEB가 눈을 감음).
    // 풀업이면 HIGH로 고정되어 발사하지 않고(Echo가 LOW일 때만 쏨) 값이 끊겨 300 ms 뒤 SENSOR로 멈춘다.
    pinMode(ECHO_PIN[i], INPUT_PULLUP);
  }
  attachInterrupt(digitalPinToInterrupt(ECHO_PIN[0]), echoIsrFront, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ECHO_PIN[1]), echoIsrRear,  CHANGE);
}
#endif

/* ======================================================= C-05 StateEstimator */

// C-F-01: 엔코더. I2C를 한 번에 오래 잡지 않도록 5 ms마다 두 바퀴씩 읽는다 (바퀴마다 10 ms 주기)
static void readEncoderPair(uint8_t first) {
  for (uint8_t ch = first; ch < first + 2; ch++) {
    uint8_t b[2];
    if (!i2cRead(DRV_ADDR, REG_ENC_LOW(ch), b, 2, true)) continue;
    uint32_t t = micros();
    float dt = (t - enc_t[ch]) * 1.0e-6f;
    if (enc_t[ch] != 0) { uint16_t g = sat16u(t - enc_t[ch]); if (g > st_enc_gap_max) st_enc_gap_max = g; }
    enc_t[ch] = t;
    if (dt <= 0.0f || dt > 0.2f) dt = TICK_MS / 1000.0f;
    uint16_t now = (uint16_t)(((uint16_t)b[0] << 8) | b[1]);
    int16_t d = (int16_t)(now - enc_prev[ch]);           // 16비트 넘침도 자동 처리
    enc_prev[ch] = now;
    if (mode == MODE_TEST) test_counts[ch] += d;
    float d_mm = d * WHEEL_SIGN[ch] * MM_PER_COUNT;
    enc_pend[ch] += d_mm;
    wheel_v[ch] = 0.5f * wheel_v[ch] + 0.5f * (d_mm / dt);
    enc_ok_cnt++;
  }
}

// 제어 주기(10 ms)마다: 바퀴 -> 좌/우 -> 차 선속도, 누적·명령 기준 거리, 위치. 돌려주는 값 = 지난 10 ms 동안 읽은 바퀴 수
static uint8_t updateOdometry(void) {
  float side_d[2] = { 0, 0 }, side_v[2] = { 0, 0 };
  uint8_t side_n[2] = { 0, 0 };
  for (uint8_t ch = 0; ch < 4; ch++) {
    uint8_t s = WHEEL_SIDE[ch];
    side_d[s] += enc_pend[ch]; side_v[s] += wheel_v[ch]; side_n[s]++;
    enc_pend[ch] = 0;
  }
  float dL = side_d[0] / side_n[0], dR = side_d[1] / side_n[1];
  v_left = side_v[0] / side_n[0];
  v_right = side_v[1] / side_n[1];
  float dC = 0.5f * (dL + dR);
  v_center = 0.5f * (v_left + v_right);
  dist_mm += dC;
  odo_mm  += fabs(dC);
  pos_x   += dC * cosf(yaw_deg * DEG2RAD);
  pos_y   += dC * sinf(yaw_deg * DEG2RAD);
  uint8_t ok = enc_ok_cnt;
  enc_ok_cnt = 0;
  return ok;
}

// C-F-02: 자이로 -> 각속도, 회전각 (5 ms마다). 바퀴가 멈춰 있으면 yaw 고정, 영점을 천천히 따라감 (C-F-10)
static bool readGyro(bool frozen) {
  float raw;
  if (!gyroRawDps(&raw)) return false;
  uint32_t t = micros();
  float dt = (t - gyro_last_us) * 1.0e-6f;
  if (gyro_last_us != 0) { uint16_t g = sat16u(t - gyro_last_us); if (g > st_gyro_gap_max) st_gyro_gap_max = g; }
  gyro_last_us = t;
  if (dt <= 0.0f || dt > 0.1f) dt = GYRO_US / 1.0e6f;
  gyro_raw = raw;
  rate_dps = raw - gyro_bias;
  if (frozen) {
    if (fabs(rate_dps) < 2.0f) gyro_bias += 0.002f * rate_dps;
  } else {
    yaw_deg += rate_dps * dt;
  }
  return true;
}

/* ======================================================= C-02 SafetyMonitor: 출력 게이트 */

// 모든 바퀴 출력은 이 함수로만 나간다. E-STOP이면 0, 속도는 V_LIMIT로 제한 (C-NF-02)
static bool gateWrite(float l, float r, bool force) {
  if (estop && drv_released) {                          // 속도 제어를 믿을 수 없음: 속도 0 대신 PWM 0을 계속 보냄
    out_valid = false;
    if (!force && out_refresh < 10) { out_refresh++; return true; }
    out_refresh = 0;
    return drvRelease();
  }
  if (estop) { l = 0; r = 0; }
  if (l >  V_LIMIT) l =  V_LIMIT;
  if (l < -V_LIMIT) l = -V_LIMIT;
  if (r >  V_LIMIT) r =  V_LIMIT;
  if (r < -V_LIMIT) r = -V_LIMIT;
  int16_t il = toI16(l), ir = toI16(r);
  if (!force && out_valid && il == out_l && ir == out_r && out_refresh < 10) { out_refresh++; return true; }
  bool ok = drvSides(il, ir);
  out_refresh = 0;
  if (ok) { out_l = il; out_r = ir; out_valid = true; }
  else    { out_valid = false; }
  return ok;
}

static bool gateRaw(const int16_t m[4]) {               // 점검 모드 전용 (채널 하나씩)
  out_valid = false;
  if (estop) { int16_t z[4] = { 0, 0, 0, 0 }; return drvWrite4(REG_SPEED, z); }
  return drvWrite4(REG_SPEED, m);
}

static void stopNow(void) {
  req_l = req_r = 0;
  if (!gateWrite(0, 0, true)) gateWrite(0, 0, true);    // 실패하면 한 번 더
  stop_write_us = micros();
}

/* ======================================================= C-03 MotionController: 결과 통보 */

// C-F-06: 처리 결과 통보
static void sendDone(const Cmd *c, uint8_t result, uint8_t why, uint32_t now) {
  if (c->type == 0) return;                              // 데드맨 제동 (수동 주행 중): 명령이 없으니 DONE도 없음
  bool started = (c->phase != PH_PRE);
  int32_t target = 0, actual = 0;
  int16_t heading = 0x7FFF;
  uint16_t vmax = 0;
  if (c->type == MSG_CMD_MOVE) {
    target = r32(c->target);
    actual = started ? r32(dist_mm - c->base) : 0;
    if (imu_ok && started) heading = sat16((yaw_deg - c->yaw0) * 10.0f);
    vmax = (uint16_t)sat16(c->vmax_seen);
  } else if (c->type == MSG_CMD_ROTATE) {
    target = r32(c->target * 10.0f);
    actual = started ? r32((yaw_deg - c->base) * 10.0f) : 0;
    vmax = (uint16_t)sat16(c->vmax_seen * 10.0f);
  } else {                                               // BRAKE
    actual = r32(fabs(dist_mm - c->base));
    vmax = (uint16_t)sat16(c->vmax_seen);
  }
  Pack pk;
  pk.u16(c->seq); pk.u8(c->type); pk.u8(result); pk.u8(why);
  pk.i32(target); pk.i32(actual); pk.i16(heading); pk.u16(vmax); pk.u32(now - c->t_start_ms);
  sendPack(MSG_CMD_DONE, pk);
}

static void finishCmd(uint8_t result, uint8_t why, uint32_t now) {
  sendDone(&cur, result, why, now);
  mode = MODE_IDLE;
  req_l = req_r = 0;
}

/* ======================================================= C-02 SafetyMonitor: E-STOP 래치 */

static void tripEstop(uint8_t why, uint32_t now) {
  if (estop) return;
  estop = true;
  estop_why = why;
  stopNow();                                     // 무엇보다 먼저 출력 0
  estop_t_ms = now;
  estop_d0 = dist_mm;
  estop_v0 = v_center;
  estop_side0 = fmaxf(fabs(v_left), fabs(v_right));
  estop_stop_reported = false;
  uint8_t prev = mode;
  if (prev == MODE_MOVE || prev == MODE_ROTATE || prev == MODE_BRAKE) finishCmd(RES_ABORT, why, now);
  if (prev == MODE_TEST) LOGF("TEST 중단");
  if (prev == MODE_CAL) cal_prev_mode = MODE_ESTOP;
  else mode = MODE_ESTOP;
  sendEvent(EV_ESTOP, why, 0, 0, 0, 0);
}

// E-STOP 해제 (CLEAR_ESTOP, 또는 AEB 뒤 새 움직임 명령)
static void clearEstop(void) {
  estop = false;
  estop_why = RSN_NONE;
  drv_released = false;
  out_valid = false;                           // 다음 출력은 속도 명령으로 다시 씀
  if (mode == MODE_ESTOP) mode = MODE_IDLE;
  if (mode == MODE_CAL) cal_prev_mode = MODE_IDLE;
}

// AEB로 선 것뿐이면 새 MOVE·ROTATE가 해제를 겸한다 (장애물 쪽 MOVE는 명령 검사에서 OBSTACLE로 거부).
// AEB 뒤 바퀴가 줄지 않아 모터 전원을 끊었으면(설정 오류) clear_estop이 있어야 한다
static bool estopIsAebOnly(void) {
  return estop && estop_why == RSN_AEB && !drv_released;
}

/* ======================================================= C-02 SafetyMonitor: AEB-L0 */

static int8_t motionDir(void) {
  if (mode == MODE_MOVE && cur.phase == PH_RUN) return cur.dir;
  if (v_center >  30.0f) return 1;
  if (v_center < -30.0f) return -1;
  return 0;
}

// 진행 방향 초음파가 AEB 거리 이내로 연속 측정되면 판단을 거치지 않고 즉시 정지
static void aebCheck(uint8_t i, uint32_t end_us, uint32_t now) {
  int8_t dir = motionDir();
  bool facing = (i == 0 && dir > 0) || (i == 1 && dir < 0);
  // 새 명령이 앞 움직임이 멈추길 기다리는 중(PH_PRE)이면 이미 정지 명령이 나가 있다. 여기서 AEB를 또 걸면
  // 장애물에서 물러나거나 돌아서려는 명령(예: AEB 직후 후진·회전)이 취소된다 (1.5, 1.6).
  // 반대 방향 MOVE는 출발 전에 새 진행 방향 초음파를 따로 확인하고, ROTATE는 원래 초음파를 보지 않는다.
  bool leaving = (cur.phase == PH_PRE && dir != 0 &&
                  ((mode == MODE_MOVE && dir != cur.dir) || mode == MODE_ROTATE));
  if (!facing || estop || leaving) { aeb_cnt[i] = 0; return; }
  if (sonarBlocked(i)) {
    if (aeb_cnt[i] == 0) aeb_first_us = end_us;
    aeb_cnt[i]++;
  } else {
    aeb_cnt[i] = 0;
  }
  if (aeb_cnt[i] >= AEB_CONFIRM) {
    float v = v_center;
    int16_t d = sonar_mm[i];
    tripEstop(RSN_AEB, now);
    sendEvent(EV_AEB, i, d, sat16(v), sat16((stop_write_us - aeb_first_us) / 100.0f), sat16u(stop_write_us - end_us));
    aeb_cnt[i] = 0;
  }
}

// 측정값 하나를 저장하고 AEB 판정
static void sonarStore(uint8_t i, int16_t mm, uint32_t end_us, uint32_t now) {
  sonar_mm[i] = mm;
  sonar_last_ms[i] = now;
  aebCheck(i, end_us, now);
}

static void sonarService(uint32_t now) {
#if SONAR_UART
  for (uint8_t i = 0; i < 2; i++) {
    HardwareSerial *p = SONAR_PORT[i];
    if (su_wait[i]) {
      if (p->available() >= 2) {
        uint8_t hi = (uint8_t)p->read(), lo = (uint8_t)p->read();
        uint16_t mm = (uint16_t)((hi << 8) | lo);
        int16_t v;
        if (mm == 0 || mm > 4500) v = NO_OBJECT_MM;      // 범위 밖
        else if (mm < 20)         v = 20;                // 2 cm 미만: 아주 가까움
        else                      v = (int16_t)mm;
        su_wait[i] = false;
        su_next[i] = now + US_UART_GAP_MS;
        sonarStore(i, v, micros(), now);
      } else if (now - su_t_req[i] >= US_UART_WAIT_MS) {  // 응답 없음: 다시 요청 (오래가면 센서 고장)
        su_wait[i] = false;
        su_next[i] = now;
      }
    }
    if (!su_wait[i] && (int32_t)(now - su_next[i]) >= 0) {
      while (p->available()) p->read();
      p->write((uint8_t)0x55);
      su_wait[i] = true;
      su_t_req[i] = now;
    }
  }
#else
  for (uint8_t i = 0; i < 2; i++) {
    if (!echo_done[i]) continue;
    noInterrupts();
    uint32_t w = echo_width_us[i];
    uint32_t e = echo_end_us[i];
    echo_done[i] = false;
    interrupts();
    int16_t v;
    if (w < 116UL)         v = 20;                         // 2 cm 미만: 아주 가까움
    else if (w <= 26000UL) v = (int16_t)(w * 0.1715f);     // 소리 343 m/s 왕복 -> 1 us당 0.1715 mm
    else                   v = NO_OBJECT_MM;               // 4.5 m 넘음
    sonarStore(i, v, e, now);
  }
  if (now - sonar_trig_ms >= US_PERIOD_MS) {
    int8_t dir = motionDir();                              // 진행 방향 센서를 우선
    if (dir == 0 && mode == MODE_MOVE && cur.phase == PH_PRE) dir = cur.dir;   // 멈추는 중이면 곧 갈 방향을 먼저
    uint8_t i = (dir > 0) ? 0 : (dir < 0) ? 1 : sonar_next;
    if (!digitalRead(ECHO_PIN[i])) {
      digitalWrite(TRIG_PIN[i], HIGH);
      delayMicroseconds(10);
      digitalWrite(TRIG_PIN[i], LOW);
    }
    sonar_next = i ^ 1;
    sonar_trig_ms = now;
  }
#endif
}

/* ======================================================= C-03 MotionController */

static void setLimit(uint32_t now) {
  float t;
  if (cur.type == MSG_CMD_MOVE) t = fabs(cur.target) / cur.rate + cur.rate / A_MOVE;
  else                          t = fabs(cur.target) / cur.rate + cur.rate / ALPHA_ROT;
  cur.t_limit_ms = now + (uint32_t)(t * 1000.0f) + 3000UL;
}

static void beginRun(uint32_t now) {
  cur.phase = PH_RUN;
  cur.t_phase_ms = now;
  cur.ref = 0;
  cur.rot_i = 0;
  if (cur.type == MSG_CMD_MOVE) { cur.base = dist_mm; cur.yaw0 = yaw_deg; }
  else                          { cur.base = yaw_deg; cur.goal = yaw_deg + cur.target; cur.seg0 = yaw_deg; cur.fixes = 0; }
  cmd_d0 = dist_mm;
  setLimit(now);
}

// ROTATE: 멈춘 뒤 덜 돈 양이 크면 같은 방향으로 천천히 마저 돈다 (C-NF-05).
// 지나친 경우는 되돌리지 않고 오차로 남긴다 (멈춘 뒤 반대로 잠깐 도는 모습 방지, rc_demo와 같음)
static bool rotateFix(uint32_t now) {
  if (cur.type != MSG_CMD_ROTATE || !imu_ok || cur.fixes >= ROT_FIX_MAX) return false;
  float err = cur.dir * (cur.goal - yaw_deg);       // + 덜 돎, - 지나침
  if (err <= ROT_FIX_DEG) return false;             // 덜 돈 경우만
  cur.fixes++;                                      // cur.dir는 그대로 (같은 방향)
  cur.phase = PH_RUN;
  cur.t_phase_ms = now;
  cur.ref = 0;
  cur.rot_i = 0;
  cur.seg0 = yaw_deg;
  cur.t_limit_ms = now + 3000UL;
  return true;
}

// 목표에 닿았다: 정지 명령을 내고, 그 순간 위치·속도를 적어 둔다 (멈출 때까지 더 간 양을 재기 위해)
static void enterPost(uint32_t now) {
  bool mv = (cur.type == MSG_CMD_MOVE);
  cur.phase = PH_POST;
  cur.t_phase_ms = now;
  req_l = req_r = 0;
  cur.stop_meas = mv ? dist_mm : yaw_deg;
  cur.stop_v = cur.dir * (mv ? v_center : rate_dps);
}

// 멈춘 뒤: 정지 명령 뒤 실제로 더 간 양 / 그때 속도 = 바퀴가 서는 데 걸리는 시간. 다음 정지 시점에 쓴다.
// 한 번 튄 값에 흔들리지 않게 섞고 0~0.5 s로 묶는다.
static void learnLag(void) {
  bool mv = (cur.type == MSG_CMD_MOVE);
  if (!mv && cur.type != MSG_CMD_ROTATE) return;
  if (!mv && !imu_ok) return;
  if (cur.stop_v < 30.0f) return;   // 12-03: 회전도 30 deg/s 미만이면 학습 안 함 (작은 보정 회전이 학습값을 끌어내림)
  float est = cur.dir * ((mv ? dist_mm : yaw_deg) - cur.stop_meas) / cur.stop_v;
  if (est < 0.0f) est = 0.0f;
  if (est > 0.5f) est = 0.5f;
  float &lag = mv ? move_lag_s : rot_lag_s;
  lag = 0.3f * lag + 0.7f * est;
}

// 매 주기 (10 ms) 목표와 비교해 좌/우 바퀴 속도 요청값을 만든다
static void motionUpdate(uint32_t now, float dt) {
  uint32_t still_for = still_now ? now - still_since : 0;

  if (mode == MODE_MANUAL) {                         // 수동 주행: 마지막 CMD_DRIVE 값 그대로
    if (now - drive_last_ms > MANUAL_TIMEOUT_MS) {   // C-F-18 데드맨: 입력이 끊기면 기존 제동 경로로 서고 IDLE로
      if (drv_l != 0 || drv_r != 0) LOGF("DRIVE %lu ms 끊김: 정지", (unsigned long)(now - drive_last_ms));
      drv_l = drv_r = 0;
      memset(&cur, 0, sizeof(cur));                  // 명령 없는 제동 (type 0: DONE 없음)
      cur.phase = PH_POST;
      cur.t_start_ms = cur.t_phase_ms = now;
      cur.base = dist_mm;
      mode = MODE_BRAKE;
      stopNow();
      return;
    }
    req_l = drv_l; req_r = drv_r;
    return;
  }
  if (mode == MODE_BRAKE) {
    req_l = req_r = 0;
    if (still_for >= SETTLE_MS || now - cur.t_phase_ms >= SETTLE_MAX_MS) finishCmd(RES_OK, RSN_NONE, now);
    return;
  }
  if (mode != MODE_MOVE && mode != MODE_ROTATE) { req_l = req_r = 0; return; }

  if (cur.phase == PH_PRE) {                        // 이전 동작이 멈추길 기다림
    req_l = req_r = 0;
    bool timeout = now - cur.t_phase_ms >= PRE_MAX_MS;
    if (mode == MODE_MOVE) {
      // 출발 직전에 진행 방향 초음파를 다시 확인 (방향을 바꾸는 MOVE는 받을 때 이쪽 센서가 쉬고 있었음)
      uint8_t s = (cur.dir > 0) ? 0 : 1;
      bool fresh = sonarAlive(s, now) && sonar_last_ms[s] > cur.t_phase_ms;
      if ((still_for >= 50 && fresh) || timeout) {
        if (!sonarAlive(s, now)) { finishCmd(RES_FAIL, RSN_SENSOR, now); return; }
        if (sonarBlocked(s))     { finishCmd(RES_FAIL, RSN_OBSTACLE, now); return; }
        beginRun(now);
      }
      return;
    }
    if (still_for >= 50 || timeout) beginRun(now);
    return;
  }
  if (cur.phase == PH_POST) {                       // 정지 후 완료 판정
    req_l = req_r = 0;
    if (still_for >= SETTLE_MS || now - cur.t_phase_ms >= SETTLE_MAX_MS) {
      // 1.5초가 지나도 안 섰거나 마저 돈 구간(느린 일정 속도)이면 배우지 않음
      if (still_for >= SETTLE_MS && cur.fixes == 0) learnLag();
      if (!rotateFix(now)) finishCmd(RES_OK, RSN_NONE, now);
    }
    return;
  }
  if ((int32_t)(now - cur.t_limit_ms) >= 0) { finishCmd(RES_FAIL, RSN_TIMEOUT, now); return; }

  if (mode == MODE_MOVE) {
    // C-F-03: 사다리꼴 속도 프로파일, 남은 거리에 맞춰 감속 (C-NF-04)
    float moved  = cur.dir * (dist_mm - cur.base);
    float remain = fabs(cur.target) - moved;
    if (fabs(v_center) > cur.vmax_seen) cur.vmax_seen = fabs(v_center);
    float coast = fabs(v_center) * move_lag_s;       // 정지 명령 뒤 더 갈 거리
    if (remain <= ((coast > MOVE_TOL_MM) ? coast : MOVE_TOL_MM)) { enterPost(now); return; }
    float v = cur.ref + A_MOVE * dt;
    if (v > cur.rate) v = cur.rate;
    float vcap = sqrtf(2.0f * D_MOVE * remain);
    if (v > vcap) v = vcap;
    if (v < V_MIN) v = V_MIN;
    cur.ref = v;
    // C-NF-06: 왼쪽으로 틀어지면(yaw 증가) 왼쪽 바퀴를 빠르게
    float corr = 0;
    if (imu_ok) {
      corr = K_HEADING * (cur.yaw0 - yaw_deg);
      float lim = (HEAD_CORR_MAX < v) ? HEAD_CORR_MAX : v;
      if (corr >  lim) corr =  lim;
      if (corr < -lim) corr = -lim;
    }
    req_l = cur.dir * v - corr;
    req_r = cur.dir * v + corr;
  } else {
    // C-F-04: 좌우 바퀴를 반대로 (차동조향), 자이로 회전각으로 판정 (C-NF-05)
    bool fixing = (cur.fixes > 0);                    // 덜 돈 만큼 마저 도는 구간
    float remain = cur.dir * (cur.goal - yaw_deg);    // 남은 각도 (마저 돌기도 같은 방향)
    float w_meas = cur.dir * rate_dps;
    if (w_meas > cur.vmax_seen) cur.vmax_seen = w_meas;
    float lag = w_meas * rot_lag_s + (fixing ? 0.0f : ROT_EARLY_DEG);   // 본 회전은 조금 일찍 (지나친 건 되돌리지 않으므로)
    if (remain <= ((lag > ROT_TOL_DEG) ? lag : ROT_TOL_DEG)) { enterPost(now); return; }
    float w;
    if (fixing) {
      w = ROT_FIX_DPS;                                // 낮은 일정 속도로 천천히
    } else {
      w = cur.ref + ALPHA_ROT * dt;
      if (w > cur.rate) w = cur.rate;                 // C-NF-03
      float wcap = sqrtf(2.0f * ALPHA_ROT * remain);
      if (w > wcap) w = wcap;
      if (w < W_MIN) w = W_MIN;
    }
    cur.ref = w;
    cur.rot_i += ROT_KI * (w - w_meas) * dt;
    if (cur.rot_i >  W_LIMIT) cur.rot_i =  W_LIMIT;
    if (cur.rot_i < -W_LIMIT) cur.rot_i = -W_LIMIT;     // 미끄럼이 ROT_KFF보다 작을 때 과회전을 깎을 수 있게 (C-NF-03)
    float kp = fixing ? 0.0f : ROT_KP;                  // 서 있는 차에 비례항 킥을 주지 않음 (튀어 나가던 문제)
    float wcmd = ROT_KFF * w + kp * (w - w_meas) + cur.rot_i;
    if (wcmd < 0) wcmd = 0;
    float s = wcmd * DEG2RAD * (TRACK_MM * 0.5f);
    if (s > ROT_WHEEL_MAX) s = ROT_WHEEL_MAX;
    req_l = -cur.dir * s;
    req_r =  cur.dir * s;
  }
}

// C-F-08: 실행 중 새 명령 처리
//  - 같은 방향 MOVE -> 멈추지 않고 새 거리로 이어감 (속도·기준 헤딩 유지)
//  - 그 밖의 MOVE/ROTATE -> 이전 명령 ABORT(PREEMPT), 정지 뒤 새 명령 시작
//  - BRAKE -> 이전 명령 ABORT(BRAKE), 즉시 정지
//  출력을 먼저 바꾸고 (C-NF-01) 그다음 이전 명령의 결과를 보낸다.
static void startMotion(uint8_t type, uint16_t seq, float target, float rate, uint32_t now) {
  bool had_old = (mode == MODE_MOVE || mode == MODE_ROTATE || mode == MODE_BRAKE);
  Cmd old = cur;
  int8_t dir = (target >= 0) ? 1 : -1;
  bool carry = had_old && type == MSG_CMD_MOVE && mode == MODE_MOVE && cur.phase == PH_RUN && cur.dir == dir;

  memset(&cur, 0, sizeof(cur));
  cur.seq = seq; cur.type = type; cur.target = target; cur.rate = rate; cur.dir = dir;
  cur.t_start_ms = now;

  if (type == MSG_CMD_BRAKE) {
    mode = MODE_BRAKE;
    cur.phase = PH_POST;
    cur.t_phase_ms = now;
    cur.base = dist_mm;
    cur.vmax_seen = fabs(v_center);
    stopNow();
  } else {
    mode = (type == MSG_CMD_MOVE) ? MODE_MOVE : MODE_ROTATE;
    if (carry) {
      cur.phase = PH_RUN;
      cur.t_phase_ms = now;
      cur.ref = old.ref;
      cur.yaw0 = old.yaw0;
      cur.base = dist_mm;
      cur.vmax_seen = old.vmax_seen;
      cmd_d0 = dist_mm;
      setLimit(now);
      motionUpdate(now, 0);
      gateWrite(req_l, req_r, true);
    } else if (had_old || motionDir() != 0) {       // 아직 움직이는 중 (이전 명령, 또는 E-STOP 해제 직후 미끄러짐)
      cur.phase = PH_PRE;
      cur.t_phase_ms = now;
      req_l = req_r = 0;
      gateWrite(0, 0, true);
    } else {
      beginRun(now);
      motionUpdate(now, TICK_MS / 1000.0f);
      gateWrite(req_l, req_r, true);
    }
  }
  reflect_us = micros();
  if (had_old) {
    if (old.phase == PH_POST && old.type != MSG_CMD_BRAKE) sendDone(&old, RES_OK, RSN_NONE, now);   // 이미 목표 도달
    else sendDone(&old, RES_ABORT, (type == MSG_CMD_BRAKE) ? RSN_BRAKE : RSN_PREEMPT, now);
  }
}

/* ======================================================= 점검 모드 (CMD_TEST) */

static void testUpdate(uint32_t now) {
  if (test_kind == 1) {                              // 바퀴 방향: M1~M4를 하나씩 +150 mm/s로 1초
    if (!test_running && now - test_phase_ms >= 500UL) {
      if (test_ch >= 4) {
        int16_t z[4] = { 0, 0, 0, 0 };
        gateRaw(z);
        mode = MODE_IDLE;
        LOGF("바퀴 점검 끝. 뒤로 돈 채널은 WHEEL_SIGN -1");
        return;
      }
      test_counts[test_ch] = 0;
      test_running = true;
      test_phase_ms = now;
      LOGF("M%d 회전 중 (+150 mm/s)", test_ch + 1);
    } else if (test_running && fabs(wheel_v[test_ch]) > 450.0f) {     // 150 mm/s를 줬는데 3배 넘게 돎: 드라이버 PID가 거꾸로
      int v = (int)wheel_v[test_ch];
      test_running = false;
      tripEstop(RSN_DIRECTION, now);                 // 설정 오류로 E-STOP (clear_estop 전까지 출력 막음)
      drv_released = true;                           // 속도 0 명령도 폭주하므로 모터 전원을 끊은 채로 둠
      gateWrite(0, 0, true);
      LOGF("M%d 폭주 %d mm/s: 모터 끔. DRV_MOTOR_TYPE 확인", test_ch + 1, v);
      return;
    } else if (test_running && now - test_phase_ms >= 1000UL) {
      LOGF("M%d 엔코더 %ld (정상 +%ld 안팎)", test_ch + 1, test_counts[test_ch], (long)(150.0f / MM_PER_COUNT));
      test_running = false;
      test_phase_ms = now;
      test_ch++;
    }
    int16_t m[4] = { 0, 0, 0, 0 };
    if (test_running && test_ch < 4) m[test_ch] = 150;
    gateRaw(m);
  } else {                                           // 엔코더: 모터를 풀고 카운트만
    drvRelease();
    out_valid = false;
    if (now - test_phase_ms >= 500UL) {
      test_phase_ms = now;
      LOGF("ENC M1 %ld M2 %ld M3 %ld M4 %ld", test_counts[0], test_counts[1], test_counts[2], test_counts[3]);
    }
  }
}

static void stopTest(void) {
  int16_t z[4] = { 0, 0, 0, 0 };
  gateRaw(z);
  mode = MODE_IDLE;
}

/* ======================================================= C-01 CommHandler: 보고 */

// C-F-09: 상태 주기 보고
static void sendTelemetry(uint32_t now) {
  uint8_t flags = 0;
  if (imu_ok)                flags |= FL_IMU_OK;
  if (link_up)               flags |= FL_LINK_UP;
  if (sonarAlive(0, now))    flags |= FL_FRONT_ALIVE;
  if (sonarAlive(1, now))    flags |= FL_REAR_ALIVE;
  if (estop)                 flags |= FL_ESTOP;
  if (driver_ok)             flags |= FL_DRIVER_OK;
  if (batt_low)              flags |= FL_LOW_BATT;
  if (SONAR_UART)            flags |= FL_SONAR_UART;
  Pack pk;
  pk.u32(now); pk.u8(mode); pk.u8(flags); pk.u16(cur.seq);
  pk.i16(sat16(v_center)); pk.i16(sat16(v_left)); pk.i16(sat16(v_right));
  pk.i32(r32(dist_mm - cmd_d0)); pk.i32(r32(odo_mm));
  pk.i32(r32(pos_x)); pk.i32(r32(pos_y));
  pk.i32(r32(yaw_deg * 100.0f)); pk.i16(sat16(rate_dps * 10.0f));
  pk.i16(sonar_mm[0]); pk.i16(sonar_mm[1]); pk.u16(batt_dv);
  sendPack(MSG_TELEMETRY, pk);
}

// 보낼 차례가 된 TELEMETRY를 송신 버퍼에 자리가 있을 때 보낸다 (기다리느라 loop를 막지 않음).
// DONE·EVENT 직후라 버퍼가 차 있으면 몇 ms 늦게 나가고, 다음 차례까지 못 보냈을 때만 빠진 것으로 센다.
#define TEL_FRAME_BYTES (42 + FRAME_OVERHEAD)
static void serviceTelemetry(uint32_t now) {
  if (tel_due && Serial.availableForWrite() >= TEL_FRAME_BYTES) {
    tel_due = false;
    sendTelemetry(now);
  }
}

static void sendStatus(void) {
  Pack pk;
  pk.u16(st_tick_max); pk.u16(st_reflect_max); pk.u16(st_gyro_gap_max); pk.u16(st_enc_gap_max);
  pk.u16(st_i2c_fail); pk.u16(st_crc_err); pk.u16(st_tel_skip); pk.u16(st_rx_frames);
  pk.i16(sat16(gyro_bias * 1000.0f)); pk.u8(mode); pk.u8(estop_why);
  pk.u16((uint16_t)(rot_lag_s * 1000.0f + 0.5f));
  sendPack(MSG_STATUS, pk);
  st_tick_max = st_reflect_max = st_gyro_gap_max = st_enc_gap_max = 0;
  st_tel_skip = 0;
}

static void sendBoot(bool cal_ok) {
  Pack pk;
  pk.u8(FW_MAJOR); pk.u8(FW_MINOR); pk.u8(driver_ok ? 1 : 0);
  pk.u8(imu_present ? (cal_ok ? 1 : 2) : 0);
  pk.i16(sat16(gyro_bias * 1000.0f)); pk.u16(hb_timeout_ms); pk.u16(aeb_dist_mm); pk.u16(tel_ms);
  pk.u8(reset_cause); pk.u8(SONAR_UART);
  sendPack(MSG_BOOT, pk);
}

/* ======================================================= 수동 주행 (CMD_DRIVE, C-F-17) */

// 50 ms마다 오는 명령이라 무시한 이유는 1초에 한 번만 알린다
static void driveNote(uint8_t why, uint32_t now) {
  if (drive_note_ms != 0 && now - drive_note_ms < 1000UL) return;
  drive_note_ms = now;
  switch (why) {
    case 1:  LOGF("DRIVE 무시: 다른 명령 실행 중 (IDLE·MANUAL에서만 받음)"); break;
    case 2:  LOGF("DRIVE 무시: 비상 정지 중 (clear_estop 필요)"); break;
    case 3:  LOGF("DRIVE 무시: 모터 드라이버 통신 실패"); break;
    default: LOGF("DRIVE 막음: 그쪽 초음파가 막혔거나 응답 없음"); break;
  }
}

// ACK·재전송 없이 받는 대로 바로 바퀴에 반영한다 (HEARTBEAT처럼). 마지막 값은 데드맨 시간까지만 유효
static void handleDrive(uint16_t seq, const uint8_t *p, uint8_t len, uint32_t now) {
  if (len != 4) { sendAck(seq, MSG_CMD_DRIVE, ACK_BAD_LEN, 0); return; }   // 형식 오류만 응답 (패치 문서 2)
  if (estop)                                      { driveNote(2, now); return; }
  if (!(mode == MODE_IDLE || mode == MODE_MANUAL)) { driveNote(1, now); return; }   // 실행·제동·점검·보정 중 무시
  if (!driver_ok)                                 { driveNote(3, now); return; }
  float l = rd16(p), r = rd16(p + 2);
  if (l >  MANUAL_V_MAX) l =  MANUAL_V_MAX;          // C-NF-07
  if (l < -MANUAL_V_MAX) l = -MANUAL_V_MAX;
  if (r >  MANUAL_V_MAX) r =  MANUAL_V_MAX;
  if (r < -MANUAL_V_MAX) r = -MANUAL_V_MAX;
  float vc = 0.5f * (l + r), vd = 0.5f * (r - l);   // 직진 성분, 제자리 회전 성분
  if (vd >  MANUAL_TURN_MAX) vd =  MANUAL_TURN_MAX;  // C-NF-03
  if (vd < -MANUAL_TURN_MAX) vd = -MANUAL_TURN_MAX;
  l = vc - vd; r = vc + vd;
  // AEB-L0: 막혔거나 응답 없는 쪽으로 가는 입력은 0 (판단의 AEB-L1과 이중). 반대쪽·제자리 회전은 그대로
  bool blocked = (vc >  0.5f && (!sonarAlive(0, now) || sonarBlocked(0))) ||
                 (vc < -0.5f && (!sonarAlive(1, now) || sonarBlocked(1)));
  if (blocked) { l = r = 0; driveNote(4, now); }
  if (mode != MODE_MANUAL) { mode = MODE_MANUAL; cmd_d0 = dist_mm; }
  drv_l = l; drv_r = r;
  drive_last_ms = now;
  req_l = l; req_r = r;
  gateWrite(req_l, req_r, false);                    // 다음 제어 주기를 기다리지 않고 바로 (C-NF-01)
}

/* ======================================================= C-01 CommHandler: 수신 */

static void handleFrame(uint8_t type, uint16_t seq, const uint8_t *p, uint8_t len, uint32_t t_rx, uint32_t now) {
  st_rx_frames++;
  last_rx_ms = now;
  if (!link_up) { link_up = true; sendEvent(EV_LINK_UP, 0, 0, 0, 0, 0); }
  if (type == MSG_HEARTBEAT) return;
  if (type == MSG_CMD_DRIVE) { handleDrive(seq, p, len, now); return; }   // ACK·중복 확인 없음 (50 ms마다 새 값)

  // 재전송: 최근에 ACK한 SEQ·명령이 다시 오면 실행하지 않고 같은 ACK만 다시 보냄
  for (uint8_t i = 0; i < ACK_HIST; i++) {
    const AckRec &r = ack_hist[i];
    if (r.used && r.seq == seq && r.type == type && now - r.ms < DUP_WINDOW_MS) {
      Pack pk;
      pk.u16(seq); pk.u8(type); pk.u8(r.code); pk.u16(r.lat);
      sendPack(MSG_CMD_ACK, pk);
      return;
    }
  }
  // 순서: 더 새 움직임 명령을 이미 받았는데 그보다 오래된 SEQ가 늦게 오면 (앞서 잃어버린 프레임의 재전송) 실행하지 않음
  if (type == MSG_CMD_MOVE || type == MSG_CMD_ROTATE || type == MSG_CMD_BRAKE || type == MSG_CMD_TEST) {
    if (mseq_valid && now - mseq_ms < DUP_WINDOW_MS && (int16_t)(seq - mseq) < 0) { sendAck(seq, type, ACK_STALE, 0); return; }
    mseq_valid = true; mseq = seq; mseq_ms = now;
  }

  switch (type) {
    case MSG_CMD_MOVE: {
      if (len != 4) { sendAck(seq, type, ACK_BAD_LEN, 0); return; }
      long d = rd16(p), v = rd16(p + 2);
      if (v == 0) v = V_DEFAULT;
      if (d == 0 || labs(d) > MOVE_MAX_MM || v < (long)V_MIN || v > V_LIMIT) { sendAck(seq, type, ACK_RANGE, 0); return; }
      if (estop && !estopIsAebOnly())              { sendAck(seq, type, ACK_ESTOP, 0); return; }   // AEB 뒤는 받음 (1.6)
      if (mode == MODE_TEST || mode == MODE_CAL || mode == MODE_MANUAL) { sendAck(seq, type, ACK_BUSY, 0); return; }   // 수동 주행 중 (1.7)
      if (!driver_ok)                              { sendAck(seq, type, ACK_I2C, 0); return; }
      uint8_t s = (d > 0) ? 0 : 1;
      // 지금 반대 방향으로 움직이는 중이면 그쪽 초음파는 쉬고 있다 (진행 방향 센서만 쏨).
      // 이때는 받아 두고, 멈춘 뒤 새로 잰 값으로 출발 여부를 정한다 (motionUpdate의 PH_PRE, 안 되면 DONE FAIL)
      bool reversing = (motionDir() == ((d > 0) ? -1 : 1));
      if (!reversing) {
        if (!sonarAlive(s, now))                   { sendAck(seq, type, ACK_SENSOR, 0); return; }
        if (sonarBlocked(s))                       { sendAck(seq, type, ACK_OBSTACLE, 0); return; }
      }
      if (estop) clearEstop();                     // AEB로 선 상태: 이 명령이 해제를 겸함 (검사를 다 통과한 뒤에만)
      startMotion(MSG_CMD_MOVE, seq, (float)d, (float)v, now);
      sendAck(seq, type, ACK_OK, reflect_us - t_rx);
      return;
    }
    case MSG_CMD_ROTATE: {
      if (len != 4) { sendAck(seq, type, ACK_BAD_LEN, 0); return; }
      long a = rd16(p), w = rd16(p + 2);
      if (w == 0) w = W_DEFAULT;
      if (a == 0 || labs(a) > ROT_MAX_DEG * 10L || w < (long)W_MIN || w > W_LIMIT) { sendAck(seq, type, ACK_RANGE, 0); return; }
      if (estop && !estopIsAebOnly())              { sendAck(seq, type, ACK_ESTOP, 0); return; }   // AEB 뒤는 받음 (1.6)
      if (mode == MODE_TEST || mode == MODE_CAL || mode == MODE_MANUAL) { sendAck(seq, type, ACK_BUSY, 0); return; }   // 수동 주행 중 (1.7)
      if (!driver_ok)                              { sendAck(seq, type, ACK_I2C, 0); return; }
      if (!imu_ok)                                 { sendAck(seq, type, ACK_NO_IMU, 0); return; }
      if (estop) clearEstop();                     // AEB로 선 상태: 이 명령이 해제를 겸함
      startMotion(MSG_CMD_ROTATE, seq, a / 10.0f, (float)w, now);
      sendAck(seq, type, ACK_OK, reflect_us - t_rx);
      return;
    }
    case MSG_CMD_BRAKE: {
      if (mode == MODE_TEST) {
        stopTest();
        reflect_us = micros();
        sendAck(seq, type, ACK_OK, reflect_us - t_rx);
        LOGF("TEST 끝");
        return;
      }
      if (estop || mode == MODE_IDLE || mode == MODE_CAL) {   // 이미 서 있음: 정지 명령만 다시 보내고 완료
        stopNow();
        sendAck(seq, type, ACK_OK, stop_write_us - t_rx);
        Cmd c;
        memset(&c, 0, sizeof(c));
        c.seq = seq; c.type = MSG_CMD_BRAKE; c.phase = PH_POST; c.base = dist_mm; c.t_start_ms = now;
        sendDone(&c, RES_OK, RSN_NONE, now);
        return;
      }
      startMotion(MSG_CMD_BRAKE, seq, 0, 0, now);
      sendAck(seq, type, ACK_OK, reflect_us - t_rx);
      return;
    }
    case MSG_CLEAR_ESTOP: {
      if (len != 0) { sendAck(seq, type, ACK_BAD_LEN, 0); return; }
      if (estop && !driver_ok) { sendAck(seq, type, ACK_I2C, 0); return; }
      if (estop) clearEstop();
      sendAck(seq, type, ACK_OK, micros() - t_rx);
      return;
    }
    case MSG_SET_PARAM: {
      if (len != 5) { sendAck(seq, type, ACK_BAD_LEN, 0); return; }
      if (mode == MODE_MANUAL) { sendAck(seq, type, ACK_BUSY, 0); return; }   // 수동 주행 중에는 바꾸지 않음 (패치 문서 5)
      uint8_t id = p[0];
      long v = rd32(p + 1);
      // 상태 보고(C-F-09)와 통신 두절 감시(C-F-11)는 끌 수 없다 (0 거부). 감시 시간은 1초까지만
      if (id == PARAM_TEL_MS) {
        if (v < 10 || v > 1000) { sendAck(seq, type, ACK_RANGE, 0); return; }
        tel_ms = (uint16_t)v;
      } else if (id == PARAM_HB_MS) {
        if (v < 20 || v > 1000) { sendAck(seq, type, ACK_RANGE, 0); return; }
        hb_timeout_ms = (uint16_t)v;
      } else if (id == PARAM_AEB_MM) {
        if (v < 100 || v > 2000) { sendAck(seq, type, ACK_RANGE, 0); return; }
        aeb_dist_mm = (uint16_t)v;
      } else { sendAck(seq, type, ACK_RANGE, 0); return; }
      sendAck(seq, type, ACK_OK, micros() - t_rx);
      return;
    }
    case MSG_CMD_CALIBRATE: {
      if (!imu_present) { sendAck(seq, type, ACK_NO_IMU, 0); return; }
      if (!(mode == MODE_IDLE || mode == MODE_ESTOP) || !wheels_still) { sendAck(seq, type, ACK_BUSY, 0); return; }
      cal_prev_mode = mode;
      mode = MODE_CAL;
      cal_n = 0; cal_sum = 0; cal_min = 1e9; cal_max = -1e9;
      sendAck(seq, type, ACK_OK, micros() - t_rx);
      return;
    }
    case MSG_CMD_TEST: {
      if (len != 1) { sendAck(seq, type, ACK_BAD_LEN, 0); return; }
      uint8_t k = p[0];
      if (k == 0) { if (mode == MODE_TEST) stopTest(); sendAck(seq, type, ACK_OK, micros() - t_rx); return; }
      if (k > 2) { sendAck(seq, type, ACK_RANGE, 0); return; }
      if (estop || mode != MODE_IDLE) { sendAck(seq, type, ACK_BUSY, 0); return; }
      mode = MODE_TEST;
      test_kind = k; test_ch = 0; test_running = false; test_phase_ms = now;
      for (uint8_t i = 0; i < 4; i++) test_counts[i] = 0;
      sendAck(seq, type, ACK_OK, micros() - t_rx);
      if (k == 1) LOGF("바퀴 점검: 바퀴를 띄우세요. M1~M4 차례로 1초씩");
      else        LOGF("엔코더 확인: 모터 풀림. 바퀴를 손으로 한 바퀴");
      return;
    }
    case MSG_GET_STATUS:
      sendAck(seq, type, ACK_OK, micros() - t_rx);
      sendStatus();
      return;
    default:
      sendAck(seq, type, ACK_UNKNOWN, 0);
      return;
  }
}

// 바이트 단위 프레임 수신. CRC가 맞는 프레임만 처리하고, 틀리면 버리고 다음 0xAA를 찾는다.
// 반영 시간(C-NF-01)은 직전 호출이 버퍼를 비운 시각부터 잰다: 이번에 읽는 바이트는 그 뒤에 들어왔으므로
// ACK의 latency_us는 '프레임 도착 ~ 바퀴 출력'의 상한이 된다 (다른 일을 하느라 기다린 시간 포함).
static void commService(uint32_t now) {
  uint32_t t_earliest = comm_idle_us;
  if (rx_state != 0 && now - rx_start_ms > RX_FRAME_TIMEOUT_MS) rx_state = 0;   // 끊긴 프레임 버림
  while (Serial.available() > 0) {
    uint8_t c = (uint8_t)Serial.read();
    switch (rx_state) {
      case 0: if (c == FRAME_SOF1) { rx_state = 1; rx_start_ms = now; } break;
      case 1: rx_state = (c == FRAME_SOF2) ? 2 : (c == FRAME_SOF1 ? 1 : 0); break;
      case 2: rx_type = c; rx_crc_calc = crc16_update(0xFFFF, c); rx_state = 3; break;
      case 3: rx_seq = c; rx_crc_calc = crc16_update(rx_crc_calc, c); rx_state = 4; break;
      case 4: rx_seq |= (uint16_t)c << 8; rx_crc_calc = crc16_update(rx_crc_calc, c); rx_state = 5; break;
      case 5:
        rx_len = c; rx_pos = 0; rx_crc_calc = crc16_update(rx_crc_calc, c);
        if (rx_len > FRAME_MAX_PAYLOAD) { st_crc_err++; rx_state = 0; }
        else rx_state = (rx_len == 0) ? 7 : 6;
        break;
      case 6:
        rx_buf[rx_pos++] = c; rx_crc_calc = crc16_update(rx_crc_calc, c);
        if (rx_pos >= rx_len) rx_state = 7;
        break;
      case 7: rx_crc = c; rx_state = 8; break;
      case 8:
        rx_crc |= (uint16_t)c << 8;
        rx_state = 0;
        if (rx_crc == rx_crc_calc) handleFrame(rx_type, rx_seq, rx_buf, rx_len, t_earliest, millis());
        else st_crc_err++;
        break;
    }
  }
  comm_idle_us = micros();
}

/* ======================================================= C-02 SafetyMonitor: 감시 */

static void safetyChecks(uint32_t now, uint8_t enc_ok, bool write_ok) {
  // C-F-11: 통신 두절. 움직이는 중이면 E-STOP(래치), 서 있으면 링크 끊김만 알림
  if (link_up && hb_timeout_ms > 0 && now - last_rx_ms > hb_timeout_ms) {
    link_up = false;
    bool moving = (mode == MODE_MOVE || mode == MODE_ROTATE || mode == MODE_BRAKE || mode == MODE_TEST ||
                   mode == MODE_MANUAL || !wheels_still);
    if (moving) {
      sendEvent(EV_HB_LOST, 0, sat16((float)(now - last_rx_ms)), 0, 0, 0);
      tripEstop(RSN_HB_LOST, now);
    } else {
      sendEvent(EV_LINK_DOWN, 0, sat16((float)(now - last_rx_ms)), 0, 0, 0);
    }
  }
  // 모터 드라이버 I2C 연속 실패
  if (enc_ok == 0 || !write_ok) { if (i2c_streak < 255) i2c_streak++; }
  else i2c_streak = 0;
  driver_ok = (i2c_streak < MAX_I2C_FAILS);
  if (!driver_ok) tripEstop(RSN_I2C, now);

  // 서 있으라고 했는데 바퀴가 빨리 돎: 드라이버 속도 제어가 거꾸로 걸림 (모터 종류·엔코더 선 설정 오류)
  // 줄어드는 중이면(명령이 막 끝났거나 E-STOP 해제 직후 감속 중) 폭주가 아니다: 0.3초 동안 90% 넘게 그대로일 때만
  float spin = fmaxf(fabs(v_left), fabs(v_right));
  if (mode == MODE_IDLE && !estop && spin > IDLE_SPIN_MMPS) {
    if (idle_spin_since == 0) { idle_spin_since = now; idle_spin_v0 = spin; }
    else if (now - idle_spin_since >= 300UL) {
      bool keeps = spin > RUNAWAY_KEEP * idle_spin_v0;
      idle_spin_since = 0;
      if (keeps) { tripEstop(RSN_DIRECTION, now); return; }
    }
  } else {
    idle_spin_since = 0;
  }

  if (!(mode == MODE_MOVE || mode == MODE_ROTATE || mode == MODE_BRAKE || mode == MODE_MANUAL)) {
    stall_since[0] = stall_since[1] = 0; over_since = 0; wrong_turn_since = 0;
    return;
  }
  // 진행 방향 초음파 고장
  int8_t dir = motionDir();
  if (dir != 0 && !sonarAlive(dir > 0 ? 0 : 1, now)) { tripEstop(RSN_SENSOR, now); return; }

  // 스톨·단선: 명령은 주는데 바퀴가 안 돎
  float meas[2] = { v_left, v_right };
  int16_t cmd[2] = { out_l, out_r };
  for (uint8_t s = 0; s < 2; s++) {
    if (abs(cmd[s]) >= STALL_CMD_MMPS && fabs(meas[s]) < STALL_MEAS_MMPS) {
      if (stall_since[s] == 0) stall_since[s] = now;
      else if (now - stall_since[s] >= STALL_MS) { tripEstop(RSN_STALL, now); return; }
    } else {
      stall_since[s] = 0;
    }
  }
  // C-NF-02, C-NF-03 과속 감시
  bool over = fabs(v_center) > V_LIMIT + OVERSPEED_MARGIN || (imu_ok && fabs(rate_dps) > W_LIMIT + OVERROT_MARGIN);
  if (over) {
    if (over_since == 0) over_since = now;
    else if (now - over_since >= OVER_MS) { tripEstop(RSN_OVERSPEED, now); return; }
  } else {
    over_since = 0;
  }
  // 설정 오류 감시: 회전 방향이 반대로 측정됨 / 1.5초 동안 거의 안 돎 / 직진 중 크게 틀어짐
  if (mode == MODE_ROTATE && cur.phase == PH_RUN && imu_ok) {
    if (cur.dir * rate_dps < -10.0f) {
      if (wrong_turn_since == 0) wrong_turn_since = now;
      else if (now - wrong_turn_since >= 300UL) { tripEstop(RSN_DIRECTION, now); return; }
    } else {
      wrong_turn_since = 0;
    }
    // 1.5초 동안 거의 안 돎: 본 회전만 본다 (마저 도는 구간은 느린 일정 속도라 출발이 늦을 수 있음. 시간 제한 3초가 따로 있음)
    float seg = fabs(cur.goal - cur.seg0);
    float need = (seg * 0.5f < 5.0f) ? seg * 0.5f : 5.0f;
    if (cur.fixes == 0 && now - cur.t_phase_ms >= 1500UL && cur.dir * (yaw_deg - cur.seg0) < need) { tripEstop(RSN_DIRECTION, now); return; }
  } else if (mode == MODE_MOVE && cur.phase == PH_RUN && imu_ok && fabs(yaw_deg - cur.yaw0) > HEADING_FAULT_DEG) {
    tripEstop(RSN_DIRECTION, now);
  }
}

/* ======================================================= 상태 LED */

static void ledUpdate(uint32_t now) {
  bool on;
  if (estop)                                          on = true;                          // 켜짐: 비상 정지
  else if (mode == MODE_MOVE || mode == MODE_ROTATE || mode == MODE_MANUAL) on = (now / 100) & 1;   // 빠르게: 주행
  else if (link_up)                                   on = (now / 500) & 1;               // 1초 주기: 대기, 연결됨
  else                                                on = (now % 2000) < 100;            // 2초마다 짧게: 연결 없음
  digitalWrite(LED_PIN, on ? HIGH : LOW);
}

/* ======================================================= 5 ms 자이로 주기 */

static void gyroTick(uint32_t now) {
  // C-05: 자이로. 바퀴가 0.5초 넘게 멈춰 있으면 yaw를 고정하고 영점을 따라감
  bool frozen = (mode == MODE_IDLE || mode == MODE_ESTOP || mode == MODE_TEST || mode == MODE_CAL) && wheels_still
                && now - wheels_still_since >= 500 && out_l == 0 && out_r == 0;
  if (imu_ok) {
    if (readGyro(frozen || mode == MODE_CAL)) imu_fail = 0;
    else if (++imu_fail >= 5) {
      imu_ok = false;
      sendEvent(EV_IMU_FAIL, 0, 0, 0, 0, 0);
      if (mode == MODE_MOVE || mode == MODE_ROTATE) tripEstop(RSN_IMU, now);
    }
  }

  // C-F-10: CALIBRATE 진행 (1초 = 200개 원시값을 모음)
  if (mode == MODE_CAL) {
    if (!imu_ok || !wheels_still) {
      mode = cal_prev_mode;
      sendEvent(EV_CAL_DONE, 0, sat16(gyro_bias * 1000.0f), 0, 0, 0);
    } else {
      cal_sum += gyro_raw; cal_n++;
      if (gyro_raw < cal_min) cal_min = gyro_raw;
      if (gyro_raw > cal_max) cal_max = gyro_raw;
      if (cal_n >= 200) {
        float spread = cal_max - cal_min;
        bool ok = spread < 2.0f;
        if (ok) gyro_bias = cal_sum / cal_n;
        mode = cal_prev_mode;
        sendEvent(EV_CAL_DONE, ok ? 1 : 0, sat16(gyro_bias * 1000.0f), sat16(spread * 100.0f), 0, 0);
      }
    }
  }
}

/* ======================================================= 10 ms 제어 주기 */

static void tick(uint32_t now) {
  tick_count++;
  const float dt = TICK_MS / 1000.0f;

  // C-05: 지난 10 ms 동안 읽은 엔코더로 속도·거리·위치
  uint8_t enc_ok = updateOdometry();

  bool ws = fabs(v_left) < SETTLE_V && fabs(v_right) < SETTLE_V;
  if (ws && !wheels_still) wheels_still_since = now;
  wheels_still = ws;
  bool sn = ws && (!imu_ok || fabs(rate_dps) < SETTLE_W);
  if (sn && !still_now) still_since = now;
  still_now = sn;

  // C-03: 목표와 비교해 출력 계산, C-02 게이트로 출력
  bool write_ok = true;
  if (mode == MODE_TEST) testUpdate(now);
  else {
    motionUpdate(now, dt);
    write_ok = gateWrite(req_l, req_r, false);
  }

  // C-02: 안전 감시
  safetyChecks(now, enc_ok, write_ok);

  // E-STOP 뒤 0.3초가 지나도 바퀴가 줄지 않고 돌면 드라이버 속도 제어가 거꾸로 걸린 것
  // (모터 종류·엔코더 선 설정 오류)으로 보고 속도 0 명령 대신 모터 전원을 끊는다.
  // 속도 0은 드라이버 PID가 지키므로, PID가 거꾸로면 오히려 더 빨라진다. 정상 제동은 0.3초면 절반 아래로 준다.
  // 기준은 '거의 줄지 않음'(90% 이상). 드라이버 응답이 느린 차의 정상 제동을 폭주로 오인하지 않게 한다.
  float side_now = fmaxf(fabs(v_left), fabs(v_right));
  if (estop && !drv_released && now - estop_t_ms >= ESTOP_RELEASE_MS &&
      side_now > ESTOP_RELEASE_MMPS && side_now > RUNAWAY_KEEP * estop_side0) {
    drv_released = true;
    gateWrite(0, 0, true);
    LOGF("E-STOP 뒤 바퀴가 돎: 모터 끔. DRV_MOTOR_TYPE 확인");
  }

  // E-STOP 뒤 멈추면 제동 결과 알림
  if (estop && !estop_stop_reported && still_now && now - still_since >= SETTLE_MS) {
    estop_stop_reported = true;
    sendEvent(EV_STOPPED, estop_why, sat16(estop_v0), sat16(fabs(dist_mm - estop_d0)),
              sat16((float)(still_since - estop_t_ms)), (uint16_t)sonar_mm[0]);
  }

  // C-01: 상태 보고 (10 ms 단위)
  if (tel_ms > 0 && ++tel_tick_ctr >= (tel_ms + TICK_MS / 2) / TICK_MS) {
    tel_tick_ctr = 0;
    if (tel_due) st_tel_skip++;                     // 지난 차례 것을 아직 못 보냄
    tel_due = true;
  }
  serviceTelemetry(now);

  ledUpdate(now);
}

/* ======================================================= setup / loop */

void setup() {
  reset_cause = MCUSR;
  MCUSR = 0;
  wdt_disable();
  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, HIGH);
  Serial.begin(LINK_BAUD);
  Wire.begin();
  Wire.setClock(100000);
#if defined(WIRE_HAS_TIMEOUT)
  Wire.setWireTimeout(25000, true);                 // 버스가 멈춰도 25 ms 뒤 풀고 계속
#endif

  // 켜지면 가장 먼저 모터 출력을 끈다
  drvRelease();
  delay(500);
  drvRelease();

  sonarInit();

  Wire.beginTransmission(DRV_ADDR);
  bool drv = (Wire.endTransmission() == 0);
  bool cfg = drv && drvConfigure();
  driver_ok = drv && cfg;
  if (!driver_ok) i2c_streak = MAX_I2C_FAILS;       // 드라이버가 없으면 이동 명령 거부 (ACK_I2C)
  gateWrite(0, 0, true);

  imu_present = mpuInit();
  float spread = 99;
  bool cal = imu_present && gyroCalibrate(&spread);
  imu_ok = imu_present;

  uint8_t b[2];
  for (uint8_t ch = 0; ch < 4; ch++)
    if (i2cRead(DRV_ADDR, REG_ENC_LOW(ch), b, 2, true)) enc_prev[ch] = (uint16_t)(((uint16_t)b[0] << 8) | b[1]);
  readBattery();

  while (Serial.available()) Serial.read();         // 부팅 중 쌓인 바이트 버림
  sendBoot(cal);
  LOGF("rc_mega %d.%d drv=%s imu=%s", FW_MAJOR, FW_MINOR, driver_ok ? "OK" : "FAIL",
       imu_present ? (cal ? "OK" : "UNSTABLE") : "NONE");

  next_fast_us = micros();
  comm_idle_us = micros();
  last_rx_ms = millis();
#if USE_WATCHDOG
  wdt_enable(WDTO_500MS);
#endif
}

void loop() {
#if USE_WATCHDOG
  wdt_reset();
#endif
  uint32_t now = millis();
  sonarService(now);            // 초음파 결과와 AEB 판정은 주기를 기다리지 않고 바로
  commService(now);             // 명령도 바로 처리해 출력 (C-NF-01)
  serviceTelemetry(now);        // 밀린 상태 보고가 있으면 자리가 나는 대로

  // micros() 기준 고정 주기: 5 ms마다 자이로, 그중 두 번에 한 번(10 ms) 제어 주기
  uint32_t nowu = micros();
  if ((int32_t)(nowu - next_fast_us) >= 0) {
    next_fast_us += GYRO_US;
    if ((int32_t)(nowu - next_fast_us) >= 0) next_fast_us = nowu + GYRO_US;   // 많이 밀렸으면 다시 맞춤
    fast_count++;
    now = millis();
    gyroTick(now);
    if (fast_count & 1) {
      readEncoderPair(2);                            // M3, M4
      if (fast_count % 200 == 101) readBattery();    // 1초마다
    } else {
      readEncoderPair(0);                            // M1, M2
      tick(now);                                     // 10 ms 제어 주기
    }
    uint16_t used = sat16u(micros() - nowu);         // 한 번에 막는 시간 (STATUS tick_max)
    if (used > st_tick_max) st_tick_max = used;
  }
}
