/*
 * protocol.h  -  Mega <-> 라즈베리 파이(mcu_bridge) 통신 규격
 *               Mega 펌웨어와 pi/mcu_bridge.c가 이 파일 하나를 함께 쓴다 (C와 Arduino 모두 컴파일됨)
 *
 * 프레임 (모든 정수는 리틀 엔디언)
 *   +------+------+------+--------+-----+-------------+---------+
 *   | 0xAA | 0x55 | TYPE | SEQ(2) | LEN | PAYLOAD(LEN)| CRC(2)  |
 *   +------+------+------+--------+-----+-------------+---------+
 *   CRC16-CCITT (다항식 0x1021, 초기값 0xFFFF), TYPE부터 PAYLOAD 끝까지 계산
 *   SEQ: 보내는 쪽의 일련번호. 파이 -> Mega 명령은 1~65535 (0은 브리지 전용)
 *        Mega는 최근 ACK 8개를 기억해 같은 SEQ 재전송은 실행하지 않고 같은 ACK만 다시 보낸다.
 *        움직임 명령(MOVE/ROTATE/BRAKE/TEST)은 이미 받은 것보다 오래된 SEQ가 늦게 오면 실행하지 않는다 (ACK_STALE).
 *
 * 메시지 번호와 상태 번호(MODE_*)는 판단·제어가 합의한 기준이다 (2026-12-02): 0x13 CMD_DRIVE, 0x18 CLEAR_ESTOP,
 * 상태 5 MANUAL, 7 TEST. 판단 모듈은 이 번호를 직접 쓰지 않고 mcu_bridge의 JSON 이름(drive, clear_estop, "MANUAL")을 쓴다.
 *
 * 파이 -> Mega                           PAYLOAD
 *   0x01 HEARTBEAT                       없음 (mcu_bridge가 25 ms마다 만든다. '상위 모드' 값은 넣지 않으며 Mega는 받았는지만 본다)
 *   0x10 CMD_MOVE                        i16 거리 mm (+전진/-후진), i16 속도 mm/s (0 = 기본값)
 *   0x11 CMD_ROTATE                      i16 각도 0.1도 (+왼쪽/-오른쪽), i16 각속도 deg/s (0 = 기본값)
 *   0x12 CMD_BRAKE                       없음
 *   0x13 CMD_DRIVE                       i16 왼쪽, i16 오른쪽 바퀴 목표 속도 mm/s (+전진). 수동 조작용, 50 ms마다 계속 보냄.
 *                                        ACK·재전송 없음 (HEARTBEAT처럼). 길이가 4가 아니면 버림.
 *                                        IDLE·MANUAL에서만 받아 MODE_MANUAL로 바로 반영, 바퀴마다 ±300 mm/s(MANUAL_V_MAX)로 자름.
 *                                        200 ms(MANUAL_TIMEOUT_MS) 동안 안 오면 정지 (데드맨)
 *   0x14 SET_PARAM                       u8 번호, i32 값   (1 TEL_MS 10 ms 단위, 2 HB_TIMEOUT_MS, 3 AEB_DIST_MM)
 *   0x15 CMD_CALIBRATE                   없음 (자이로 영점, 정지 상태에서만)
 *   0x16 CMD_TEST                        u8 종류 (1 바퀴 방향 점검, 2 엔코더 확인, 0 끝)
 *   0x17 GET_STATUS                      없음
 *   0x18 CLEAR_ESTOP                     없음 (1.7에서 0x13 -> 0x18: 0x13은 수동 조작 문서의 CMD_DRIVE. 길이가 0이 아니면 BAD_LEN)
 *
 * Mega -> 파이
 *   0x81 BOOT        u8 fw_major, u8 fw_minor, u8 drv_ok, u8 imu(0 없음/1 OK/2 불안정),
 *                    i16 gyro_bias(mdps), u16 hb_ms, u16 aeb_mm, u16 tel_ms, u8 reset_cause, u8 sonar_uart
 *   0x82 CMD_ACK     u16 ref_seq, u8 ref_type, u8 code(ACK_*),
 *                    u16 latency_us (프레임이 들어왔을 수 있는 가장 이른 시각 ~ 바퀴 출력. 실제 반영 시간의 상한)
 *   0x83 CMD_DONE    u16 ref_seq, u8 ref_type, u8 result(RES_*), u8 reason(RSN_*),
 *                    i32 target, i32 actual  (MOVE: mm / ROTATE: 0.1도 / BRAKE: actual = 제동 거리 mm),
 *                    i16 heading(0.1도, MOVE 중 헤딩 변화, 없으면 0x7FFF), u16 vmax(mm/s 또는 0.1 deg/s),
 *                    u32 duration_ms
 *   0x84 EVENT       u8 code(EV_*), u8 arg, i16 a, i16 b, i16 c, u16 d, u32 t_ms
 *                      EV_AEB      arg 센서(0 전방/1 후방) a 거리 mm  b 속도 mm/s  c 감지~정지명령(첫 측정) 0.1 ms  d 마지막 측정~정지명령 us
 *                      EV_ESTOP    arg 이유(RSN_*)
 *                      EV_STOPPED  arg 이유  a 정지 시작 속도 mm/s  b 제동 거리 mm  c 정지까지 ms  d 전방 mm
 *                      EV_HB_LOST  a 마지막 수신 후 ms
 *                      EV_LINK_UP / EV_LINK_DOWN (서 있을 때 끊김: 정지 래치 없음)
 *                      EV_IMU_FAIL, EV_LOW_BATT(a 0.1 V), EV_CAL_DONE(arg 성공 a bias mdps b 흔들림 0.01 dps)
 *   0x85 TELEMETRY   u32 t_ms, u8 mode(MODE_*), u8 flags(FL_*), u16 cmd_seq,
 *                    i16 v, i16 vL, i16 vR (mm/s), i32 cmd_dist(mm, 지금 명령 시작 후),
 *                    i32 odo(mm, 누적 이동), i32 x, i32 y (mm, 켜진 위치 기준), i32 yaw(0.01도),
 *                    i16 yaw_rate(0.1 deg/s), i16 front, i16 rear (mm, 9999 없음, -1 측정 전),
 *                    u16 batt(0.1 V, 0 = 모름)
 *   0x86 STATUS      u16 tick_max_us, u16 reflect_max_us, u16 gyro_gap_max_us, u16 enc_gap_max_us,
 *                    u16 i2c_fail, u16 crc_err, u16 tel_skip, u16 rx_frames, i16 gyro_bias(mdps), u8 mode, u8 estop_reason,
 *                    u16 rot_lag_ms (회전 정지 뒤 더 도는 시간, 회전할 때마다 실제 값으로 고쳐 감. config.h ROT_LAG_S에 옮겨 적으면 됨)
 *   0x87 LOG         UTF-8 글자 (사람이 읽는 안내, 콘솔에 그대로 표시)
 */
#pragma once
#include <stdint.h>

#define FRAME_SOF1        0xAA
#define FRAME_SOF2        0x55
#define FRAME_MAX_PAYLOAD 64
#define FRAME_OVERHEAD    8          // SOF 2 + TYPE 1 + SEQ 2 + LEN 1 + CRC 2

// 파이 -> Mega
#define MSG_HEARTBEAT     0x01
#define MSG_CMD_MOVE      0x10
#define MSG_CMD_ROTATE    0x11
#define MSG_CMD_BRAKE     0x12
#define MSG_CMD_DRIVE     0x13       // 수동 조작 (판단 D-01 수동 제어 연동 문서). ACK 없음
#define MSG_SET_PARAM     0x14
#define MSG_CMD_CALIBRATE 0x15
#define MSG_CMD_TEST      0x16
#define MSG_GET_STATUS    0x17
#define MSG_CLEAR_ESTOP   0x18       // 1.7: 0x13에서 옮김

// Mega -> 파이
#define MSG_BOOT          0x81
#define MSG_CMD_ACK       0x82
#define MSG_CMD_DONE      0x83
#define MSG_EVENT         0x84
#define MSG_TELEMETRY     0x85
#define MSG_STATUS        0x86
#define MSG_LOG           0x87

// CMD_ACK code
#define ACK_OK            0
#define ACK_BAD_LEN       1
#define ACK_RANGE         2
#define ACK_ESTOP         3
#define ACK_BUSY          4
#define ACK_SENSOR        5
#define ACK_OBSTACLE      6
#define ACK_NO_IMU        7
#define ACK_I2C           8
#define ACK_UNKNOWN       9
#define ACK_STALE         10         // 더 새 움직임 명령을 이미 받음: 늦게 도착한 재전송이라 실행하지 않음

// CMD_DONE result
#define RES_OK            0
#define RES_ABORT         1
#define RES_FAIL          2

// 중단·정지 이유
#define RSN_NONE          0
#define RSN_BRAKE         1          // 제동 명령
#define RSN_PREEMPT       2          // 새 명령이 들어와 중단
#define RSN_AEB           3          // 초음파 긴급 제동
#define RSN_HB_LOST       4          // 통신 두절
#define RSN_SENSOR        5          // 진행 방향 초음파 고장
#define RSN_STALL         6          // 바퀴 걸림·단선
#define RSN_OVERSPEED     7          // 과속
#define RSN_I2C           8          // 모터 드라이버 통신 실패
#define RSN_IMU           9          // 자이로 고장
#define RSN_TIMEOUT       10         // 너무 오래 걸림
#define RSN_DIRECTION     11         // 회전 방향 반대·헤딩 크게 틀어짐 (설정 오류)
#define RSN_OBSTACLE      12         // 방향을 바꾸는 MOVE: 멈춘 뒤 진행 방향에 장애물이 있어 출발하지 않음

// EVENT code
#define EV_AEB            1
#define EV_ESTOP          2
#define EV_STOPPED        3
#define EV_HB_LOST        4
#define EV_LINK_UP        5
#define EV_LINK_DOWN      6
#define EV_IMU_FAIL       7
#define EV_LOW_BATT       8
#define EV_CAL_DONE       9

// TELEMETRY mode
#define MODE_IDLE         0
#define MODE_MOVE         1
#define MODE_ROTATE       2
#define MODE_BRAKE        3
#define MODE_ESTOP        4
#define MODE_MANUAL       5          // CMD_DRIVE로 수동 주행 중 (수동 조작 문서의 '상태 5 MANUAL')
#define MODE_CAL          6
#define MODE_TEST         7          // 1.7: 5에서 옮김

// TELEMETRY flags
#define FL_IMU_OK         0x01
#define FL_LINK_UP        0x02
#define FL_FRONT_ALIVE    0x04
#define FL_REAR_ALIVE     0x08
#define FL_ESTOP          0x10
#define FL_DRIVER_OK      0x20
#define FL_LOW_BATT       0x40
#define FL_SONAR_UART     0x80

// SET_PARAM 번호
#define PARAM_TEL_MS      1
#define PARAM_HB_MS       2
#define PARAM_AEB_MM      3

static inline uint16_t crc16_update(uint16_t crc, uint8_t b) {
  crc ^= (uint16_t)b << 8;
  for (uint8_t i = 0; i < 8; i++) crc = (crc & 0x8000) ? (uint16_t)((crc << 1) ^ 0x1021) : (uint16_t)(crc << 1);
  return crc;
}
