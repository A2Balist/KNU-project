/*
 * config.h  -  rc_mega 설정값 (차에 맞게 여기만 고치면 된다)
 */
#pragma once

/* ======================================================= 통신 (C-01) */
#define LINK_BAUD          115200    // 설계서: USB 가상 시리얼 115200 bps
#define TEL_MS_DEFAULT     20        // 상태 보고 주기 (설계서: TELEMETRY 20 ms)  SET_PARAM 1로 변경
#define HB_TIMEOUT_DEFAULT 100       // 생존 신호 제한 시간 (설계서: 100 ms 감시)  SET_PARAM 2로 변경
#define DUP_WINDOW_MS      2000UL    // 같은 SEQ·같은 명령이 이 시간 안에 다시 오면 재전송으로 보고 실행하지 않음
                                     // (움직임 명령은 이 시간 안에 받은 더 새 SEQ보다 오래된 것도 실행하지 않음)

/* ======================================================= 초음파 (C-06) */
// 0 = 펄스 모드 (US-100 뒷면 점퍼 뺌, Uno 버전과 같은 배선: Trig 4/5, Echo 2/3)
// 1 = UART 모드 (설계서 방식, 점퍼 꽂음: 전방 Serial2(16/17), 후방 Serial3(14/15))
#define SONAR_UART         0

/* ======================================================= 모터 드라이버 (Yahboom 4채널, 켤 때마다 보냄) */
// 모터 종류 번호 (드라이버 레지스터 0x01). L형 520 모터는 엔코더 선을 어떻게 꽂았는지에 따라 다르다 (Yahboom 모터 설명서):
//   1 = 동봉된 검은 PH2.0-6핀 양쪽 커넥터 케이블로 드라이버 엔코더 단자에 꽂음 (모터 A가 드라이버 B로 감)
//   2 = PH2.0-듀폰선으로 A->A, B->B로 꽂음
// 틀리면 드라이버의 속도 제어가 거꾸로 걸려 바퀴가 최고 속도로 돈다. 처음엔 반드시 바퀴를 띄우고 test wheel.
#define DRV_MOTOR_TYPE     1
#define DRV_GEAR_RATIO     40        // 감속비 (L형 520: 1:40)
#define DRV_ENC_LINES      11        // 엔코더 자석 링 선 수 (L형 520: 11)
#define DRV_DEADZONE       1900      // PWM 데드존 (Yahboom 예제 값)

/* ======================================================= 차량 치수 (C-05) */
#define WHEEL_DIA_MM       67.0f     // 바퀴 지름
#define COUNTS_PER_REV     1760.0f   // 바퀴 한 바퀴당 엔코더 카운트 = 감속비 40 x 11선 x 4 (ENC 점검으로 확인)
#define TRACK_MM           170.0f    // 왼쪽 바퀴 중심 ~ 오른쪽 바퀴 중심 (자로 재기)

// 채널 배치. 실차 배선 메모(2026-11-28): M1 왼앞, M2 오른뒤, M3 왼뒤, M4 오른앞 (배선도는 M1 왼뒤, M3 왼앞).
// 좌우만 쓰므로 앞뒤가 바뀌어도 WHEEL_SIDE는 같다. WHEEL 점검으로 확인.
// Yahboom 공식 배치(M1 왼앞, M2 왼뒤, M3 오른앞, M4 오른뒤)로 꽂았다면 { 0, 0, 1, 1 }
#define WHEEL_SIDE_INIT    { 0, 1, 0, 1 }        // 0 = 왼쪽, 1 = 오른쪽
#define WHEEL_SIGN_INIT    { +1, -1, -1, +1 }    // 실차 점검: 뒤쪽 두 바퀴(M2, M3)가 반대로 달림. WHEEL 점검에서 차 뒤로 돈 채널은 -1
#define GYRO_Z_SIGN        -1        // MPU 칩이 위를 보면 1, 뒤집어 붙였으면 -1 (실차 점검 값 -1)
// 자이로 감도 보정 (C-NF-05). MPU-6050 감도는 칩마다 최대 3% 다르다 (360도면 약 11도).
// rotate 360 뒤 바닥 표시로 실제 각도를 재고:  새 값 = 지금 값 x 360 / 실제 각도
#define GYRO_SCALE         1.000f

/* ======================================================= 이동 (C-F-03, C-NF-02/04/06) */
#define V_DEFAULT          200       // 속도를 0으로 보내면 쓰는 값 (mm/s)
#define V_LIMIT            400       // 이동 과속 제한 (mm/s)
#define V_MIN              50.0f     // 마지막 접근 속도 (mm/s)
#define A_MOVE             400.0f    // 가속도 (mm/s^2)
#define D_MOVE             500.0f    // 감속도 (mm/s^2)
#define MOVE_TOL_MM        5.0f      // 남은 거리가 이 값 이하면 정지
#define MOVE_LAG_S         0.05f     // 정지 명령 뒤 더 가는 시간 (s) 처음 값. 이동이 끝날 때마다 실제로 재서 고쳐 간다
#define MOVE_MAX_MM        5000      // 한 번에 받을 수 있는 최대 거리
#define K_HEADING          5.0f      // 헤딩 1도당 좌우 속도 차 (mm/s)
#define HEAD_CORR_MAX      80.0f     // 헤딩 보정 최대 (mm/s)

/* ======================================================= 회전 (C-F-04, C-NF-03/05) */
#define W_DEFAULT          45        // 각속도를 0으로 보내면 쓰는 값 (deg/s)
#define W_LIMIT            90        // 회전 과속 제한 (deg/s)
#define W_MIN              15.0f     // 마지막 접근 각속도 (deg/s)
#define ALPHA_ROT          180.0f    // 각가속도 (deg/s^2)
#define ROT_TOL_DEG        1.0f      // 남은 각도가 이 값 이하면 정지
#define ROT_MAX_DEG        360       // 한 번에 받을 수 있는 최대 각도
// 각속도 제어: 바퀴 속도 = (KFF x 목표 + KP x 오차 + 적분) x 차폭/2
// KFF는 미끄럼이 없을 때 값(1.0). 미끄럼만큼 모자란 부분은 적분이 채운다 (KFF를 미끄럼보다 크게 잡으면 목표 각속도를 넘음)
#define ROT_KFF            1.0f
#define ROT_KP             2.0f      // 각속도 오차 비례 이득
#define ROT_KI             4.0f      // 각속도 오차 적분 이득 (1/s)
#define ROT_LAG_S          0.05f     // 정지 명령 뒤 더 도는 시간 (s) 처음 값. 회전할 때마다 실제로 재서 고쳐 간다
#define ROT_FIX_DEG        2.0f      // 멈춘 뒤 덜 돈 양이 이보다 크면 같은 방향으로 마저 돎 (C-NF-05). 지나친 건 되돌리지 않음
#define ROT_FIX_MAX        2         // 마저 돌기 최대 횟수
#define ROT_FIX_DPS        10.0f     // 마저 돌 때 각속도 (deg/s)
#define ROT_EARLY_DEG      1.0f      // 본 회전은 이만큼 일찍 멈춤 (지나친 건 되돌리지 않으므로 모자라게 끝내는 쪽으로)
#define ROT_WHEEL_MAX      300.0f    // 회전할 때 바퀴 속도 상한 (mm/s). 퓨즈가 끊어지면 낮추기

/* ======================================================= 수동 주행 (CMD_DRIVE, C-F-17/18, C-NF-07) */
#define MANUAL_V_MAX       300       // 바퀴마다 이 속도(mm/s)로 자름 (C-NF-07, 수동 최고 0.3 m/s)
#define MANUAL_TIMEOUT_MS  200UL     // CMD_DRIVE가 이만큼 안 오면 정지 (데드맨, C-F-18)
// 제자리 회전 성분((오른쪽 - 왼쪽) / 2)은 W_LIMIT(90 도/s)에 해당하는 바퀴 속도까지만 (C-NF-03).
// 안 자르면 ±300으로 제자리 돌 때 약 200 도/s가 되어 회전 과속(OVERSPEED)으로 비상 정지한다.
#define MANUAL_TURN_MAX    (W_LIMIT * 0.0174533f * TRACK_MM * 0.5f)   // = 133 mm/s

/* ======================================================= 안전 (C-02) */
#define AEB_DIST_DEFAULT   100       // 진행 방향 초음파가 이 거리 이하면 즉시 정지 (mm)  SET_PARAM 3
#define AEB_CONFIRM        2         // 연속 몇 번 측정돼야 정지할지
#define SENSOR_TIMEOUT_MS  300UL     // 진행 방향 초음파가 이 시간 동안 응답이 없으면 정지
#define STALL_CMD_MMPS     80.0f     // 이 속도 이상 명령했는데
#define STALL_MEAS_MMPS    15.0f     // 실제 속도가 이보다 느린 상태가
#define STALL_MS           800UL     // 이만큼 이어지면 걸림으로 보고 정지
#define OVERSPEED_MARGIN   100.0f    // V_LIMIT + 이 값을 넘으면 과속
#define OVERROT_MARGIN     45.0f     // W_LIMIT + 이 값을 넘으면 회전 과속
#define OVER_MS            200UL     // 과속이 이만큼 이어지면 정지
#define MAX_I2C_FAILS      5         // I2C가 연속으로 이만큼 실패하면 정지
#define HEADING_FAULT_DEG  20.0f     // 직진 중 이만큼 넘게 틀어지면 정지 (설정 오류 대비)
#define ESTOP_RELEASE_MS   300UL     // E-STOP 뒤 이 시간이 지나도 바퀴가 RUNAWAY_KEEP 넘게 그대로이고
#define ESTOP_RELEASE_MMPS 60.0f     //   이보다 빠르면 속도 제어를 믿지 않고 모터 전원을 끊음 (PWM 0, 드라이버 폭주 대비)
#define IDLE_SPIN_MMPS     200.0f    // 명령 없이 서 있는데 바퀴가 이보다 빠르고 0.3초 동안 줄지 않으면 설정 오류로 E-STOP (DIRECTION)
#define RUNAWAY_KEEP       0.9f      // '줄지 않음' 기준: 0.3초 뒤에도 처음 속도의 90% 이상. 정상 제동은 드라이버가 느려도
                                     //   (시정수 2.8 s 미만) 이보다 많이 준다. 폭주는 오히려 빨라진다
#define LOW_BATT_DV        105       // 배터리가 이 값(0.1 V 단위) 아래면 경고 (3S: 10.5 V)

#define USE_WATCHDOG       1         // 프로그램이 0.5초 넘게 멈추면 자동 리셋 (리셋되면 모터 출력을 끔)
