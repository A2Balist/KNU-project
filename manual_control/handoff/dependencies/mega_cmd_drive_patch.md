# [제어 담당] Mega 펌웨어 수정 위치: CMD_DRIVE

관련 요구사항: C-F-17, C-F-18, C-NF-07
함수·변수 이름은 예시야. 실제 펌웨어 이름에 맞게 바꿔.

## 1. 메시지 ID 추가 (C-01 CommHandler, 메시지 정의 헤더)

```cpp
#define MSG_CMD_DRIVE 0x13   // 페이로드 4 B: 좌 int16 mm/s, 우 int16 mm/s (임시 ID)
```

## 2. 수신 분기 추가 (C-01, CRC·LEN 검사가 끝난 뒤 MSG_ID로 나누는 switch)

```cpp
case MSG_CMD_DRIVE: {
  if (len != 4) { sendAck(seq, ACK_FORMAT); break; }   // 형식 오류만 응답
  int16_t vl = (int16_t)(p[0] | (p[1] << 8));          // 리틀엔디언
  int16_t vr = (int16_t)(p[2] | (p[3] << 8));
  mode_onDrive(vl, vr);                                // C-03으로 (C-IF-01에 DRIVE 종류 추가)
  break;                                               // 정상일 땐 ACK 없음 (HEARTBEAT와 같음)
}
```

## 3. 상태 MANUAL 추가 (C-03 ModeManager)

```cpp
enum MegaState : uint8_t { ST_INIT=0, ST_IDLE=1, ST_EXECUTING=2, ST_BRAKING=3, ST_ESTOP=4, ST_MANUAL=5 };

const int16_t  MANUAL_VMAX_MM_S = 300;  // C-NF-07 (임시)
const uint16_t DRIVE_TIMEOUT_MS = 200;  // C-F-18 (임시)
static uint32_t lastDriveMs = 0;

void mode_onDrive(int16_t vl, int16_t vr) {
  if (state != ST_IDLE && state != ST_MANUAL) return;  // INIT·EXECUTING·BRAKING·ESTOP에선 무시
  vl = constrain(vl, -MANUAL_VMAX_MM_S, MANUAL_VMAX_MM_S);
  vr = constrain(vr, -MANUAL_VMAX_MM_S, MANUAL_VMAX_MM_S);
  state = ST_MANUAL;
  setWheelTarget(vl, vr);                              // C-IF-06 바퀴 목표 → C-04 → C-02 게이트
  lastDriveMs = millis();
}
```

## 4. 데드맨 (C-03, 10 ms 틱 함수 안)

```cpp
if (state == ST_MANUAL && millis() - lastDriveMs > DRIVE_TIMEOUT_MS) {
  enterBraking(100);   // 기존 BRAKING 경로 재사용: 정지 100 ms 유지 → IDLE
}
```

## 5. 명령 수락 표 고칠 곳

| 명령 | MANUAL 상태에서 |
|---|---|
| CMD_DRIVE | 수락 (목표 속도 갱신) |
| CMD_MOVE, CMD_ROTATE | 거부, ACK 3 (BUSY) |
| CMD_BRAKE | 수락 → BRAKING |
| SET_PARAM | 거부 (IDLE에서만) |

## 6. 그 밖에

- TELEMETRY 상태 값에 `5 MANUAL` 추가 (C-F-09).
- 구동 출력은 그대로 C-02 SafetyMonitor를 거치니까 AEB-L0, Heartbeat 두절 정지는 수동 주행에도 자동으로 걸려. C-02는 고칠 게 없어.
- MANUAL 중엔 C-03의 '남은 거리' 판정(DONE)을 하지 않아. DONE을 보내지 마.
