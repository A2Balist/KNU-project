# manual_control — 웹 수동 조작 + 자동주차 시작 (통합 파트)

라즈베리파이에서 웹 서버를 띄워, 같은 와이파이의 폰/노트북 브라우저로 RC카를 조종하고 자동주차를 시작한다.

```
브라우저 ─WebSocket─> manual_node ─TCP 5000─> mcu_bridge(제어) ─USB─> Mega
                          │
                          └ 자동주차 시작 → 브리지 연결을 내려놓고 판단의 run_hw(parking_nav) 실행
                            → run_hw가 끝나면 다시 브리지에 붙음
```

mcu_bridge는 **처음 붙은 연결 하나만 조종**할 수 있어서, 수동 주행 중엔 manual_node가, 자동주차 중엔 run_hw가 조종을 잡는다.

## 폴더

| 경로 | 내용 |
|---|---|
| `pi/manual_node/` | 웹 조작 서버 (파이에서 실행) |
| `tools/` | 예전 ZeroMQ 구조 시험용 모의 노드 (지금은 안 씀) |
| `handoff/` | 예전 ZeroMQ 구조 기준 판단 명세 (mcu_bridge 확정으로 지금은 안 씀) |

## 파이 폴더 구성

```
~/rccar/
  .venv/             파이썬 가상환경
  manual_control/    이 폴더
  mega_pi/           제어 파트 (mcu_bridge, Mega 펌웨어)
  parking_nav/       판단 파트 (src/parking_nav/run_hw.py)
```

## 실행

```bash
# 창 1: 브리지
cd ~/rccar/mega_pi/pi && ./mcu_bridge --verbose

# 창 2: 웹 서버
cd ~/rccar && source .venv/bin/activate
cd manual_control/pi/manual_node
uvicorn manual_node:app --host 0.0.0.0 --port 8000
```

브라우저: `http://<파이 IP>:8000`

## 조작

| 동작 | 터치 | 키보드 |
|---|---|---|
| 수동 모드 켜기/끄기 | `수동 모드` | `M` |
| 전진/후진 | 왼쪽 패드 위/아래 | `W`/`S`, `↑`/`↓` |
| 좌/우 | 오른쪽 패드 좌/우 | `A`/`D`, `←`/`→` |
| 자동주차 시작 (STANDBY에서만) | `목표`에서 `카메라 인지`(기본) 또는 `직접 입력`(X, Y, 각도) 고른 뒤 `자동주차 시작` | `P` |
| 정지 (항상) | `정지` | `Space` |
| 자동주차 끝(DONE/FAIL) → 대기 | `확인` | — |
| 비상 정지(ESTOP) 해제 | `비상 정지 해제` | — |

- 자동주차 목표는 **지금 차 위치·방향 기준** 좌표다 (판단 설계: 시작 자세가 원점, 앞쪽이 +X, 왼쪽이 +Y, 2 m 이내).
- `카메라 인지`: 판단 run_hw가 `--perception`으로 실행돼 카메라로 주차칸을 찾는다. 차는 **주차칸이 카메라에 보이는 곳(앞 40~80 cm쯤)에 세워둔 상태**에서 시작한다. 못 찾으면 움직이지 않고 FAIL "주차칸을 찾지 못함".
- `직접 입력`: 인지 없이 목표를 손으로 준다 (판단 단독 시험용).
- 손을 떼거나, 브라우저를 닫거나, 화면을 내리면 바로 0 속도를 보낸다. Mega도 200 ms 동안 명령이 없으면 선다.
- 최고 속도 0.3 m/s (`VMAX_MM_S`). 조작은 먼저 접속한 화면 하나만 가능하다.

## 화면 상태

| 상태 | 뜻 |
|---|---|
| `NO_BRIDGE` | mcu_bridge가 안 떠 있음 |
| `NO_MEGA` | 브리지는 있는데 Mega 상태 보고가 안 옴 |
| `STANDBY` | 대기. 수동 모드나 자동주차 시작 가능 |
| `MANUAL` | 수동 주행 중 |
| `AUTO` | 판단(run_hw)이 자동주차 중. 정지만 가능 |
| `DONE` / `FAIL` | 자동주차 결과. `확인`을 누르면 STANDBY |
| `ESTOP` | Mega 비상 정지 (AEB, 통신 두절 등). `비상 정지 해제` 필요 |

## 환경변수

| 이름 | 기본값 | 용도 |
|---|---|---|
| `BRIDGE_HOST`, `BRIDGE_PORT` | `127.0.0.1`, `5000` | mcu_bridge 주소 |
| `PARKING_NAV_DIR` | `~/rccar/parking_nav` | 판단 코드 폴더 (`src/parking_nav/run_hw.py`가 있어야 자동주차 버튼이 켜짐) |
| `PERCEPTION_DIR` | `~/rccar/perception` | 인지 코드 폴더 (`perceive.py`가 있어야 `카메라 인지` 선택 가능) |
| `MANUAL_MODE` | `direct` | `core`면 예전 ZeroMQ 구조 |
