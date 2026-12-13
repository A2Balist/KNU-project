# A-SPICE 프로세스 기반 소형 구동체 자동 주차 및 AEB 시스템 (5조)

바닥에 표시된 주차칸을 카메라로 찾아 장애물을 피해 후진 주차하고, 주행 중 장애물이 나타나면 스스로 멈추는 소형 구동체 시스템이다. A-SPICE(SYS.1~3, SWE.2~6, SUP.8~10, MAN.3·5) 테일러링에 따라 개발했다.

| 이름 | 담당 |
| --- | --- |
| 김정훈 | PM·시스템 통합 (프로세스 관리, 통신 브리지·웹 조작 통합) |
| 김건우 | 인지 (카메라 주차칸 검출, 카메라 보정, 2D 라이다) |
| 정성진 | 판단 (장애물 지도, 경로 계획, 진입 방향 선택, AEB-L1) |
| 신승빈 | 제어 (Mega 펌웨어, 이동·회전 제어, AEB-L0·E-STOP) |

## 구성

| 폴더 | 내용 | 실행 위치 |
| --- | --- | --- |
| `perception/` | 카메라 주차칸 검출(BEV), 카메라 보정·진단, 2D 라이다(YDLIDAR X4 PRO) | Raspberry Pi 4 |
| `parking_nav/` | 판단: 격자 지도, A* 경로, 진입 방향 선택·전환, 회전 충돌 검사, AEB-L1(TTC), 시뮬레이터 | Raspberry Pi 4 |
| `mega_pi/` | 제어: Mega 펌웨어(`rc_mega`), 통신 브리지(`mcu_bridge`), 점검 콘솔(`rc_console`), 시뮬레이터 | Arduino Mega 2560 / Pi |
| `manual_control/` | 웹 수동 조작·자동주차 시작(`manual_node`) | Raspberry Pi 4 |
| `docs/` | 요구사항, 설계서, 보고·발표 자료, 프로세스 기록(SUP.10·SUP.9·MAN.5) | |
| `tools/github_issues/` | 요구사항·CR·PR·RSK GitHub 이슈 등록 도구 | |

하드웨어: Raspberry Pi 4, Arduino Mega 2560, 어안 카메라, YDLIDAR X4 PRO, 초음파 US-100 ×2, MPU-6050, 4WD 엔코더 모터와 Yahboom 드라이버.

## 실행

```bash
# 1) 브리지 (Mega 연결, TCP 5000)
cd mega_pi/pi && make && ./mcu_bridge --verbose
# 2) 웹 서버 (http://<파이 IP>:8000) — 수동 조작, 자동주차 시작
source ~/rccar/.venv/bin/activate
cd manual_control/pi/manual_node && uvicorn manual_node:app --host 0.0.0.0 --port 8000
# 3) 자동주차만 직접 실행할 때
cd parking_nav && PYTHONPATH=src python -m parking_nav.run_hw --perception --lidar
# 점검 콘솔 (이동·회전·AEB 시험)
cd mega_pi/pi && ./rc_console
```

시험: `cd parking_nav && python -m pytest -q` (93개), `cd mega_pi/sim && ./run_all.sh`.

`perception/config.yaml`(카메라 보정)과 `perception/lidar.yaml`(라이다 방향)은 기본값이다. 실차 값은 각 파이에서 보정 도구로 만든 파일을 쓴다.

## 작업 이력과 추적

실차 통합 기간(2026-12-02 ~ 12-05)에는 파트 간에 zip으로 코드를 주고받았고, 2026-12-10에 이 저장소로 정리해 올렸다. 그래서 커밋 시각은 정리한 시각이고, 실제 작업일과 근거는 각 커밋 메시지와 아래 기록에 있다.

- 파트별 변경 기록: `parking_nav/docs/CHANGELOG_통합.md`(판단 1~9부), `perception/CHANGELOG.md`, `mega_pi/README.md`(설계서와 다른 점)
- 프로세스 기록: `docs/process/` — 변경 요청 CR-nn(SUP.10), 문제 PR-nn(SUP.9), 리스크 RSK-nn(MAN.5)
- GitHub 이슈 제목은 같은 ID로 시작한다 (예: `[CR-13] ...`). 커밋 메시지에도 같은 ID를 적는다.
