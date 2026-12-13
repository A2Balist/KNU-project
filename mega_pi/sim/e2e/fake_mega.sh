#!/bin/bash
# 판단 파트 시험용 (Mega 없이, 리눅스·라즈베리 파이): 시뮬레이션 Mega + 진짜 mcu_bridge를 띄워 둔다.
# 판단 모듈(core_node)은 실제 차와 똑같이 127.0.0.1:<포트>에 TCP로 붙어 JSON 한 줄씩 보내면 된다.
# 수동 제어 연동 문서 9장의 fake_bridge 대신 쓴다 (브리지는 mcu_bridge로 확정, 2026-12-02).
#
# 사용: cd mega_pi/sim/e2e && bash fake_mega.sh [포트=5000] [앞 벽 위치 mm=-1(벽 없음)]
#   예) bash fake_mega.sh 5000 1500    # 출발점에서 1.5 m 앞에 벽 (앞 초음파 값은 150 mm 작게 나옴). 전진하면 AEB가 걸림
#   - mcu_bridge를 --verbose로 띄워, 받은 drive의 값과 앞 drive와의 간격, done을 화면에 찍는다
#     (9장 확인 항목 2~4: drive 약 50 ms 간격, ±300 이내, 손을 떼거나 끊기면 0, 0)
#   - 상태(tel)는 판단 모듈이 받는 것과 같다. 다른 터미널에서 ../../pi/rc_console을 띄우면 보기 전용으로 붙어 함께 본다
#   - 끝낼 때 Ctrl+C
set -e
cd "$(dirname "$0")"
PORT=${1:-5000}
WALL=${2:--1}
LINK=/tmp/fake_mega
make -s -C ../../pi mcu_bridge
gcc -O2 -std=gnu11 -I../../pi -I../../rc_mega -c ../../pi/rc_link.c -o rc_link.o
g++ -O1 -std=gnu++17 -I../include -I.. -I../../pi -I../../rc_mega -w -DFW_INO='"../rc_mega/rc_mega.ino"' \
    -o megapty megapty.cpp ../fw.cpp ../simcore.cpp rc_link.o
./megapty "$LINK" "$WALL" 2>/tmp/fake_mega.log &
MEGA=$!
BR=
trap 'kill $MEGA $BR 2>/dev/null; rm -f "$LINK"' EXIT INT TERM
for i in $(seq 50); do [ -e "$LINK" ] && break; sleep 0.02; done
echo "시뮬레이션 Mega: $LINK (벽 ${WALL} mm, 시뮬레이터 안내는 /tmp/fake_mega.log)"
echo "판단 모듈은 127.0.0.1:$PORT 에 붙이세요. 2~3초 뒤 boot가 오고, 그 전 명령은 NO_MEGA입니다."
../../pi/mcu_bridge --serial "$LINK" --port "$PORT" --client-timeout 500 --verbose &
BR=$!
wait $BR
