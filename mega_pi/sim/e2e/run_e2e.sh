#!/bin/bash
# 끝에서 끝까지 시험 (리눅스·라즈베리 파이): 판단 모듈 흉내(파이썬) -> mcu_bridge -> 가상 시리얼 -> 시뮬레이션 Mega
# 사용: cd mega_pi/sim/e2e && bash run_e2e.sh
set -e
cd "$(dirname "$0")"
make -s -C ../../pi mcu_bridge
gcc -O2 -std=gnu11 -I../../pi -I../../rc_mega -c ../../pi/rc_link.c -o rc_link.o
g++ -O1 -std=gnu++17 -I../include -I.. -I../../pi -I../../rc_mega -w -DFW_INO='"../rc_mega/rc_mega.ino"' \
    -o megapty megapty.cpp ../fw.cpp ../simcore.cpp rc_link.o
set +e
python3 e2e.py ../../pi/mcu_bridge 5055; a=$?
echo; echo "== ACK만 사라지는 고장"
python3 e2e_dropack.py ../../pi/mcu_bridge 5056; b=$?
[ $a -eq 0 ] && [ $b -eq 0 ] && echo "끝에서 끝까지 시험 통과" || echo "실패가 있음"
