#!/bin/bash
# 요구사항 시험 프로그램 만들기 (PC·라즈베리 파이 리눅스, g++ 필요)
# 사용: cd mega_pi/sim && bash build.sh && bash run_all.sh > result.txt
set -e
cd "$(dirname "$0")"
g++ -O1 -g -std=gnu++17 -Iinclude -I../rc_mega -Wall -Wno-unused-function -Wno-unused-variable \
    -DFW_INO='"../rc_mega/rc_mega.ino"' -o simtest fw.cpp simcore.cpp tests.cpp
echo "simtest 만듦"
