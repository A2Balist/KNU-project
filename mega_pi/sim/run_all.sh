#!/bin/bash
# 모든 시나리오 실행 (요구사항별)
B=${1:-./simtest}
run() { echo; $B "$@"; }
run boot
run periods
run move 1000 200; run move 2000 400; run move 100 50; run move -1500 300; run move 2000 400 0.2
run rotate 90 45; run rotate -180 90; run rotate 30 15 1.0; run rotate 90 90 1.0; run rotate 90 90 2.2; run rotate 360 90 1.3 1.0 0.3
run preempt
run reverse_blocked
run aeb_resume a; run aeb_resume b; run aeb_resume c; run aeb_resume d; run aeb_resume e; run aeb_resume f; run aeb_resume h; run aeb_resume g
run manual a; run manual b; run manual c; run manual d; run manual e; run manual f; run manual g; run manual h
run accept; run obstacle; run sensor_dead; run no_imu
run latency 100
run hb
run overspeed
run heading 1.03 0; run heading 1.05 0.05
run gyrocal
run aeb 200; run aeb 400
run stale
run rotlag 0.2
run drv_config
run wheel_test
run mirror
run runaway_move
run runaway_test
run echo_open
run echo_open_moving
run slow_stop 0.5; run slow_stop 0.7
run param_guard
