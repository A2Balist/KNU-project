"""실차 실행 CLI: mcu_bridge(제어 파트)에 붙어 자동주차를 수행.

전제: 라즈베리 파이에서 mcu_bridge가 이미 떠 있어야 한다 (mega_pi/pi/).

    # 카메라 인지로 목표를 찾음 (인지 코드: ~/rccar/perception)
    PYTHONPATH=src python -m parking_nav.run_hw --host 127.0.0.1 --perception

    # 목표를 직접 줌 (인지 없이 시험)
    PYTHONPATH=src python -m parking_nav.run_hw --host 127.0.0.1 \
        --target 1.0 0.5 --phi 30

    # 상단 라이다도 지도에 씀 (인지 폴더의 lidar.py, lidar.yaml)
    PYTHONPATH=src python -m parking_nav.run_hw --host 127.0.0.1 --perception --lidar

--lidar: 라이다가 본 키 큰 장애물을 초음파 지도에 더한다. 라이다를 못 열면 알리고 초음파만으로 진행.

--perception 순서: 카메라 열기 → 정지 상태에서 주차칸 검출(여러 번 찍어 합침) → 카메라 닫기
→ mcu_bridge 연결 → 주행. 주차칸을 못 찾으면 브리지에 붙지 않고 "실패"로 끝난다.
"""

from __future__ import annotations

import argparse
import math
import os
import sys
from pathlib import Path

from .hw.mcu_bridge import BridgeConfig, McuBridgeCar
from .interfaces import MoveResult  # noqa: F401
from .navigator import Navigator, NavParams
from .perception import (
    ParkingPerceptor,
    StubPerceptor,
    TargetNotFound,
    open_camera_detector,
    open_lidar,
)

DEFAULT_PERCEPTION_DIR = os.environ.get(
    "PERCEPTION_DIR", str(Path.home() / "rccar" / "perception")
)
TARGET_LIMIT_M = 2.0  # 설계: 목표는 시작점 반경 2 m 이내


def detect_with_camera(args) -> StubPerceptor | None:
    """카메라로 목표를 한 번 정해 고정 목표(StubPerceptor)로 돌려준다. 못 찾으면 None."""
    print(f"인지: 카메라 여는 중 ({args.perception_dir})")
    detect, close = open_camera_detector(args.perception_dir, choose=args.choose)
    try:
        perceptor = ParkingPerceptor(
            detect,
            angle_convention="robot",  # 인지 수정본: 각도가 이미 차량 좌표계(CCW)
            samples=args.samples,
            tries=args.tries,
            log=print,
        )
        try:
            t = perceptor.detect_target()
        except TargetNotFound as e:
            print(f"실패 ({e})")
            return None
    finally:
        close()  # 주행 중에는 카메라를 잡고 있지 않음

    size = ""
    if t.slot_len_m and t.slot_wid_m:
        size = f" 크기={t.slot_len_m * 100:.0f}x{t.slot_wid_m * 100:.0f}cm"
    print(f"인지 결과: 중심=({t.x_m:.3f},{t.y_m:.3f}) m 축={t.phi_deg:.1f}°{size}")
    if math.hypot(t.x_m, t.y_m) > TARGET_LIMIT_M:
        print(f"실패 (인지 목표가 {TARGET_LIMIT_M} m 밖)")
        return None
    return StubPerceptor(t.x_m, t.y_m, t.phi_deg,
                         t.slot_len_m or 0.30, t.slot_wid_m or 0.24)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="실차 자동주차 실행 (mcu_bridge)")
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=5000)
    src = parser.add_mutually_exclusive_group(required=True)
    src.add_argument("--perception", action="store_true",
                     help="카메라 인지로 주차칸을 찾아 목표로 사용")
    src.add_argument("--target", nargs=2, type=float, metavar=("X", "Y"),
                     help="목표 직접 입력 (m, X 전방 / Y 왼쪽)")
    parser.add_argument("--phi", type=float, default=0.0, help="--target과 함께: 축 각도 (deg, CCW)")
    parser.add_argument("--perception-dir", default=DEFAULT_PERCEPTION_DIR,
                        help="인지 코드 폴더 (perceive.py 위치)")
    parser.add_argument("--choose", choices=("score", "nearest"), default="score",
                        help="칸이 여러 개일 때: score=테두리 점수 최고, nearest=가장 가까운 칸")
    parser.add_argument("--samples", type=int, default=3, help="합칠 검출 개수")
    parser.add_argument("--tries", type=int, default=10, help="최대 촬영 횟수")
    parser.add_argument("--budget", type=int, default=40)
    # 제자리 회전 충돌 검사용 실차 크기 (차 중심 = 앞뒤 바퀴 축 사이 가운데, m). 2026-12-04
    # 실측 전체 길이 30 cm(카메라 막대·전선 포함), 폭 15 cm → 중심이 가운데라고 보고 앞 15 / 뒤 15 / 옆 7.5
    parser.add_argument("--body-front", type=float, default=0.15, help="차 중심 → 가장 앞 끝 (m)")
    parser.add_argument("--body-rear", type=float, default=0.15, help="차 중심 → 가장 뒤 끝 (m)")
    parser.add_argument("--body-half-wid", type=float, default=0.075, help="차 중심 → 옆 끝 (m)")
    # 12-04 깊이 보정 4.5 cm → 12-05 0 (PR-16) → 12-08 실차 반복 시험에서 늘 약 9 cm 덜 들어가 6 cm로 확정
    parser.add_argument("--park-offset", type=float, default=0.06,
                        help="칸 안쪽으로 더 들어갈 거리 (m, + = 더 후진)")
    parser.add_argument("--lidar", action="store_true",
                        help="상단 라이다가 본 장애물도 지도에 넣음 (못 열면 초음파만)")
    # AEB-L1 (판단 TTC 긴급 제동, DEC-F-05/06) — 12-05 추가
    parser.add_argument("--no-ttc", action="store_true", help="판단 AEB-L1(TTC 제동) 끄기")
    parser.add_argument("--ttc", type=float, default=1.0, help="AEB-L1 TTC 임계값 (s)")
    args = parser.parse_args(argv)

    if args.perception:
        try:
            perceptor = detect_with_camera(args)
        except Exception as e:  # noqa: BLE001 - 카메라/인지 코드 오류는 한 줄로 보고
            print(f"오류: 인지 실행 실패 ({type(e).__name__}: {e})")
            return 2
        if perceptor is None:
            return 1
    else:
        perceptor = StubPerceptor(args.target[0], args.target[1], args.phi)

    lidar = None
    if args.lidar:
        try:
            lidar = open_lidar(args.perception_dir, log=print)
            print(f"라이다: 연결 ({lidar.port}) → 키 큰 장애물도 지도에 넣음")
        except Exception as e:  # noqa: BLE001 - 라이다 없이도 주차는 진행
            print(f"라이다 못 씀 ({type(e).__name__}: {e}) → 초음파만으로 진행")
            lidar = None

    car = McuBridgeCar(BridgeConfig(host=args.host, port=args.port,
                                    ttc_enable=not args.no_ttc, ttc_s=args.ttc), log=print)
    try:
        print(f"연결: {args.host}:{args.port} | Mega 모드: {car.mode}")
        extra = {"obstacle_source": lidar} if lidar is not None else {}   # 라이다 없으면 예전과 같은 호출
        params = NavParams(budget=args.budget, body_front_m=args.body_front,
                           body_rear_m=args.body_rear, body_half_wid_m=args.body_half_wid,
                           park_depth_offset_m=args.park_offset)
        nav = Navigator(car, perceptor, params, **extra)
        ok = nav.run()

        print("\n--- 명령 로그 ---")
        for line in nav.trace:
            print(line)
        print("\n--- 결과 ---")
        print("성공" if ok else f"실패 ({nav.fail_reason})")
        if nav.pose is not None:
            print(
                f"최종 자세(추정): ({nav.pose.x:.3f}, {nav.pose.y:.3f}, "
                f"{nav.pose.theta_deg:.1f}°)"
            )
        fb = car.last_feedback
        if fb is not None:
            print(f"마지막 done: result={fb.get('result')} reason={fb.get('reason')} "
                  f"actual_mm={fb.get('actual_mm')} actual_deg={fb.get('actual_deg')}")
        print(f" Mega odometry: {car.pose_report}")
        st = getattr(car, "ttc_stats", None) or {"checks": 0, "max_us": 0.0, "fired": 0}
        print(f" AEB-L1: {'켜짐' if not args.no_ttc else '꺼짐'} (TTC {args.ttc:.2f}s), "
              f"계산 {st['checks']}회, 최대 {st['max_us']:.0f} µs, 제동 {st['fired']}회")
        return 0 if ok else 1
    finally:
        car.close()  # brake 후 종료 (항상 멈춘 상태로 끝냄)
        if lidar is not None:
            lidar.close()


if __name__ == "__main__":
    sys.exit(main())
