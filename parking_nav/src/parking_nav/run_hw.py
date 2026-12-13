"""실차 실행 CLI: mcu_bridge(제어 파트)에 붙어 자동주차를 수행.

전제: 라즈베리 파이에서 mcu_bridge가 이미 떠 있어야 한다 (mega_pi/pi/).

    PYTHONPATH=src python -m parking_nav.run_hw --host 127.0.0.1 \
        --target 1.0 0.5 --phi 30

인지 모듈(detectParkingSpace) 연결 전에는 위처럼 목표를 직접 줄 수 있다.
연결되면 --perception으로 교체한다 (perception.ParkingPerceptor).
"""

from __future__ import annotations

import argparse
import sys

from .hw.mcu_bridge import BridgeConfig, McuBridgeCar
from .interfaces import MoveResult  # noqa: F401
from .navigator import Navigator, NavParams
from .perception import ParkingPerceptor, StubPerceptor


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="실차 자동주차 실행 (mcu_bridge)")
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=5000)
    # TODO: 인지 모듈 연결 후 --perception 루트로 교체
    parser.add_argument("--target", nargs=2, type=float, metavar=("X", "Y"))
    parser.add_argument("--phi", type=float, default=0.0)
    parser.add_argument("--budget", type=int, default=40)
    args = parser.parse_args(argv)

    if not args.target:
        print("오류: --target X Y 필요 (인지 모듈 연결 전 임시 입력)")
        return 2

    car = McuBridgeCar(BridgeConfig(host=args.host, port=args.port), log=print)
    try:
        print(f"연결: {args.host}:{args.port} | Mega 모드: {car.mode}")
        if args.target:
            perceptor = StubPerceptor(args.target[0], args.target[1], args.phi)
        else:  # pragma: no cover - 인지 연결 대비 틀만 유지
            perceptor = ParkingPerceptor()

        nav = Navigator(car, perceptor, NavParams(budget=args.budget))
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
        return 0 if ok else 1
    finally:
        car.close()  # brake 후 종료 (항상 멈춘 상태로 끝냄)


if __name__ == "__main__":
    sys.exit(main())
