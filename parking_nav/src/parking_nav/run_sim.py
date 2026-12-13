"""시뮬레이션 실행 CLI.

사용 예:
    PYTHONPATH=src python -m parking_nav.run_sim --scene gap
    PYTHONPATH=src python -m parking_nav.run_sim --list
"""

from __future__ import annotations

import argparse
import sys

from .interfaces import MoveResult  # noqa: F401  (추후 HW 어댑터 연결 시 사용)
from .navigator import Navigator, NavParams
from .perception import StubPerceptor
from .sim.scenes import SCENES
from .sim.simulator import SimCar


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="RC카 자동주차 경로 탐색 시뮬레이터")
    parser.add_argument("--scene", default="straight", help="장면 이름")
    parser.add_argument("--budget", type=int, default=48, help="명령 예산 N")
    parser.add_argument("--list", action="store_true", help="장면 목록 출력")
    parser.add_argument("--quiet", action="store_true", help="명령 로그 생략")
    args = parser.parse_args(argv)

    if args.list:
        for name, scene in SCENES.items():
            print(f"{name}: {scene.description}")
        return 0
    if args.scene not in SCENES:
        print(f"알 수 없는 장면: {args.scene} (--list 참고)")
        return 2

    scene = SCENES[args.scene]
    tx, ty, phi = scene.target
    car = SimCar(scene.obstacles)
    navigator = Navigator(
        car,
        StubPerceptor(tx, ty, phi, scene.slot_len_m, scene.slot_wid_m),
        NavParams(budget=args.budget),
    )

    print(f"장면: {scene.name} — {scene.description}")
    print(f"목표: ({tx:.2f}, {ty:.2f}) m, φ = {phi:.1f}°")
    ok = navigator.run()

    if not args.quiet:
        print("\n--- 명령 로그 ---")
        for line in navigator.trace:
            print(line)

    print("\n--- 결과 ---")
    print("성공" if ok else f"실패 ({navigator.fail_reason})")
    print(f"최종 자세: ({car.pose.x:.3f}, {car.pose.y:.3f}, {car.pose.theta_deg:.1f}°)")
    print(f"긴급정지 횟수: {car.estop_count}")
    print("\n--- 최종 지도 ---")
    print(navigator.map.render_ascii(pose=car.pose, target=(tx, ty)))
    print("(S=시작, C=RC카, D=목표, #=장애물, ' '=free, .=unknown, +=K 밖)")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
