"""처음 고른 입구가 막히면 칸 축 반대쪽 입구로 바꿔 다시 시도 (2026-12-04 실차 라이다 시험 2).

실차: 칸 (0.60, −0.07) 87.5°, 칸 왼쪽 약 40 cm에 상자 → 진입점(왼쪽) 앞이 막혀 탐사만 하다 '경로 없음'.
칸은 바닥에 그린 사각형이라 오른쪽 끝으로도 후진해서 들어갈 수 있다.
"""

from parking_nav.navigator import Navigator, NavParams
from parking_nav.perception import StubPerceptor
from parking_nav.sim.scenes import box

from test_lidar_map import SimLidar
from test_rotation_clearance import RotTruthCar

TARGET = (0.60, -0.07, 87.5)
REAL = dict(body_front_m=0.15, body_rear_m=0.15, body_half_wid_m=0.075)


def _run(tall, target=TARGET, budget=48):
    car = RotTruthCar(tall, tall)
    nav = Navigator(car, StubPerceptor(*target, 0.26, 0.18), NavParams(budget=budget, **REAL),
                    obstacle_source=SimLidar(car, tall))
    ok = nav.run()
    return ok, nav, car


def test_box_at_first_entry_switches_to_other_side_and_parks():
    for bx in [(0.52, 0.30, 0.66, 0.42), (0.55, 0.33, 0.69, 0.45), (0.50, 0.27, 0.64, 0.39)]:
        ok, nav, car = _run(box(*bx))
        assert ok, (bx, nav.fail_reason, nav.trace[-8:])
        # 첫 측정에서 상자를 보면 출발 전에 다시 고르고(입구 다시 고름), 못 봤으면 막힌 뒤 바꿈(입구 바꿈) — 둘 중 한 번
        assert sum(("입구 바꿈" in t) or ("입구 다시 고름" in t) for t in nav.trace) == 1
        assert nav.entry_point[1] < TARGET[1]                 # 오른쪽(−y) 입구로 들어감
        assert car.rot_hits == 0
        assert nav.budget <= 20
        assert ((car.pose.x - 0.60) ** 2 + (car.pose.y + 0.07) ** 2) ** 0.5 <= 0.05


def test_both_entries_blocked_fails_once_switched():
    tall = box(0.52, 0.30, 0.66, 0.42) + box(0.52, -0.56, 0.66, -0.44)
    ok, nav, car = _run(tall)
    assert not ok
    assert sum("입구 바꿈" in t for t in nav.trace) == 1     # 한 번만 바꿈
    assert car.rot_hits == 0


def test_no_obstacle_never_switches():
    ok, nav, car = _run([])
    assert ok
    assert not any("입구 바꿈" in t for t in nav.trace)
