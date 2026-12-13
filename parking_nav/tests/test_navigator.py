"""Navigator + SimCar 통합 시나리오 테스트 (후진 주차 포함)."""

from parking_nav.geometry import angle_diff_deg, normalize_deg
from parking_nav.navigator import Navigator, NavParams
from parking_nav.perception import StubPerceptor
from parking_nav.sim.scenes import SCENES
from parking_nav.sim.simulator import SimCar


def run_scene(name: str, budget: int = 48):
    scene = SCENES[name]
    car = SimCar(scene.obstacles)
    tx, ty, phi = scene.target
    navigator = Navigator(
        car,
        StubPerceptor(tx, ty, phi, scene.slot_len_m, scene.slot_wid_m),
        NavParams(budget=budget),
    )
    ok = navigator.run()
    return ok, navigator, car


def assert_parked(car, scene, pos_tol=0.06):
    tx, ty, phi = scene.target
    assert (car.pose.x - tx) ** 2 + (car.pose.y - ty) ** 2 <= pos_tol**2, (
        f"최종 위치 이탈: ({car.pose.x:.3f}, {car.pose.y:.3f}) vs ({tx}, {ty})"
    )
    # 축 정렬: 머리 방향이 슬롯 축 (후진 진입 → 코가 입구 쪽)
    d = min(
        angle_diff_deg(car.pose.theta_deg, phi),
        angle_diff_deg(car.pose.theta_deg, normalize_deg(phi + 180.0)),
    )
    assert d <= 1.0, f"축 정렬 실패: θ={car.pose.theta_deg:.1f}° vs φ={phi:.1f}°"


def test_straight_scene_success():
    ok, nav, car = run_scene("straight")
    assert ok, f"실패 원인: {nav.fail_reason}\n" + "\n".join(nav.trace[-10:])
    assert_parked(car, SCENES['straight'])
    assert car.estop_count == 0


def test_gap_scene_success():
    ok, nav, car = run_scene("gap")
    assert ok, f"실패 원인: {nav.fail_reason}\n" + "\n".join(nav.trace[-10:])
    assert_parked(car, SCENES['gap'])
    assert car.estop_count == 0


def test_blocked_scene_fails():
    ok, nav, car = run_scene("blocked")
    assert ok is False
    assert nav.fail_reason is not None
    # 긴급정지로 실패했거나, 경로/탐사 소진/예산 초과로 실패해야 함 (정상 종료)
    assert ("긴급정지" in nav.fail_reason) or ("경로" in nav.fail_reason) or (
        "예산" in nav.fail_reason
    )


def test_corner_scene_success():
    ok, nav, car = run_scene("corner")
    assert ok, f"실패 원인: {nav.fail_reason}\n" + "\n".join(nav.trace[-15:])
    assert_parked(car, SCENES['corner'])


def test_wall_back_scene_success():
    """주차칸 바로 뒤에 벽이 있는 장면도 후진 진입으로 주차 성공해야 한다."""
    ok, nav, car = run_scene("wall_back")
    assert ok, f"실패 원인: {nav.fail_reason}\n" + "\n".join(nav.trace[-15:])
    assert_parked(car, SCENES['wall_back'])
    assert car.estop_count == 0
    # 진입 단계의 후진 명령이 실제로 있었는지
    assert any("후진 진입" in line for line in nav.trace)
