"""실측 방향 동기화 테스트 (2026-12-02 실차 실패 재현).

실차: 직진 중 방향이 몇 도 틀어짐(자이로에는 보임). 어댑터는 실측 방향 기준으로 회전 상대각을 계산하는데
navigator 자세는 명령값만 따라가 두 값이 벌어짐 → 어댑터가 0°에 가까운 회전을 보내고 차는 안 돎 →
같은 회전을 예산(40)이 다할 때까지 반복 ("회전 → -45.0° (이전 -48.7°)" x 35).
"""

import time

import pytest

from parking_nav.geometry import normalize_deg
from parking_nav.hw.fake_bridge import FakeBridgeServer
from parking_nav.hw.mcu_bridge import BridgeConfig, McuBridgeCar
from parking_nav.interfaces import MoveResult
from parking_nav.navigator import Navigator, NavParams
from parking_nav.perception import StubPerceptor
from parking_nav.sim.simulator import SimCar


class HwLikeCar(SimCar):
    """실차 흉내.

    - heading_deg: 실측 방향 (자이로)
    - move: 한 번마다 방향이 drift만큼 틀어짐
    - rotate: 실측 방향 기준 상대각 (0.1° 단위). floor 이하는 Mega가 안 돎(조기 정지+허용 오차),
      나머지는 overshoot 배만큼 돎 (지나침은 되돌리지 않음)
    """

    def __init__(self, drift=0.0, floor=2.0, overshoot=1.12):
        super().__init__([])
        self.drift, self.floor, self.overshoot = drift, floor, overshoot
        self.last_feedback = None
        self.rotate_cmds = []

    @property
    def heading_deg(self):
        return self.pose.theta_deg

    def move(self, d, v):
        r = super().move(d, v)
        self.pose.theta_deg = normalize_deg(self.pose.theta_deg + self.drift)
        self.last_feedback = {"actual_mm": d * 1000.0, "actual_deg": None}
        return r

    def rotate(self, target, rate):
        delta = round(normalize_deg(target - self.pose.theta_deg), 1)
        self.rotate_cmds.append(delta)
        actual = 0.0 if abs(delta) <= self.floor else delta * self.overshoot
        self.pose.theta_deg = normalize_deg(self.pose.theta_deg + actual)
        self.last_feedback = {"actual_mm": None, "actual_deg": actual}
        return MoveResult.COMPLETED


TARGETS = [(0.58, 0.01, 96.1), (0.6, 0.1, 30.0), (0.5, -0.2, 120.0), (0.7, 0.0, 0.0)]


@pytest.mark.parametrize("target", TARGETS)
@pytest.mark.parametrize("drift", [-3.5, 2.0])
@pytest.mark.parametrize("floor", [2.0, 4.5])
def test_parks_despite_heading_drift(target, drift, floor):
    car = HwLikeCar(drift=drift, floor=floor)
    nav = Navigator(car, StubPerceptor(*target), NavParams(budget=40))
    ok = nav.run()
    assert ok, f"{nav.fail_reason}\n" + "\n".join(nav.trace[-12:])
    tx, ty, _ = target
    assert ((car.pose.x - tx) ** 2 + (car.pose.y - ty) ** 2) ** 0.5 <= 0.05
    # 실제 차 방향이 슬롯 축(둘 중 하나)에 맞아야 함 (예전엔 자세 추정만 맞고 실제는 13°까지 틀어짐)
    axis = nav.axis_deg
    assert abs(normalize_deg(car.pose.theta_deg - axis)) <= max(5.0, floor + 1.0)
    # 같은 '안 도는' 회전을 반복하지 않음
    assert sum(1 for d in car.rotate_cmds if abs(d) <= floor) <= 2


def test_real_failure_case_no_longer_loops():
    """실차 로그와 같은 목표 (0.58, 0.01, 96.1°)."""
    car = HwLikeCar(drift=-3.5, floor=4.0)
    nav = Navigator(car, StubPerceptor(0.58, 0.01, 96.1), NavParams(budget=40))
    assert nav.run(), nav.fail_reason
    assert nav.budget < 25


def test_car_that_cannot_rotate_fails_fast():
    car = HwLikeCar(floor=999.0)
    nav = Navigator(car, StubPerceptor(0.6, 0.3, 30.0), NavParams(budget=40))
    assert not nav.run()
    assert "회전 명령에 차가 돌지 않음" in nav.fail_reason
    assert nav.budget <= 6   # 예산 40을 다 쓰지 않음


def test_sim_without_heading_unchanged():
    """heading_deg가 없는 SimCar는 예전과 같은 결과."""
    car = SimCar([])
    nav = Navigator(car, StubPerceptor(0.6, 0.1, 30.0), NavParams(budget=40))
    assert nav.run()
    assert ((car.pose.x - 0.6) ** 2 + (car.pose.y - 0.1) ** 2) ** 0.5 <= 0.05


def test_adapter_heading_follows_tel_yaw_and_drift():
    """McuBridgeCar.heading_deg = tel yaw (세션 시작 기준), 직진 drift도 반영, 회전 이중 계산 없음."""
    srv = FakeBridgeServer(sonar_front_mm=9999.0, sonar_rear_mm=9999.0, move_yaw_drift_deg=-3.0)
    try:
        car = McuBridgeCar(BridgeConfig(host=srv.host, port=srv.port, boot_timeout=3.0), log=lambda s: None)
        deadline = time.monotonic() + 3.0
        while car.heading_deg is None and time.monotonic() < deadline:
            time.sleep(0.02)
        assert car.heading_deg == pytest.approx(0.0)
        assert car.move(0.2, 0.15) == MoveResult.COMPLETED
        assert car.heading_deg == pytest.approx(-3.0)
        # 목표 45°: 실측 -3°에서 48° 회전 명령 → 가짜 Mega는 +1° 더 돎 → 46°
        assert car.rotate(45.0, 45.0) == MoveResult.COMPLETED
        assert car.heading_deg == pytest.approx(46.0)
        car.close()
    finally:
        srv.stop()


def test_navigator_over_fake_bridge_with_drift():
    srv = FakeBridgeServer(sonar_front_mm=9999.0, sonar_rear_mm=9999.0, move_yaw_drift_deg=-3.0)
    try:
        car = McuBridgeCar(BridgeConfig(host=srv.host, port=srv.port, boot_timeout=3.0), log=lambda s: None)
        nav = Navigator(car, StubPerceptor(0.58, 0.01, 96.1), NavParams(budget=40))
        ok = nav.run()
        car.close()
        assert ok, f"{nav.fail_reason}\n" + "\n".join(nav.trace[-12:])
    finally:
        srv.stop()


class GlitchOnceCar(HwLikeCar):
    """후진 진입 첫 시도만 출발 전 초음파 오검출로 OBSTACLE 거부 (2026-12-02 실차 [22])."""

    def __init__(self, **kw):
        super().__init__(**kw)
        self.refused = 0

    def move(self, d, v):
        if d < 0 and self.refused == 0:
            self.refused += 1
            self.last_refused_code = "OBSTACLE"
            return MoveResult.REFUSED
        return super().move(d, v)


def test_parking_move_retries_once_after_sonar_glitch():
    car = GlitchOnceCar(drift=0.0, floor=2.0)
    nav = Navigator(car, StubPerceptor(0.53, 0.0, 91.5), NavParams(budget=40))
    assert nav.run(), nav.fail_reason
    assert car.refused == 1
    assert any("한 번 더 시도" in line for line in nav.trace)


def test_travel_uses_loose_rotation_tolerance_but_tracks_true_position():
    """진입점까지는 6° 안 오차를 받아들이되, 위치는 실제로 간 방향으로 계산해야 함."""
    class Off5(HwLikeCar):
        def rotate(self, target, rate):   # 20° 넘는 회전은 정확히 5° 지나침 (travel 허용 6° 안)
            delta = round(normalize_deg(target - self.pose.theta_deg), 1)
            self.rotate_cmds.append(delta)
            moved = 0.0 if abs(delta) <= self.floor else delta + (5.0 if delta > 0 else -5.0) * (abs(delta) >= 20)
            self.pose.theta_deg = normalize_deg(self.pose.theta_deg + moved)
            self.last_feedback = {"actual_mm": None, "actual_deg": moved}
            return MoveResult.COMPLETED

    car = Off5(drift=0.0, floor=2.0)
    nav = Navigator(car, StubPerceptor(0.6, 0.1, 30.0), NavParams(budget=40))
    assert nav.run(), nav.fail_reason
    assert ((car.pose.x - 0.6) ** 2 + (car.pose.y - 0.1) ** 2) ** 0.5 <= 0.05
