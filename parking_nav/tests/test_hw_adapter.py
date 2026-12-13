"""HW 어댑터(McuBridgeCar) ↔ 가짜 브리지 통합 테스트.

프로토콜 규격(mega_pi README)의 핵심 동작을 실차 없이 검증한다:
- move/rotate의 ack → done 완료 판정, done 실측값 노출
- Mega rotate(상대각) ↔ 판단 rotate 계약(절대각) 변환
- tel 구독으로 read_sonar
- MANUAL 모드 핸드셰이크 (brake → IDLE → 명령 수행)
- 실행 전 거부(OBSTACLE 등) → REFUSED, E-STOP(ABORT AEB) → ESTOPPED
"""

import time

from parking_nav.hw.fake_bridge import FakeBridgeServer, Faults
from parking_nav.hw.mcu_bridge import BridgeConfig, McuBridgeCar
from parking_nav.interfaces import MoveResult
from parking_nav.navigator import Navigator, NavParams
from parking_nav.perception import StubPerceptor
from parking_nav.sim.simulator import SimCar


def make_car(server: FakeBridgeServer) -> McuBridgeCar:
    return McuBridgeCar(
        BridgeConfig(host=server.host, port=server.port, boot_timeout=3.0),
        log=lambda s: None,
    )


def wait_tel(car: McuBridgeCar) -> None:
    """tel 첫 수신까지 대기 (테스트 안정화)."""
    deadline = time.monotonic() + 3.0
    while car._tel is None and time.monotonic() < deadline:
        time.sleep(0.05)


def test_move_rotate_and_sonar():
    srv = FakeBridgeServer(sonar_front_mm=750.0, sonar_rear_mm=9999.0)
    try:
        car = make_car(srv)
        wait_tel(car)
        assert car.mode in ("IDLE", "MANUAL")
        assert car.move(0.5, 0.15) == MoveResult.COMPLETED
        # done 실측값 노출 (가짜 브리지는 ±1mm 오차로 응답)
        assert car.last_feedback is not None
        assert car.last_feedback["result"] == "OK"
        assert 499 <= car.last_feedback["actual_mm"] <= 501
        # rotate 계약: 절대 목표각 → 두 번째는 상대 90도만 회전해야 함
        assert car.rotate(90.0, 45.0) == MoveResult.COMPLETED
        assert car.rotate(180.0, 45.0) == MoveResult.COMPLETED
        acks = car.last_feedback
        assert acks["actual_deg"] != 0
        # tel 구독: front 750mm, rear 9999(없음)
        front, rear = car.read_sonar()
        assert abs(front - 0.75) < 1e-9
        assert rear is None
        car.close()
    finally:
        srv.stop()


def test_manual_mode_handshake():
    # 차가 MANUAL이라는 시나리오: move 전에 brake로 해제되어야 한다
    srv = FakeBridgeServer(manual_mode=True)
    try:
        car = make_car(srv)
        assert car.move(0.3, 0.15) == MoveResult.COMPLETED
        assert car.mode == "IDLE"
        car.close()
    finally:
        srv.stop()


def test_move_refused_by_obstacle():
    srv = FakeBridgeServer(faults=Faults(refusal_codes=["OBSTACLE"]))
    try:
        car = make_car(srv)
        car.read_sonar()  # tel 확보 안정화
        time.sleep(0.15)
        assert car.move(0.3, 0.15) == MoveResult.REFUSED
        assert car.last_refused_code == "OBSTACLE"
        # 다음 명령은 정상 (거부 코드 1회 소진)
        assert car.move(0.3, 0.15) == MoveResult.COMPLETED
        car.close()
    finally:
        srv.stop()


def test_rotate_refused_by_busy_manual():
    srv = FakeBridgeServer(manual_mode=True)
    try:
        car = make_car(srv)
        # rotate도 _ensure_auto를 거친다 → 해제 후 정상 완료
        assert car.rotate(45.0, 45.0) == MoveResult.COMPLETED
        assert abs(car._heading_deg - 46.0) < 1e-9  # 실측 actual_deg 반영
        car.close()
    finally:
        srv.stop()


def test_estop_mapping():
    srv = FakeBridgeServer(faults=Faults(estop_after=1))
    try:
        car = make_car(srv)
        car.read_sonar()
        time.sleep(0.15)
        # 첫 motion 명령이 AEB로 ABORT → ESTOPPED
        assert car.move(0.3, 0.15) == MoveResult.ESTOPPED
        car.close()
    finally:
        srv.stop()


# --- navigator ↔ 거부 처리 연동 -------------------------------------------


class RefusingCar(SimCar):
    """처음 N회 move를 OBSTACLE 거부로 응답하는 시뮬레이터 래퍼."""

    def __init__(self, segments, refuse_first: int = 1):
        super().__init__(segments)
        self._refuse_first = refuse_first

    def move(self, distance_m: float, max_speed_mps: float) -> MoveResult:
        if self._refuse_first > 0:
            self._refuse_first -= 1
            self.last_refused_code = "OBSTACLE"
            return MoveResult.REFUSED
        return super().move(distance_m, max_speed_mps)


def test_navigator_replans_after_refusal():
    scene_ok = (1.0, 0.4, 0.0)
    car = RefusingCar([], refuse_first=2)
    nav = Navigator(
        car, StubPerceptor(*scene_ok), NavParams(budget=40)
    )
    ok = nav.run()
    assert ok, f"실패 원인: {nav.fail_reason}\n" + "\n".join(nav.trace[-10:])
    tx, ty, _ = scene_ok
    assert (car.pose.x - tx) ** 2 + (car.pose.y - ty) ** 2 <= 0.075**2
    # 거부 로그와 재계획 진행이 기록되어야 함
    assert any("명령 거부" in line for line in nav.trace)
