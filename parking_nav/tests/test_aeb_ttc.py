"""판단 AEB-L1 (TTC 긴급 제동) — 2026-12-05.

요구사항: DEC-F-05 (장애물로 추돌 위험 계산), DEC-F-06 (위험 시 취소하고 긴급 제동),
DEC-NF-02 (계산 16.67 ms 이내), DEC-NF-03 (정지가 아닐 때 감시).
설계 5) AEB의 판단 경로: TTC ≤ 임계값 → 제동, 기동 취소 후 대기 → 장애물이 사라지면 재계획 후 진행.

- 이동 중 tel(20 ms)마다 진행 방향 초음파 거리 / 속도 = TTC. 임계값 이하가 2번 연속이면 brake.
- 계획한 정지점(남은 이동거리)보다 margin 안쪽에 있는 장애물만 위험 → 원래 있던 벽에는 반응 안 함.
- Mega AEB-L0(100 mm)보다 먼저 선다 (이중 안전).
"""

import threading
import time

import pytest

from parking_nav import run_hw
from parking_nav.hw.fake_bridge import FakeBridgeServer, Intruder
from parking_nav.hw.mcu_bridge import BridgeConfig, McuBridgeCar
from parking_nav.interfaces import MoveResult


def _car(srv, **kw):
    car = McuBridgeCar(BridgeConfig(host=srv.host, port=srv.port, boot_timeout=3.0, **kw), log=lambda s: None)
    deadline = time.monotonic() + 3.0
    while car._tel is None and time.monotonic() < deadline:
        time.sleep(0.02)
    return car


def test_ttc_brakes_before_mega_aeb():
    """100 mm 간 뒤 앞 25 cm에 장애물 → TTC로 먼저 섬. Mega AEB(100 mm)는 걸리지 않음."""
    srv = FakeBridgeServer(sonar_front_mm=9999.0, intruder=Intruder(100, 250, "front", None),
                           mega_aeb_mm=100.0, motion_scale=0.25, tel_period=0.005)
    try:
        car = _car(srv)
        assert car.move(0.5, 0.15) == MoveResult.AEB_STOPPED
        info = car.last_aeb
        assert info["sensor"] == "front"
        assert 100.0 < info["dist_mm"] <= 1.0 * 160 + 1     # TTC 1.0 s × 속도
        assert info["ttc_s"] <= 1.0
        assert abs(info["actual_mm"]) < 500
        assert car.last_feedback["reason"] == "BRAKE"         # brake의 done이 move 실측값을 덮지 않음
        assert srv.brakes >= 1 and srv.aeb_count == 0
        assert car.ttc_stats["max_us"] < 16670                # DEC-NF-02 (1/60 s)
        car.close()
    finally:
        srv.stop()


def test_without_ttc_mega_aeb_still_stops():
    """AEB-L1을 끄면 예전처럼 Mega AEB-L0가 세움 (ESTOPPED)."""
    srv = FakeBridgeServer(sonar_front_mm=9999.0, intruder=Intruder(100, 250, "front", None),
                           mega_aeb_mm=100.0, motion_scale=0.25, tel_period=0.005)
    try:
        car = _car(srv, ttc_enable=False)
        assert car.move(0.5, 0.15) == MoveResult.ESTOPPED
        assert srv.aeb_count == 1
        car.close()
    finally:
        srv.stop()


def test_no_brake_when_obstacle_is_beyond_planned_stop():
    """장애물이 계획한 정지점보다 충분히 멀면 (원래 있던 벽 등) 제동하지 않음."""
    srv = FakeBridgeServer(sonar_front_mm=9999.0, intruder=Intruder(50, 400, "front", None),
                           mega_aeb_mm=100.0, motion_scale=0.25, tel_period=0.005)
    try:
        car = _car(srv)
        assert car.move(0.2, 0.15) == MoveResult.COMPLETED     # 끝에서 25 cm 남음
        assert srv.brakes == 0
        car.close()
    finally:
        srv.stop()


def test_reverse_uses_rear_sonar():
    srv = FakeBridgeServer(sonar_rear_mm=9999.0, intruder=Intruder(100, 250, "rear", None),
                           mega_aeb_mm=100.0, motion_scale=0.25, tel_period=0.005)
    try:
        car = _car(srv)
        assert car.move(-0.5, 0.15) == MoveResult.AEB_STOPPED
        assert car.last_aeb["sensor"] == "rear" and srv.aeb_count == 0
        car.close()
    finally:
        srv.stop()


# --------------------------------------------------------------------------- 판정 규칙 단위 시험

class _Probe(McuBridgeCar):
    """소켓 없이 _ttc_check만 시험."""

    def __init__(self, **kw):  # noqa: D401 - 부모 초기화(연결) 건너뜀
        self.cfg = BridgeConfig(**kw)
        self._cond = threading.Condition()
        self._log = lambda s: None
        self.sent = []
        self.ttc_stats = {"checks": 0, "max_us": 0.0, "fired": 0}
        self.pend = {"ack": {"ok": True, "seq": 7}}
        self._active_move = {"id": 1, "pend": self.pend, "sign": 1, "target_mm": 500.0, "hits": 0, "fired": False}

    def _send(self, obj):
        self.sent.append(obj)


def _tel(front, v=150, cd=300, seq=7, rear=9999):
    return {"type": "tel", "front_mm": front, "rear_mm": rear, "v_mmps": v, "cmd_dist_mm": cd, "cmd_seq": seq}


def test_rule_needs_two_in_a_row():
    p = _Probe()
    p._ttc_check(_tel(100))          # 위험 1
    p._ttc_check(_tel(9999))         # 초음파 한 번 튐이었음 → 초기화
    p._ttc_check(_tel(100))          # 위험 1
    assert p.sent == []
    p._ttc_check(_tel(95))           # 위험 2 → 제동
    assert p.sent == [{"cmd": "brake"}] and p.pend["ttc"]["dist_mm"] == 95
    p._ttc_check(_tel(90))           # 한 번만 보냄
    assert len(p.sent) == 1


def test_rule_ignores_old_command_slow_and_far():
    p = _Probe()
    for t in (_tel(100, seq=6), _tel(100, seq=6),        # 이전 명령의 tel
              _tel(100, v=10), _tel(100, v=10),          # 거의 멈춤 (출발·정지 직전)
              _tel(300, cd=0), _tel(300, cd=0)):         # TTC 2 s
        p._ttc_check(t)
    assert p.sent == []
    # 남은 이동 10 mm인데 장애물 115 mm → 계획한 정지점 + 100 mm 밖 → 위험 아님 (TTC 0.77 s여도)
    for t in (_tel(115, cd=490), _tel(115, cd=490)):
        p._ttc_check(t)
    assert p.sent == []


# --------------------------------------------------------------------------- 판단 전체 (run_hw)

def test_run_hw_waits_for_obstacle_then_parks(capsys):
    """주행 중 끼어든 장애물에 TTC로 서고, 비키자 이어서 가서 주차 성공. Mega AEB는 안 걸림."""
    srv = FakeBridgeServer(sonar_front_mm=9999.0, sonar_rear_mm=9999.0,
                           intruder=Intruder(100, 250, "front", 0.6), mega_aeb_mm=100.0, motion_scale=0.25, tel_period=0.005)
    try:
        rc = run_hw.main(["--host", srv.host, "--port", str(srv.port),
                          "--target", "0.6", "0.0", "--phi", "90"])
    finally:
        srv.stop()
    out = capsys.readouterr().out
    assert rc == 0, out[-2000:]
    assert "AEB-L1 정지" in out and "이어서 진행" in out
    assert srv.aeb_count == 0
    assert "제동 1회" in out
