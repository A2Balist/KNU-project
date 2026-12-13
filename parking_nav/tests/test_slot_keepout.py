"""칸을 밟지 않고 진입점까지 (2026-12-04).

실차에서 차가 칸 위를 지나 반대편으로 빠져나간 뒤 후진해 들어갔음. 사람처럼 칸 밖으로 돌아서 진입점에 서게:
1) 진입점까지 경로 계획에서 '차 중심이 오면 차체가 칸에 닿을 수 있는 셀'(칸 + 차 반대각선) 비용을 크게
   (돌아갈 길이 없으면 그때만 지나감),
2) 입구는 칸을 돌아가는 실제 거리로 고름,
3) 45° 격자 경로가 계단처럼 꺾이면 막힌 게 없는 범위에서 비스듬히 한 번에 (회전 명령 줄임).
"""

import math
import random

from parking_nav.geometry import normalize_deg
from parking_nav.navigator import Navigator, NavParams, _detour_length, _rect_poly, _segment_hits_poly
from parking_nav.perception import StubPerceptor
from parking_nav.sim.simulator import SimCar


def _rect(x, y, th, hl, hw):
    c, s = math.cos(math.radians(th)), math.sin(math.radians(th))
    return [(x + c * a - s * b, y + s * a + c * b) for a, b in ((hl, hw), (hl, -hw), (-hl, -hw), (-hl, hw))]


def _overlap(P, Q):
    for poly in (P, Q):
        for i in range(4):
            ax, ay = poly[i]
            bx, by = poly[(i + 1) % 4]
            nx, ny = -(by - ay), bx - ax
            p = [nx * x + ny * y for x, y in P]
            q = [nx * x + ny * y for x, y in Q]
            if max(p) <= min(q) + 1e-9 or max(q) <= min(p) + 1e-9:
                return False
    return True


class SlotWatchCar(SimCar):
    """진입 전(travel·align) 이동 중 차체(20x15)가 칸과 겹친 거리를 잼."""

    def __init__(self, slot):
        super().__init__([])
        self.slot = slot
        self.nav = None
        self.cross_m = 0.0

    @property
    def heading_deg(self):
        return self.pose.theta_deg

    def move(self, d, v):
        x0, y0, th = self.pose.x, self.pose.y, self.pose.theta_deg
        r = super().move(d, v)
        if self.nav._phase in ("travel", "align"):
            n = max(1, int(abs(d) / 0.01))
            for k in range(n + 1):
                x = x0 + (self.pose.x - x0) * k / n
                y = y0 + (self.pose.y - y0) * k / n
                if _overlap(_rect(x, y, th, 0.10, 0.075), self.slot):
                    self.cross_m += abs(d) / n
        self.last_feedback = {"actual_mm": d * 1000.0, "actual_deg": None}
        return r


def _run(t, L=0.26, W=0.18, **kw):
    tx, ty, phi = t
    car = SlotWatchCar(_rect(tx, ty, phi, L / 2, W / 2))
    nav = Navigator(car, StubPerceptor(tx, ty, phi, L, W), NavParams(budget=48, **kw))
    car.nav = nav
    ok = nav.run()
    return ok, nav, car


REAL = [(0.60, -0.07, 87.5), (0.683, -0.034, 103.8), (0.593, 0.015, 90.0)]   # 12-04 실차 칸들


def test_real_slots_parked_without_stepping_on_slot():
    for t in REAL:
        ok, nav, car = _run(t)
        assert ok, (t, nav.fail_reason)
        assert car.cross_m == 0.0, (t, car.cross_m, nav.trace)
        assert nav.budget <= 8, (t, nav.budget)          # 예전 7~14개


def test_old_behaviour_crossed_the_slot():
    """기준: 칸 비용·지름길을 끄면(예전 판단) 같은 칸에서 칸 위를 지나감 (이 시험이 의미 있다는 확인)."""
    crossed = 0
    for t in REAL:
        ok, nav, car = _run(t, slot_cost_mult=1.0, any_angle=False)
        assert ok
        crossed += car.cross_m > 0.05
    assert crossed >= 2


def test_random_slots_rarely_step_on_slot():
    rng = random.Random(3)
    ts = [(rng.uniform(0.5, 0.75), rng.uniform(-0.15, 0.15), rng.uniform(0, 180)) for _ in range(30)]
    res = [_run(t) for t in ts]
    assert all(ok for ok, _, _ in res)
    assert sum(car.cross_m > 0 for _, _, car in res) <= 2
    assert sum(nav.budget for _, nav, _ in res) / len(res) <= 6.0


def test_detour_geometry():
    sq = _rect_poly(0.5, 0.0, 0.0, 0.1, 0.1)       # (0.4~0.6, -0.1~0.1)
    assert _segment_hits_poly(sq, (0.0, 0.0), (1.0, 0.0))
    assert not _segment_hits_poly(sq, (0.0, 0.2), (1.0, 0.2))
    assert not _segment_hits_poly(sq, (0.0, 0.1), (1.0, 0.1))     # 경계만 스침
    straight = _detour_length((0.0, 0.2), (1.0, 0.2), sq)
    assert abs(straight - 1.0) < 1e-9
    around = _detour_length((0.0, 0.0), (1.0, 0.0), sq)
    assert around > 1.0 + 1e-3 and abs(around - (2 * math.hypot(0.4, 0.1) + 0.2)) < 1e-9


def test_park_depth_offset_goes_further_in():
    """park_depth_offset_m: 칸 중심보다 그만큼 더 후진해서 멈춤 (12-04 실차: 4~5 cm 덜 들어감)."""
    for t in REAL:
        ok0, nav0, car0 = _run(t)
        ok1, nav1, car1 = _run(t, park_depth_offset_m=0.045)
        assert ok0 and ok1, (nav0.fail_reason, nav1.fail_reason)
        ux, uy = math.cos(math.radians(nav1.axis_deg)), math.sin(math.radians(nav1.axis_deg))
        a0 = (car0.pose.x - t[0]) * ux + (car0.pose.y - t[1]) * uy
        a1 = (car1.pose.x - t[0]) * ux + (car1.pose.y - t[1]) * uy
        assert abs(a0) < 0.02
        assert abs(a1 + 0.045) < 0.02                       # 축 바깥쪽 기준 −4.5 cm = 칸 안쪽으로 더
        assert car1.cross_m == 0.0


def test_box_between_start_and_entry_picks_free_side_before_moving():
    """12-04 실차: 칸 정면 출발, 출발점과 왼쪽 입구 사이에 상자 → 상자와 칸 사이 좁은 틈에 들어가
    제자리 회전·비켜나기만 반복. 첫 측정에서 상자를 보고 출발 전에 오른쪽 입구로, 명령 적게."""
    from parking_nav.sim.scenes import box
    from test_lidar_map import SimLidar
    from test_rotation_clearance import RotTruthCar

    real = dict(body_front_m=0.15, body_rear_m=0.15, body_half_wid_m=0.075)
    for bx in [(0.23, 0.11, 0.35, 0.33), (0.40, 0.10, 0.52, 0.30)]:
        tall = box(*bx)
        car = RotTruthCar(tall, tall)
        nav = Navigator(car, StubPerceptor(0.68, 0.0, 90.0, 0.25, 0.16), NavParams(budget=40, **real),
                        obstacle_source=SimLidar(car, tall))
        assert nav.run(), nav.fail_reason
        assert any("입구 다시 고름" in t for t in nav.trace)
        assert nav.entry_point[1] < 0.0
        assert nav.budget <= 12 and car.rot_hits == 0
