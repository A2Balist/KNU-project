"""상단 라이다 → 지도 (2026-12-03).

- 초음파가 못 보는 키 큰 장애물(예: 초음파 빔 높이보다 위로 튀어나온 물체)을 라이다가 보면 지도에 OCCUPIED로 들어가
  경로가 피해 감.
- 한 바퀴에만 튄 점은 무시, OUTSIDE 셀은 그대로, FREE는 쓰지 않음.
- 라이다가 고장 나도 초음파만으로 주차는 계속.
"""

import math

from parking_nav.geometry import Pose
from parking_nav.grid_map import Cell, GridMap
from parking_nav.lidar_map import mark_lidar_obstacles
from parking_nav.navigator import Navigator, NavParams
from parking_nav.perception import StubPerceptor
from parking_nav.sim.scenes import box
from parking_nav.sim.simulator import SimCar


# --------------------------------------------------------------------------- 지도 반영 단위 시험

def _grid():
    g = GridMap((-1.0, -1.0, 1.0, 1.0), 0.05)
    g.set_outside_k((-0.9, -0.9, 0.9, 0.9))
    return g


def test_marks_only_cells_seen_in_enough_scans():
    g = _grid()
    pose = Pose(0.0, 0.0, 0.0)
    pole = [(0.52, 0.02), (0.53, 0.03)]
    spike = [(-0.4, 0.4)]                                   # 한 바퀴에만 튄 점
    n, new = mark_lidar_obstacles(g, pose, [pole + spike, pole], min_scans=2, inflation_cells=1)
    assert n == 5 and new == 1
    assert g.state(g.cell_of(0.525, 0.025)) == Cell.OCCUPIED
    assert g.state(g.cell_of(-0.4, 0.4)) == Cell.UNKNOWN
    assert g.state(g.cell_of(0.575, 0.025)) == Cell.INFLATED   # 옆 셀 = 버퍼
    # 같은 걸 다시 봐도 새 셀 없음 (version 그대로 → 정체 감지 유지)
    v = g.version
    assert mark_lidar_obstacles(g, pose, [pole, pole], 2, 1)[1] == 0
    assert g.version == v


def test_pose_transform_and_no_free_marking():
    g = _grid()
    pose = Pose(0.2, -0.1, 90.0)                            # 왼쪽(+Y)을 보고 있음
    n, new = mark_lidar_obstacles(g, pose, [[(0.4, 0.0)], [(0.4, 0.0)]], 2, 0)
    assert new == 1
    assert g.state(g.cell_of(0.2, 0.3)) == Cell.OCCUPIED    # 차 앞 40 cm = 세계 (0.2, 0.3)
    assert g.state(g.cell_of(0.2, 0.1)) == Cell.UNKNOWN     # 사이를 FREE로 만들지 않음
    assert sum(1 for v in g.grid.flat if v == int(Cell.FREE)) == 0


def test_outside_untouched_and_free_overwritten():
    g = _grid()
    pose = Pose(0.0, 0.0, 0.0)
    out = (0.97, 0.0)                                       # K 밖
    c_free = g.cell_of(0.3, 0.3)
    g.set_cell(*c_free, Cell.FREE)                          # 초음파가 FREE로 본 셀 (초음파 높이에서는 빔)
    mark_lidar_obstacles(g, pose, [[out, (0.3, 0.3)]] * 2, 2, 1)
    assert g.state(g.cell_of(*out)) == Cell.OUTSIDE
    assert g.state(c_free) == Cell.OCCUPIED                 # 키 큰 물체는 라이다가 우선


# --------------------------------------------------------------------------- 주행 시험

def _ray(ox, oy, ang, segs):
    ux, uy = math.cos(ang), math.sin(ang)
    best = None
    for (ax, ay), (bx, by) in segs:
        wx, wy = bx - ax, by - ay
        det = ux * wy - uy * wx
        if abs(det) < 1e-12:
            continue
        t = ((ax - ox) * wy - (ay - oy) * wx) / det
        s = ((ax - ox) * uy - (ay - oy) * ux) / det
        if t > 1e-6 and 0 <= s <= 1 and (best is None or t < best):
            best = t
    return best


class SimLidar:
    """차 위 라이다 흉내: 실제 차 자세에서 1° 간격 레이, 차량 좌표 점 반환."""

    min_scans = 2

    def __init__(self, car, segs, max_m=1.5, fail=False):
        self.car, self.segs, self.max_m, self.fail = car, segs, max_m, fail
        self.calls = 0

    def read_obstacle_scans(self):
        self.calls += 1
        if self.fail:
            raise RuntimeError("USB 뽑힘")
        p = self.car.pose
        pts = []
        for k in range(360):
            a = math.radians(p.theta_deg + k)
            d = _ray(p.x, p.y, a, self.segs)
            if d is not None and 0.12 <= d <= self.max_m:
                wx, wy = p.x + d * math.cos(a), p.y + d * math.sin(a)
                c, s = math.cos(math.radians(-p.theta_deg)), math.sin(math.radians(-p.theta_deg))
                dx, dy = wx - p.x, wy - p.y
                pts.append((c * dx - s * dy, s * dx + c * dy))
        return [pts, list(pts)]


class TrackCar(SimCar):
    def __init__(self, segs):
        super().__init__(segs)
        self.path = [(0.0, 0.0)]

    def move(self, d, v):
        r = super().move(d, v)
        self.path.append((self.pose.x, self.pose.y))
        return r


def _min_clearance(path, x0, y0, x1, y1):
    """경로(차 중심) ↔ 사각형 최소 거리 (1 cm 간격 샘플)."""
    best = 9.0
    for (ax, ay), (bx, by) in zip(path, path[1:]):
        n = max(1, int(math.hypot(bx - ax, by - ay) / 0.01))
        for i in range(n + 1):
            x, y = ax + (bx - ax) * i / n, ay + (by - ay) * i / n
            dx = max(x0 - x, 0.0, x - x1)
            dy = max(y0 - y, 0.0, y - y1)
            best = min(best, math.hypot(dx, dy))
    return best


TARGET = (1.2, 0.6, 30.0)
POLE = (0.66, 0.035, 0.71, 0.085)        # 라이다 없을 때 경로 위 (12-04 지름길 경로 기준) (초음파는 못 보는 키 큰 물체)


def _run(lidar_segs=None, fail=False):
    car = TrackCar([])                    # 초음파 장면은 비어 있음 → 초음파는 기둥을 못 봄
    lid = SimLidar(car, lidar_segs, fail=fail) if lidar_segs is not None else None
    nav = Navigator(car, StubPerceptor(*TARGET), NavParams(budget=48), obstacle_source=lid)
    ok = nav.run()
    return ok, nav, car, lid


def test_without_lidar_path_goes_through_pole():
    """기준: 라이다가 없으면 직선 경로가 기둥을 지나감 (이 시험 장면이 의미 있다는 확인)."""
    ok, nav, car, _ = _run()
    assert ok, nav.fail_reason
    assert _min_clearance(car.path, *POLE) < 0.03


def test_lidar_pole_is_avoided_and_still_parks():
    ok, nav, car, lid = _run(box(*POLE))
    assert ok, f"{nav.fail_reason}\n" + "\n".join(nav.trace[-15:])
    assert lid.calls >= 2
    assert any("라이다:" in t and "새 장애물 셀" in t for t in nav.trace)
    # 차 폭 반(7.5 cm)보다 넓게 비켜 감
    assert _min_clearance(car.path, *POLE) >= 0.075, _min_clearance(car.path, *POLE)
    tx, ty, _ = TARGET
    assert math.hypot(car.pose.x - tx, car.pose.y - ty) <= 0.06


def test_lidar_failure_falls_back_to_sonar():
    ok, nav, car, lid = _run([], fail=True)
    assert ok, nav.fail_reason
    assert lid.calls == 3                                   # 3번 실패 후 끔
    assert any("라이다 끔" in t for t in nav.trace)


def test_no_lidar_same_as_before():
    """obstacle_source를 안 주면 예전 Navigator와 같은 명령 순서."""
    car1, car2 = SimCar([]), SimCar([])
    n1 = Navigator(car1, StubPerceptor(*TARGET), NavParams(budget=48))
    n2 = Navigator(car2, StubPerceptor(*TARGET), NavParams(budget=48), obstacle_source=None)
    assert n1.run() and n2.run()
    assert n1.trace == n2.trace


def test_run_hw_lidar_wiring(monkeypatch):
    """run_hw --lidar: 라이다를 열어 Navigator에 넘기고, 끝나면 닫는다. 못 열면 초음파만으로 진행."""
    from parking_nav import run_hw
    from parking_nav.hw.fake_bridge import FakeBridgeServer

    class FakeLid:
        port = "/dev/serial/by-id/fake"
        min_scans = 2

        def __init__(self):
            self.reads = 0
            self.closed = False

        def read_obstacle_scans(self):
            self.reads += 1
            return [[(0.9, 0.9)], [(0.9, 0.9)]]

        def close(self):
            self.closed = True

    lid = FakeLid()
    monkeypatch.setattr(run_hw, "open_lidar", lambda d, log=print: lid)
    srv = FakeBridgeServer(sonar_front_mm=9999.0, sonar_rear_mm=9999.0)
    try:
        rc = run_hw.main(["--host", srv.host, "--port", str(srv.port),
                          "--target", "0.6", "0.0", "--phi", "90", "--lidar"])
    finally:
        srv.stop()
    assert rc == 0 and lid.reads >= 3 and lid.closed

    def boom(d, log=print):
        raise RuntimeError("라이다 포트를 못 찾음")

    monkeypatch.setattr(run_hw, "open_lidar", boom)
    srv = FakeBridgeServer(sonar_front_mm=9999.0, sonar_rear_mm=9999.0)
    try:
        rc = run_hw.main(["--host", srv.host, "--port", str(srv.port),
                          "--target", "0.6", "0.0", "--phi", "90", "--lidar"])
    finally:
        srv.stop()
    assert rc == 0
