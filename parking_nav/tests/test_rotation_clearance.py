"""제자리 회전 충돌 검사 (2026-12-04 실차: 상자 옆에서 회전하다 앞쪽이 닿음).

- 회전 영역(차체가 쓸고 지나가는 곳)에 실측 장애물(라이다·초음파 점) 또는 지도 OCCUPIED가 있으면
  바로 돌지 않고, 지금 방향 그대로 앞/뒤로 비켜난 뒤 돈다. 비켜날 곳도 없으면
  travel 단계는 그 회전을 금지하고 재계획, 주차 단계는 '회전 공간 없음'으로 멈춘다 (닿는 것보다 낫다).
- 실측 점은 차량 좌표 그대로 써서 자세 추정이 틀려도 맞다.
"""

import math

from parking_nav.geometry import Pose, normalize_deg
from parking_nav.grid_map import Cell, GridMap
from parking_nav.interfaces import MoveResult
from parking_nav.navigator import Navigator, NavParams
from parking_nav.perception import StubPerceptor
from parking_nav.sim.scenes import box
from parking_nav.sim.simulator import SimCar

from test_lidar_map import SimLidar

BODY = (0.15, 0.10, 0.08)


def _rect(x, y, th, body=BODY):
    f, r, w = body
    c, s = math.cos(math.radians(th)), math.sin(math.radians(th))
    return [(x + c * a - s * b, y + s * a + c * b) for a, b in ((f, w), (f, -w), (-r, -w), (-r, w))]


def _inside(poly, p):
    sgn = None
    for i in range(4):
        a, b = poly[i], poly[(i + 1) % 4]
        cr = (b[0] - a[0]) * (p[1] - a[1]) - (b[1] - a[1]) * (p[0] - a[0])
        if sgn is None:
            sgn = cr > 0
        elif (cr > 0) != sgn:
            return False
    return True


def _cross(p1, p2, q1, q2):
    def o(a, b, c):
        return (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])
    return (o(q1, q2, p1) > 0) != (o(q1, q2, p2) > 0) and (o(p1, p2, q1) > 0) != (o(p1, p2, q2) > 0)


def _hits(poly, segs):
    for a, b in segs:
        if _inside(poly, a) or _inside(poly, b):
            return True
        if any(_cross(poly[i], poly[(i + 1) % 4], a, b) for i in range(4)):
            return True
    return False


class RotTruthCar(SimCar):
    """실제 기하로 회전 중 차체(BODY)가 장애물에 닿는지 기록. 자세 추정과 실제 위치를 어긋나게 할 수 있음."""

    def __init__(self, segs, tall):
        super().__init__(segs)
        self.tall = tall
        self.rot_hits = 0

    @property
    def heading_deg(self):
        return self.pose.theta_deg

    def rotate(self, target, rate):
        delta = normalize_deg(target - self.pose.theta_deg)
        th0 = self.pose.theta_deg
        n = int(abs(delta) / 2) + 2
        if any(_hits(_rect(self.pose.x, self.pose.y, th0 + delta * k / n), self.tall) for k in range(n + 1)):
            self.rot_hits += 1
        self.pose.theta_deg = normalize_deg(target)
        self.last_feedback = {"actual_mm": None, "actual_deg": delta}
        return MoveResult.COMPLETED

    def move(self, d, v):
        r = super().move(d, v)
        self.last_feedback = {"actual_mm": d * 1000.0, "actual_deg": None}
        return r


def _nav(car, target, lidar=None, **kw):
    params = NavParams(budget=48, body_front_m=BODY[0], body_rear_m=BODY[1], body_half_wid_m=BODY[2], **kw)
    return Navigator(car, StubPerceptor(*target, 0.26, 0.18), params, obstacle_source=lidar)


def _ready(nav, pose):
    """run() 없이 검사 함수만 쓰려고 지도·상태를 준비."""
    nav.map = GridMap((-1.0, -1.0, 1.0, 1.0), 0.05)
    nav.pose = pose
    nav._phase = "travel"
    nav._lidar_pts, nav._lidar_pose = [], None
    nav._sonar_pts, nav._sonar_pose = [], None


def test_check_uses_measured_points_in_vehicle_frame():
    nav = _nav(SimCar([]), (0.6, 0.0, 90.0))
    _ready(nav, Pose(0.3, 0.2, 40.0))
    # 차 왼쪽 앞 (차량 좌표 (0.08, 0.14)) 에 상자 모서리: 지금은 차체 밖, 왼쪽으로 돌면 앞코가 쓸고 감
    nav._lidar_pts, nav._lidar_pose = [(0.08, 0.14)], nav._pose_tuple()
    assert nav._rotation_blocked(0.3, 0.2, 40.0, 90.0) is not None
    assert nav._rotation_blocked(0.3, 0.2, 40.0, 10.0) is None      # 반대쪽으로 도는 건 괜찮음
    # 지도는 비어 있어도(자세 추정이 틀려 지도엔 다른 곳에 찍혀도) 실측 점으로 막음
    assert all(v != int(Cell.OCCUPIED) for v in nav.map.grid.flat)


def test_check_uses_map_occupied_cells():
    nav = _nav(SimCar([]), (0.6, 0.0, 90.0))
    _ready(nav, Pose(0.0, 0.0, 0.0))
    nav.map.set_cell(*nav.map.cell_of(0.02, 0.16), Cell.OCCUPIED)     # 왼쪽 옆 16 cm
    assert nav._rotation_blocked(0.0, 0.0, 0.0, 90.0) is not None     # 앞코가 왼쪽으로 쓸고 감
    nav.map.set_cell(*nav.map.cell_of(0.02, 0.16), Cell.INFLATED)     # 추정 버퍼는 막지 않음
    assert nav._rotation_blocked(0.0, 0.0, 0.0, 90.0) is None


def test_escape_backs_up_then_rotates():
    """앞코 바로 옆에 상자가 있으면 뒤로 비켜난 뒤 회전 (닿지 않음)."""
    tall = box(0.47, 0.06, 0.60, 0.20)            # 차 앞 왼쪽
    car = RotTruthCar(tall, tall)
    car.pose = Pose(0.40, 0.0, 0.0)
    nav = _nav(car, (0.4, 0.5, 0.0), lidar=SimLidar(car, tall))
    _ready(nav, Pose(0.40, 0.0, 0.0))
    nav.budget = 0
    nav._front, nav._rear = car.read_sonar()
    nav._capture_sonar_points(nav._front, nav._rear)
    nav._capture_lidar_points(nav.lidar.read_obstacle_scans())
    assert nav._rotate(90.0)
    assert car.rot_hits == 0
    assert any("회전 공간 확보" in t for t in nav.trace), nav.trace
    assert abs(normalize_deg(car.pose.theta_deg - 90.0)) < 1e-6


def test_parking_phase_stops_instead_of_hitting():
    """비켜날 곳도 없으면(앞뒤 모두 막힘) 주차 단계는 돌지 않고 멈춤."""
    tall = box(0.47, 0.06, 0.60, 0.20) + box(0.18, -0.10, 0.22, 0.10)   # 앞 왼쪽 상자 + 바로 뒤 벽
    car = RotTruthCar(tall, tall)
    car.pose = Pose(0.40, 0.0, 0.0)
    nav = _nav(car, (0.4, 0.5, 0.0), lidar=SimLidar(car, tall))
    _ready(nav, Pose(0.40, 0.0, 0.0))
    nav._phase = "align"
    nav.budget = 0
    nav._front, nav._rear = car.read_sonar()
    nav._capture_sonar_points(nav._front, nav._rear)
    nav._capture_lidar_points(nav.lidar.read_obstacle_scans())
    assert not nav._rotate(90.0)
    assert "회전 공간 없음" in nav.fail_reason
    assert car.rot_hits == 0


class DriftCar(RotTruthCar):
    """실차 재현: 제자리 회전 때마다 실제 회전 중심이 어긋나 자세 추정과 실제 위치가 벌어짐."""

    def __init__(self, segs, tall, shift):
        super().__init__(segs, tall)
        self.shift = shift

    def rotate(self, target, rate):
        r = super().rotate(target, rate)
        self.pose = Pose(self.pose.x + self.shift[0], self.pose.y + self.shift[1], self.pose.theta_deg)
        return r


def test_real_case_box_beside_entry_no_rotation_contact():
    """12-04 실차: 칸 (0.60,-0.07) 87.5°, 칸 왼쪽 약 40 cm에 상자, 회전할 때마다 실제 위치가 상자 쪽으로 밀림."""
    target = (0.60, -0.07, 87.5)
    for bx in [(0.52, 0.30, 0.66, 0.42), (0.55, 0.33, 0.69, 0.45), (0.50, 0.27, 0.64, 0.39)]:
        tall = box(*bx)
        car = DriftCar(tall, tall, shift=(0.0, 0.012))
        nav = _nav(car, target, lidar=SimLidar(car, tall))
        nav.run()
        assert car.rot_hits == 0, (bx, nav.fail_reason, nav.trace[-10:])
