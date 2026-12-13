"""온라인 경로 탐색기 — DESIGN.md 알고리즘 구현.

루프: 정지 상태 폴링(지도 갱신) → 도달 판정 → 경로 계획(A*) →
세그먼트 선택(swept area 검증) → 회전/이동 명령 → 완료/긴급정지 처리.

안전 정책 (DESIGN.md 6장 v2):
1. swept area에 OCCUPIED(실측 장애물)/OUTSIDE(K 밖) 셀 있으면 이동 금지,
   INFLATED(추정 버퍼)도 차단하되 목표 셀 최종 접근 시에는 예외 허용
   - unknown은 통과 허용: 축 방향 빔만으로는 측면 영역을 증명할 수 없어
     'unknown 통과 금지' 정책은 출발 직후 전진 불능(deadlock)에 빠진다.
2. 이동 직전 측정값 d_f에 대해 d_f >= L + M 보장 → 이동 종료 시 예측
   센서값 >= X(5cm) 침범하지 않음 (긴급정지 예방)
3. 위치는 항상 K 내부 (OUTSIDE 셀이 swept area에 들어오면 차단)
"""

from __future__ import annotations

import math
import time
from dataclasses import dataclass

from .geometry import (
    Pose,
    angle_diff_deg,
    convex_hull,
    normalize_deg,
    poly_aabb_intersect,
    round_dir_45,
    unit,
)
from .grid_map import Cell, GridMap
from .interfaces import CarInterface, MoveResult, Perceptor
from .lidar_map import ObstacleSource, mark_lidar_obstacles
from .planner import astar


def _fmt_dist(d: float | None) -> str:
    return "\u221e(\u22651m)" if d is None else f"{d:.2f}m"


# --- 칸 금지 구역·돌아가는 거리 (2026-12-04) --------------------------------

def _rect_poly(cx: float, cy: float, axis_deg: float, half_len: float, half_wid: float):
    """중심·축 방향·반길이·반폭 → 반시계 순서 꼭짓점 4개."""
    ux, uy = unit(axis_deg)
    nx, ny = -uy, ux
    return [
        (cx + ux * half_len + nx * half_wid, cy + uy * half_len + ny * half_wid),
        (cx - ux * half_len + nx * half_wid, cy - uy * half_len + ny * half_wid),
        (cx - ux * half_len - nx * half_wid, cy - uy * half_len - ny * half_wid),
        (cx + ux * half_len - nx * half_wid, cy + uy * half_len - ny * half_wid),
    ]


def _point_in_poly(poly, x: float, y: float) -> bool:
    """볼록 다각형(반시계) 안쪽(경계 제외)."""
    n = len(poly)
    for i in range(n):
        ax, ay = poly[i]
        bx, by = poly[(i + 1) % n]
        if (bx - ax) * (y - ay) - (by - ay) * (x - ax) <= 0.0:
            return False
    return True


def _segment_hits_poly(poly, a, b) -> bool:
    """선분 a→b가 볼록 다각형(반시계) 안쪽을 지나나 (Cyrus–Beck, 경계만 스치면 아님)."""
    t0, t1 = 0.0, 1.0
    dx, dy = b[0] - a[0], b[1] - a[1]
    n = len(poly)
    for i in range(n):
        px, py = poly[i]
        qx, qy = poly[(i + 1) % n]
        # 안쪽 법선 (반시계 다각형 → 왼쪽)
        nx, ny = -(qy - py), (qx - px)
        num = nx * (a[0] - px) + ny * (a[1] - py)
        den = nx * dx + ny * dy
        if abs(den) < 1e-12:
            if num <= 0.0:
                return False
            continue
        t = -num / den
        if den > 0:
            t0 = max(t0, t)
        else:
            t1 = min(t1, t)
        if t0 >= t1 - 1e-9:
            return False
    return t1 - t0 > 1e-9


def _detour_length(start, goal, poly) -> float:
    """start → goal을 볼록 다각형(장애물) 안을 지나지 않고 가는 최단 거리 (꼭짓점 경유)."""
    nodes = [start, goal] + list(poly)
    n = len(nodes)
    dist = [math.inf] * n
    dist[0] = 0.0
    done = [False] * n
    for _ in range(n):
        u = min((i for i in range(n) if not done[i]), key=lambda i: dist[i], default=None)
        if u is None or dist[u] == math.inf:
            break
        done[u] = True
        if u == 1:
            break
        for v in range(n):
            if done[v] or v == u:
                continue
            if _segment_hits_poly(poly, nodes[u], nodes[v]):
                continue
            d = dist[u] + math.hypot(nodes[v][0] - nodes[u][0], nodes[v][1] - nodes[u][1])
            if d < dist[v]:
                dist[v] = d
    return dist[1]


@dataclass
class NavParams:
    """알고리즘 파라미터 (DESIGN.md 4장)."""

    res: float = 0.05  # 격자 해상도 (m)
    l_max: float = 0.50  # 이동 스텝 최대 길이
    car_len: float = 0.20  # 차체 길이
    car_wid: float = 0.15  # 차체 폭
    sensor_offset: float = 0.10  # 차체 중심 → 센서 거리 (전/후 면)
    beam_half_deg: float = 7.5  # 초음파 빔 반각
    free_half_deg: float = 7.5  # free 판정에 쓸 빔 반각 (보수적으로 축소 가능)
    inflation_cells: int = 1  # 장애물 셀 inflation (셀 단위, 원형 버퍼)
    margin_m: float = 0.15  # 이동 안전 마진 M (종료 예측 여유. 실차 AEB 100mm 대응)
    w_expand: float = 0.20  # 탐색 영역 K 확장
    v_max: float = 0.15  # 이동 최대 속도 (m/s)
    omega_max: float = 45.0  # 회전 최대 각속도 (deg/s)
    budget: int = 48  # 이동+회전 명령 총합 한도 (후진 주차 여유 포함)
    min_step: float = 0.05  # 최소 의미 있는 이동 거리
    goal_tol: float = 0.075  # 진입점 도달 허용 반경 (셀 대각선 7.07cm 커버 + 여유)
    unknown_cost: float = 30.0  # A* unknown 셀 통과 페널티
    angle_tol: float = 0.5  # 최종 정렬 각도 허용 오차 (deg)
    rotate_tol_deg: float = 2.5  # 회전 수렴 허용 (HW: 1° 조기 정지 + 2° 미만 오차 무보정)
    # 회전 명령 뒤 실측 방향이 이만큼도 안 바뀌면 '안 돎'으로 본다 (2026-12-02 실차 대응)
    rotate_nomove_deg: float = 0.5
    # 안 돈 회전이 이 각도 이하면 HW 최소 회전 한계로 보고 수용(이후 이 크기 이하는 명령 생략)
    rotate_floor_max_deg: float = 5.0
    # 이보다 큰 회전이 연속 이 횟수만큼 안 돌면 즉시 실패 (예산을 헛되이 쓰지 않음)
    rotate_nomove_max: int = 3
    # 진입점까지 가는(travel) 단계의 회전 허용 오차. 실차 회전은 ±10° 넘게 흩어져 보정 회전이 많았음.
    # 위치는 실측 방향으로 계산하므로 몇 도 틀어진 채 가도 자세 추정은 맞다. 정밀 정렬은 주차 단계에서 함.
    travel_rotate_tol_deg: float = 6.0
    # 주차 단계 이동이 출발 전 초음파 1회 오검출로 거부(OBSTACLE)되면, 다시 재서 비어 있을 때 한 번 더 시도
    obstacle_retry: int = 1
    # AEB-L1 (2026-12-05): 판단 TTC 제동으로 이동 중 섰을 때, 진행 방향 장애물이 사라지길 기다리는 시간.
    # 사라지면 남은 구간을 이어 가거나 재계획, 안 사라지면 막힌 것으로 보고 재계획(주차 단계는 실패).
    aeb_wait_s: float = 3.0
    aeb_poll_s: float = 0.2
    aeb_clear_extra_m: float = 0.05     # clearance_m보다 이만큼 더 비어야 '사라짐'
    stall_limit: int = 30  # 명령 없는 재계획 연속 한도 (초과 시 강제 wander)
    # --- 후진 주차 ---
    parking_slot_len_m: float = 0.30  # 주차칸 긴 축 길이 (인지 미제공 시 기본값)
    parking_slot_wid_m: float = 0.24  # 주차칸 짧은 축 길이 (인지 미제공 시 기본값)
    entry_margin_m: float = 0.05  # 진입점: 자기 코와 슬롯 입구 사이 여유
    align_tol_m: float = 0.05  # 진입 정렬: 축 옆 허용오차 (격자 도달 오차 + 센서 제약 흡수)
    parking_pos_tol_m: float = 0.05  # 주차 완료 판정: 슬롯 중심 위치 허용오차
    clearance_m: float = 0.15  # 주차 단계 이동: 진행 방향 필수 여유 (AEB 100mm 대응)
    max_parking_fix: int = 2  # 주차 보정(정렬/최종) 최대 횟수
    max_angle_fix: int = 3  # 주차 완료 판정에서 위치는 맞고 각도만 틀릴 때 제자리 회전 보정 최대 횟수 (위치 보정과 별도)
    # --- 제자리 회전 충돌 검사 (2026-12-04 실차: 상자 옆에서 회전하다 앞쪽이 닿음) ---
    # 회전 때 차체가 쓸고 지나가는 영역. None이면 car_len/2, car_wid/2 (시뮬레이터 차와 같음).
    # 실차는 카메라 막대·전선이 튀어나와 run_hw에서 실측값을 넣는다.
    body_front_m: float | None = None    # 차 중심 → 가장 앞 끝
    body_rear_m: float | None = None     # 차 중심 → 가장 뒤 끝
    body_half_wid_m: float | None = None # 차 중심 → 옆 끝
    rot_margin_m: float = 0.02           # 회전 영역 여유
    rot_escape_max_m: float = 0.20       # 회전 공간이 없을 때 앞/뒤로 비켜날 최대 거리
    # --- 칸을 밟지 않고 진입점까지 (2026-12-04) ---
    # 진입점까지 경로 계획에서 '차체가 칸에 닿는 위치'(칸 + 차 반폭)의 셀 비용 배수.
    # 돌아갈 길이 있으면 칸을 피하고, 정말 없을 때만 칸 위로 지나감. 1.0이면 예전과 같음.
    slot_cost_mult: float = 10.0
    # 경로가 계단처럼 꺾이면(45° 격자) 막힌 게 없을 때 비스듬히 한 번에 가로지름 → 회전 명령 줄임
    any_angle: bool = True
    # 실차 보정 (2026-12-04): 칸에 넣을 때 차 중심 목표를 칸 중심에서 칸 안쪽(후진 방향)으로 더 보냄 (m).
    # 실차 반복 시험에서 차가 칸 중심보다 4~5 cm 덜 들어감 → run_hw 기본 0.045. 시뮬레이터는 0.
    park_depth_offset_m: float = 0.0
    # 장애물 옆이라 실차가 제자리 회전할 공간이 없는 셀의 경로 비용 배수 (2026-12-04 실차: 상자와 칸 사이
    # 좁은 틈에 들어가 돌지 못하고 회전·비켜나기만 반복). 1.0이면 예전과 같음.
    turn_room_cost_mult: float = 5.0


@dataclass
class _Segment:
    direction: float  # 45도 단위 방향 (0..315)
    length: float  # 사영 길이 (m)
    si: int  # 경로 셀 시작 인덱스
    sj: int  # 경로 셀 끝 인덱스


class Navigator:
    def __init__(
        self,
        car: CarInterface,
        perceptor: Perceptor,
        params: NavParams | None = None,
        obstacle_source: ObstacleSource | None = None,
    ):
        self.car = car
        self.perceptor = perceptor
        self.params = params or NavParams()
        # 상단 라이다 (없으면 None → 예전과 똑같이 초음파만). 2026-12-03 추가
        self.lidar = obstacle_source
        self._lidar_fail = 0
        self.trace: list[str] = []
        self.fail_reason: str | None = None
        # run()에서 채워지는 런타임 상태
        self.map: GridMap | None = None
        self.goal_cell: tuple[int, int] | None = None
        self.target: tuple[float, float] | None = None
        self.phi: float | None = None
        self.pose: Pose | None = None
        self.budget: int = 0
        self.banned: set = set()
        self.traversed: set = set()  # 이동으로 통과한 간선 (재통과 금지)
        self._wander_fail: set = set()  # 이동 실패한 (셀, 방향) → wander 제외
        self._edge_cache: dict = {}
        self._pending_move: tuple[float, float] | None = None  # wander 예약 이동
        self._front: float | None = None
        self._rear: float | None = None
        self._rot_floor = 0.0  # 실측으로 알게 된 HW 최소 회전 각 (이하 회전은 수용)
        self._rot_nomove = 0   # 연속으로 안 돈 회전 횟수
        # 회전 충돌 검사용 실측 점 (차량 좌표, 잰 순간의 자세와 함께) — 자세 추정 오차와 무관
        self._lidar_pts: list[tuple[float, float]] = []
        self._lidar_pose: tuple[float, float, float] | None = None
        self._sonar_pts: list[tuple[float, float]] = []
        self._sonar_pose: tuple[float, float, float] | None = None
        self._rot_blocked: set = set()   # 회전 공간이 없던 (셀, 목표 방향)
        self._alt_entry = None           # 반대쪽 입구 (axis, (x, y))
        self._keepout: set = set()       # 진입 전 차 중심이 오면 차체가 칸에 닿는 셀 (경로 비용 배수)
        self._sc_fail: set = set()       # 실패한 지름길 (셀, 목표 셀)
        self._tight: set = set()         # 실차가 제자리 회전할 공간이 없는 셀 (경로 비용 배수)
        self._offset_used: float | None = None   # 후진 진입 때 실제로 넣은 깊이 보정 (m)
        self._tight_version = -1
        self._entry_rechecked = False
        self._sc_commit = None           # 회전까지 한 지름길 (셀, 목표 셀) — 다음 반복에 그대로 이어감
        self._phase: str | None = None
        self._entry_switched = False
        self._rot_was_blocked = False    # 마지막 _rotate가 공간 부족으로 안 돌았는지 (travel 단계)

    # --- 내부 유틸 ---------------------------------------------------------

    def _sync_heading(self) -> None:
        """HW가 실측 방향(heading_deg, 자이로)을 주면 판단 자세의 방향을 그 값으로 맞춘다.

        실차는 직진 중에도 방향이 조금씩 틀어지고, 회전 명령은 HW 어댑터가 실측 방향 기준으로
        상대각을 계산한다. 판단 자세가 명령·done 값만 따라가면 두 방향이 벌어져, 어댑터가 '이미 맞음'
        (0° 회전)을 보내는 회전을 예산이 다할 때까지 반복한다 (2026-12-02 실차 [06]~[40]).
        heading_deg가 없는 차(SimCar)는 기존 방식 그대로.
        """
        h = getattr(self.car, "heading_deg", None)
        if h is not None:
            self.pose.theta_deg = normalize_deg(float(h))

    def _advance(self, dist: float, h0: float | None) -> None:
        """직진 dist(m, 후진 -) 후 자세 갱신.

        실측 방향이 있으면 출발·도착 실측 방향의 평균 방향으로 위치를 옮긴다. 회전 허용 오차 안이라
        자세 방향을 목표값으로 스냅해 둔 경우에도 실제로 간 방향으로 위치가 계산된다.
        """
        h1 = getattr(self.car, "heading_deg", None)
        if h0 is None or h1 is None:
            self.pose = self.pose.moved(dist)
            self._sync_heading()
            return
        mid = normalize_deg(float(h0) + normalize_deg(float(h1) - float(h0)) / 2.0)
        ux, uy = unit(mid)
        self.pose = Pose(self.pose.x + ux * dist, self.pose.y + uy * dist, normalize_deg(float(h1)))

    def _log(self, msg: str) -> None:
        self.trace.append(msg)

    def _cells_str(self, cells, limit: int = 8) -> str:
        """셀 목록 → '(x,y) ...' 세계 좌표 문자열 (로그용, 슬롯 판단 좌표계와 같음)."""
        pts = [self.map.cell_center(*c) for c in cells]
        pts.sort(key=lambda q: (round(q[1], 3), q[0]))
        s = " ".join(f"({x:.2f},{y:.2f})" for x, y in pts[:limit])
        return s + (f" 외 {len(pts) - limit}개" if len(pts) > limit else "")

    def _update_from_lidar(self) -> int:
        """초음파 지도 갱신 직후 호출: 라이다가 본 키 큰 장애물 셀을 지도에 더한다 (초음파 갱신은 그대로).

        라이다가 없거나 읽기에 실패하면 이번 정지는 건너뛴다. 3번 연속 실패하면 끄고 초음파만으로 계속.
        반환: 새로 장애물(OCCUPIED)이 된 셀 수.
        """
        if self.lidar is None:
            return 0
        try:
            scans = self.lidar.read_obstacle_scans()
        except Exception as e:  # noqa: BLE001 - 라이다 문제로 주차를 멈추지 않음
            self._lidar_fail += 1
            self._log(f"라이다 읽기 실패 ({type(e).__name__}: {e})")
            if self._lidar_fail >= 3:
                self._log("라이다 끔 → 초음파만으로 계속")
                self.lidar = None
            return 0
        if not scans:
            self._lidar_fail += 1
            self._log("라이다: 새 바퀴 없음 (이번 정지는 초음파만)")
            if self._lidar_fail >= 3:
                self._log("라이다 끔 → 초음파만으로 계속")
                self.lidar = None
            return 0
        self._lidar_fail = 0
        self._capture_lidar_points(scans)
        cells: list = []
        n, new = mark_lidar_obstacles(
            self.map, self.pose, scans,
            getattr(self.lidar, "min_scans", 2), self.params.inflation_cells, new_cells=cells,
        )
        if new:
            self._log(f"라이다: 점 {n}개 ({len(scans)}바퀴), 새 장애물 셀 {new}개 @ {self._cells_str(cells)}")
        return new

    # --- 제자리 회전 충돌 검사 (2026-12-04) --------------------------------

    def _pose_tuple(self) -> tuple[float, float, float]:
        return (self.pose.x, self.pose.y, self.pose.theta_deg)

    def _capture_sonar_points(self, front: float | None, rear: float | None) -> None:
        """방금 잰 초음파 값을 차량 좌표 점으로 기억 (빔 가운데·양 끝)."""
        p = self.params
        pts = []
        for d, sign in ((front, 1.0), (rear, -1.0)):
            if d is None or d > 0.6:
                continue
            for a in (-p.beam_half_deg, 0.0, p.beam_half_deg):
                ar = math.radians(a)
                pts.append((sign * (p.sensor_offset + d * math.cos(ar)), d * math.sin(ar)))
        self._sonar_pts = pts
        self._sonar_pose = self._pose_tuple()

    def _capture_lidar_points(self, scans) -> None:
        """라이다 바퀴들에서 차 가까이(0.4 m 안) 있고 두 바퀴에 모두 보인 점만 기억."""
        near = [[(x, y) for x, y in sc if x * x + y * y <= 0.16] for sc in scans]
        if not near:
            return
        last = near[-1]
        if len(near) >= 2:
            others = [q for sc in near[:-1] for q in sc]
            last = [
                (x, y) for x, y in last
                if any((x - ox) ** 2 + (y - oy) ** 2 <= 0.03 ** 2 for ox, oy in others)
            ]
        self._lidar_pts = last
        self._lidar_pose = self._pose_tuple()

    def _local_obstacles(self, x: float, y: float, th: float) -> list[tuple[float, float]]:
        """자세 (x, y, th)에서 본 차량 좌표 실측 장애물 점 (최근 라이다 + 초음파).

        잰 자세와 지금 자세가 같으면 그대로(자세 추정 오차 영향 없음), 다르면 상대 이동만 반영.
        """
        out = []
        c1, s1 = math.cos(math.radians(th)), math.sin(math.radians(th))
        for pose, pts in ((self._lidar_pose, self._lidar_pts), (self._sonar_pose, self._sonar_pts)):
            if pose is None or not pts:
                continue
            px, py, pth = pose
            c0, s0 = math.cos(math.radians(pth)), math.sin(math.radians(pth))
            for lx, ly in pts:
                dx = px + c0 * lx - s0 * ly - x
                dy = py + s0 * lx + c0 * ly - y
                out.append((c1 * dx + s1 * dy, -s1 * dx + c1 * dy))
        return out

    def _body(self) -> tuple[float, float, float]:
        """회전 검사용 차체 (앞, 뒤, 반폭) + 여유."""
        p = self.params
        f = p.body_front_m if p.body_front_m is not None else p.car_len / 2.0
        r = p.body_rear_m if p.body_rear_m is not None else p.car_len / 2.0
        w = p.body_half_wid_m if p.body_half_wid_m is not None else p.car_wid / 2.0
        m = p.rot_margin_m
        return f + m, r + m, w + m

    def _rotation_blocked(self, x: float, y: float, th0: float, th1: float) -> str | None:
        """(x, y)에서 th0 → th1 제자리 회전(짧은 쪽) 때 차체가 장애물을 쓸고 지나가나?

        1) 실측 점(라이다·초음파, 차량 좌표) — 자세 추정이 틀려도 맞음
        2) 지도의 OCCUPIED 셀
        반환: 막힌 이유 문자열, 비었으면 None.
        """
        f, r, w = self._body()
        delta = normalize_deg(th1 - th0)
        n = max(1, int(math.ceil(abs(delta) / 3.0)))
        reach = math.hypot(max(f, r), w)
        steps = [math.radians(delta * k / n) for k in range(n + 1)]
        for lx, ly in self._local_obstacles(x, y, th0):
            if lx * lx + ly * ly > reach * reach:
                continue
            for a in steps:
                ca, sa = math.cos(a), math.sin(a)
                qx, qy = ca * lx + sa * ly, -sa * lx + ca * ly
                if -r <= qx <= f and -w <= qy <= w:
                    return f"실측 장애물 ({lx * 100:.0f}, {ly * 100:.0f}) cm"
        m = self.map
        ix0, iy0, ix1, iy1 = m.cell_range(x - reach, y - reach, x + reach, y + reach)
        cells = []
        for iy in range(iy0, iy1 + 1):
            for ix in range(ix0, ix1 + 1):
                if Cell(int(m.grid[iy, ix])) != Cell.OCCUPIED:
                    continue
                cx0, cy0 = m.xmin + ix * m.res, m.ymin + iy * m.res
                cells.append((cx0, cy0))
        if not cells:
            return None
        for k in range(n + 1):
            th = th0 + delta * k / n
            c, s = math.cos(math.radians(th)), math.sin(math.radians(th))
            poly = [(x + c * a - s * b, y + s * a + c * b) for a, b in ((f, w), (f, -w), (-r, -w), (-r, w))]
            for cx0, cy0 in cells:
                if poly_aabb_intersect(poly, cx0, cy0, cx0 + m.res, cy0 + m.res):
                    return "지도 장애물 셀"
        return None

    def _rotation_escape(self, target_deg: float) -> bool | None:
        """회전 공간이 없을 때 지금 방향 그대로 앞/뒤로 조금 비켜나 공간을 만든다.

        반환: True = 비켜남(이제 회전 가능), None = 비켜날 곳 없음, False = 긴급정지 등 실패.
        """
        p = self.params
        f, r, w = self._body()
        th = self.pose.theta_deg
        ux, uy = unit(th)
        local = self._local_obstacles(self.pose.x, self.pose.y, th)
        k = 1
        while k * 0.05 <= p.rot_escape_max_m + 1e-9:
            d = k * 0.05
            k += 1
            for sgn in (-1.0, 1.0):
                sensor = self._rear if sgn < 0 else self._front
                if sensor is not None and sensor - d < p.margin_m:
                    continue
                # 새로 지나갈 띠에 실측 점이 있으면 안 됨
                lo, hi = ((-r - d, -r) if sgn < 0 else (f, f + d))
                if any(lo <= qx <= hi and -w <= qy <= w for qx, qy in local):
                    continue
                sweep_dir = normalize_deg(th + (180.0 if sgn < 0 else 0.0))
                if self._swept_blocked(self.pose.x, self.pose.y, sweep_dir, d, allow_inflated=True)[0]:
                    continue
                nx, ny = self.pose.x + sgn * d * ux, self.pose.y + sgn * d * uy
                if self._rotation_blocked(nx, ny, th, target_deg) is not None:
                    continue
                h0 = getattr(self.car, "heading_deg", None)
                result = self.car.move(sgn * d, p.v_max)
                self.budget += 1
                self._log(
                    f"[{self.budget:02d}] 회전 공간 확보: {d:.2f}m {'후진' if sgn < 0 else '전진'} "
                    f"(방향 {th:.0f}°)"
                )
                if result == MoveResult.AEB_STOPPED:
                    self._after_aeb_stop(sgn, h0, "회전 공간 확보")
                    return None
                if result == MoveResult.ESTOPPED:
                    self.fail_reason = "회전 공간 확보 중 긴급정지 발동"
                    self._log("실패: " + self.fail_reason)
                    return False
                if result == MoveResult.REFUSED:
                    code = getattr(self.car, "last_refused_code", "?")
                    if code == "ESTOP":
                        self.fail_reason = "E-STOP 래치 거부 (회전 공간 확보)"
                        self._log("실패: " + self.fail_reason)
                        return False
                    self._log(f"회전 공간 확보 이동 거부(code={code})")
                    return None
                fb = getattr(self.car, "last_feedback", None)
                actual = fb.get("actual_mm") if fb else None
                self._advance(float(actual) / 1000.0 if actual is not None else sgn * d, h0)
                self._stall = 0
                return True
        return None

    def _sensor_origins(self, heading_deg: float) -> tuple[tuple[float, float], tuple[float, float]]:
        ux, uy = unit(heading_deg)
        off = self.params.sensor_offset
        front = (self.pose.x + ux * off, self.pose.y + uy * off)
        rear = (self.pose.x - ux * off, self.pose.y - uy * off)
        return front, rear

    def _unknown_along(self, ox: float, oy: float, direction_deg: float) -> int:
        """센서 위치에서 해당 방향 레이로 새로 파악할 수 있는 unknown 셀 수.

        지도 갱신(mark_ray)과 동일한 기준으로 센다: 빔 원뿔(±free_half) 안,
        최대 측정거리 이내의 셀만 마킹되므로, 카운트도 같은 조건을 적용해야
        현재 자세에서 이미 다 본 방향을 유효 탐사로 오판하지 않는다.
        occupied/outside 셀을 만나면 그 이전까지만 볼 수 있다.
        """
        p = self.params
        seen: set[tuple[int, int]] = set()
        ux, uy = unit(direction_deg)
        r_limit = 1.0 - p.res * 0.6  # mark_ray의 no-return d_free와 동일
        r = 0.02
        while r <= r_limit:
            cell = self.map.cell_of(ox + ux * r, oy + uy * r)
            if cell is None:
                break
            s = self.map.state(cell)
            if s in (Cell.OCCUPIED, Cell.OUTSIDE):
                break
            if s == Cell.UNKNOWN:
                # 실제 마킹되는 원뿔 안 셀만 카운트
                cx, cy = self.map.cell_center(*cell)
                vx, vy = cx - ox, cy - oy
                rr = math.hypot(vx, vy)
                if rr < 1e-9:
                    rr = 1e-9
                cosd = (vx * ux + vy * uy) / rr
                if cosd > 0.0:
                    delta = math.degrees(math.acos(min(1.0, cosd)))
                    if delta <= p.free_half_deg:
                        seen.add(cell)
            r += p.res * 0.5
        return len(seen)

    def _choose_probe(self) -> float | None:
        """탐사에 가장 유용한 45도 단위 방향. 없으면 None.

        점수 = 보이는 unknown 셀 수 + (목표 방향 정렬 보너스) - (회전량 페널티)
        """
        p = self.params
        gdx = self.target[0] - self.pose.x
        gdy = self.target[1] - self.pose.y
        gl = math.hypot(gdx, gdy) or 1.0
        gdx, gdy = gdx / gl, gdy / gl

        best: float | None = None
        best_score = -1e9
        cur = self.map.cell_of(self.pose.x, self.pose.y)
        for a in range(0, 360, 45):
            af = float(a)
            if (cur, a) in self._rot_blocked:
                continue  # 이 자리에서 그 방향으로는 돌 공간이 없음
            front_orig, rear_orig = self._sensor_origins(af)
            cnt = self._unknown_along(*front_orig, af) + self._unknown_along(
                *rear_orig, (a + 180) % 360
            )
            if cnt == 0:
                continue
            ux, uy = unit(af)
            align = max(0.0, ux * gdx + uy * gdy)
            rotate_penalty = angle_diff_deg(self.pose.theta_deg, af) / 360.0 * 0.3
            score = cnt + 0.5 * align - rotate_penalty
            if score > best_score:
                best_score = score
                best = af
        return best

    def _swept_blocked(
        self,
        sx: float,
        sy: float,
        direction_deg: float,
        length: float,
        allow_inflated: bool = False,
        dims: tuple[float, float] | None = None,
    ) -> tuple[bool, dict[tuple[int, int], int]]:
        """(sx,sy)에서 direction 방향으로 length 이동 시 swept area(차체가
        지나가는 영역)에 장애 셀이 있나?

        OCCUPIED(실측 장애물)와 OUTSIDE(K 밖)는 항상 차단.
        INFLATED(추정 버퍼)는 기본 차단되지만, 목표 셀로 접근하는
        최종 구간에서는 허용한다(주차칸이 벽 근처인 경우 대응).

        반환: (차단 여부, 검사한 셀들의 epoch 스냅샷) — epoch 스냅샷은
        간선 검증 캐시의 유효성 판정에 쓰인다.
        """
        p = self.params
        ux, uy = unit(direction_deg)
        nx, ny = -uy, ux
        hl, hw = dims if dims is not None else (p.car_len / 2.0, p.car_wid / 2.0)
        ex, ey = sx + ux * length, sy + uy * length
        pts: list[tuple[float, float]] = []
        for cx, cy in ((sx, sy), (ex, ey)):
            for su in (hl, -hl):
                for sw in (hw, -hw):
                    pts.append((cx + su * ux + sw * nx, cy + su * uy + sw * ny))
        hull = convex_hull(pts)
        xs = [q[0] for q in hull]
        ys = [q[1] for q in hull]
        ix0, iy0, ix1, iy1 = self.map.cell_range(min(xs), min(ys), max(xs), max(ys))
        r = p.res
        covered: dict[tuple[int, int], int] = {}
        blocked = False
        for iy in range(iy0, iy1 + 1):
            for ix in range(ix0, ix1 + 1):
                cell = (ix, iy)
                covered[cell] = self.map.epoch_of(cell)
                if blocked:
                    continue  # 차단은 확정됐지만 나머지 셀도 epoch 기록
                cx0 = self.map.xmin + ix * r
                cy0 = self.map.ymin + iy * r
                if not poly_aabb_intersect(hull, cx0, cy0, cx0 + r, cy0 + r):
                    continue
                s = Cell(int(self.map.grid[iy, ix]))
                if s in (Cell.OCCUPIED, Cell.OUTSIDE):
                    blocked = True
                elif s == Cell.INFLATED and not allow_inflated:
                    blocked = True
        return blocked, covered

    def _edge_ok(self, from_cell: tuple[int, int], to_cell: tuple[int, int]) -> bool:
        """A* 간선 실행 가능성: 셀 중심→셀 중심 직선 이동의 swept area 검증.

        계획 단계에서 기하 도달성을 반영해, 실행할 수 없는 경로를
        애초에 제안하지 않도록 한다. 목표 셀로 들어가는 간선만
        INFLATED(추정 버퍼) 통과를 허용한다.

        결과 캐시는 간선 검증이 실제로 살펴본 셀들의 epoch로 유효성을
        판정한다 — 그 셀들이 변경되지 않았으면 지도 전체가 바뀌어도 재사용.
        """
        allow_inflated = to_cell == self.goal_cell
        key = (from_cell, to_cell, allow_inflated)
        entry = self._edge_cache.get(key)
        if entry is not None:
            result, covered = entry
            for cell, epoch in covered.items():
                if self.map.epoch_of(cell) != epoch:
                    break  # 검사 범위 셀이 변경됨 → 재계산
            else:
                return result
        m = self.map
        ax, ay = m.cell_center(*from_cell)
        bx, by = m.cell_center(*to_cell)
        direction = math.degrees(math.atan2(by - ay, bx - ax))
        length = math.hypot(bx - ax, by - ay)
        blocked, covered = self._swept_blocked(
            ax, ay, direction, length, allow_inflated=allow_inflated
        )
        self._edge_cache[key] = (not blocked, covered)
        return not blocked

    def _segments(self, path: list[tuple[int, int]]) -> list[_Segment]:
        """A* 경로 셀들을 (방향 45도, 길이) 세그먼트로 병합.

        첫 시작점은 실제 현재 위치(격자에서 어긋날 수 있음), 이후는 셀 중심.
        같은 방향 연속 셀을 l_max 이하까지만 합친다.
        """
        p = self.params
        pts = [(self.pose.x, self.pose.y)] + [
            self.map.cell_center(*c) for c in path[1:]
        ]
        segs: list[_Segment] = []
        i = 0
        while i < len(pts) - 1:
            vx = pts[i + 1][0] - pts[i][0]
            vy = pts[i + 1][1] - pts[i][1]
            d = round_dir_45(math.degrees(math.atan2(vy, vx)))
            ux, uy = unit(float(d))
            total = vx * ux + vy * uy
            j = i + 1
            while j + 1 < len(pts):
                v2x = pts[j + 1][0] - pts[j][0]
                v2y = pts[j + 1][1] - pts[j][1]
                if round_dir_45(math.degrees(math.atan2(v2y, v2x))) != d:
                    break
                t2 = v2x * ux + v2y * uy
                if t2 <= 0.0 or total + t2 > p.l_max + 1e-9:
                    break
                total += t2
                j += 1
            segs.append(_Segment(float(d), max(total, 0.0), i, j))
            i = j
        return segs

    def _pick_segment(
        self, path: list[tuple[int, int]]
    ) -> tuple[float | None, float | None, _Segment]:
        """첫 세그먼트와 이동 가능한 최대 격자 길이를 고른다.

        swept area 검증을 통과하는 가장 긴 격자 스텝을 고른다.
        전부 실패 시 (None, None, seg) 반환 → 호출부가 간선 차단 후 재계획.
        """
        p = self.params
        segs = self._segments(path)
        seg = segs[0]
        step = (
            p.res
            if abs(seg.direction % 90.0) < 1e-9
            else p.res * math.sqrt(2.0)
        )
        k_max = max(1, int(math.floor(min(seg.length, p.l_max) / step + 1e-9)))
        for k in range(k_max, 0, -1):
            cand = k * step
            # 목표 셀에 최종 도착하는 이동이면 INFLATED(버퍼) 통과 허용
            end_x = self.pose.x + math.cos(math.radians(seg.direction)) * cand
            end_y = self.pose.y + math.sin(math.radians(seg.direction)) * cand
            allow_inflated = self.map.cell_of(end_x, end_y) == self.goal_cell
            if not self._swept_blocked(
                self.pose.x, self.pose.y, seg.direction, cand,
                allow_inflated=allow_inflated,
            )[0]:
                return seg.direction, cand, seg
        return None, None, seg

    def _ban_segment(self, path: list[tuple[int, int]], seg: _Segment) -> None:
        for c in range(seg.si, seg.sj):
            self.banned.add(tuple(sorted((path[c], path[c + 1]))))

    def _shortcut(self, path: list[tuple[int, int]]) -> tuple[float, float, tuple[int, int]] | None:
        """격자 경로가 계단처럼 꺾이면, 막힌 게 없는 범위에서 가장 먼 경로 셀까지 비스듬히 한 번에 (2026-12-04).

        조건: 지금 위치 → 그 셀 직선 이동의 차체 영역이 막히지 않음(장애물·K 밖), 원래 경로가 칸 비용 셀을
        안 지나면 지름길도 안 지남, 길이 ≤ l_max, 그리고 그 구간이 원래 경로로는 두 번 이상 꺾여야 함
        (한 번에 가는 구간은 예전 격자 방식 그대로).
        반환: (방향 deg, 길이 m, 목표 셀) 또는 None.
        """
        p = self.params
        if not p.any_angle or len(path) < 3:
            return None
        x, y = self.pose.x, self.pose.y
        cur = self.map.cell_of(x, y)
        ko = self._keepout
        path_k = any(c in ko for c in path[1:])
        for j in range(len(path) - 1, 1, -1):
            if (cur, path[j]) in self._sc_fail:
                continue
            if len(self._segments(path[: j + 1])) < 2:
                return None                          # 여기까지는 원래도 한 번에 감
            tx, ty = self.map.cell_center(*path[j])
            dx, dy = tx - x, ty - y
            length = math.hypot(dx, dy)
            if length > p.l_max + 1e-9 or length < p.min_step:
                continue
            if ko and not path_k:
                n = int(length / 0.02) + 1
                if any(self.map.cell_of(x + dx * k / n, y + dy * k / n) in ko for k in range(1, n + 1)):
                    continue
            psi = math.degrees(math.atan2(dy, dx))
            # 지름길은 격자 검증을 거치지 않으므로 실차 크기(앞뒤 중 긴 쪽, 옆 + 여유)로 더 보수적으로 검사
            f, r, w = self._body()
            if self._swept_blocked(x, y, psi, length, allow_inflated=(path[j] == self.goal_cell),
                                   dims=(max(f, r, p.car_len / 2.0), max(w, p.car_wid / 2.0)))[0]:
                continue
            # 실측 점(라이다·초음파)도 지나갈 띠 안에 있으면 안 됨
            c, s_ = math.cos(math.radians(psi)), math.sin(math.radians(psi))
            hit = False
            for qx, qy in self._local_obstacles(x, y, psi):
                if -r <= qx <= length + f and -w <= qy <= w:
                    hit = True
                    break
            if hit:
                continue
            return psi, length, path[j]
        return None

    def _rotate(self, target_deg: float) -> bool:
        p = self.params
        t = normalize_deg(target_deg)
        self._rot_was_blocked = False
        self._sync_heading()
        need = angle_diff_deg(self.pose.theta_deg, t)
        # HW 회전 정밀도(ROT_EARLY_DEG 등)·실측 최소 회전 이하 오차는 목표값으로 수용 (무한 재시도 방지).
        # 수용하면 자세 방향을 목표값으로 스냅하지만, 이동 거리는 실측 방향으로 계산한다 (_advance).
        tol = max(p.rotate_tol_deg, self._rot_floor)
        if self._phase == "travel":
            tol = max(tol, p.travel_rotate_tol_deg)
        if need <= tol:
            self.pose.theta_deg = t
            return True
        # 제자리 회전 충돌 검사 (2026-12-04): 회전 영역에 장애물이 있으면 비켜난 뒤 돌거나, 돌지 않는다
        why = self._rotation_blocked(self.pose.x, self.pose.y, self.pose.theta_deg, t)
        if why is not None:
            self._log(f"회전 {self.pose.theta_deg:.0f}°→{t:.0f}° 공간 부족: {why}")
            esc = self._rotation_escape(t)
            if esc is False:
                return False
            if esc is None:
                if self._phase == "travel":
                    cell = self.map.cell_of(self.pose.x, self.pose.y)
                    self._rot_blocked.add((cell, int(round(t)) % 360))
                    self._rot_was_blocked = True
                    self._log("비켜날 곳 없음 → 이 자리에서 이 방향 회전 금지, 재계획")
                    return True
                self.fail_reason = f"회전 공간 없음 ({why})"
                self._log("실패: " + self.fail_reason)
                return False
            self._sync_heading()
            need = angle_diff_deg(self.pose.theta_deg, t)
            if need <= tol:
                self.pose.theta_deg = t
                return True
        before = self.pose.theta_deg
        result = self.car.rotate(t, p.omega_max)
        self.budget += 1
        self._log(
            f"[{self.budget:02d}] 회전 → {t:.1f}° (이전 {before:.1f}°)"
        )
        if result == MoveResult.REFUSED:
            code = getattr(self.car, "last_refused_code", "?")
            if code == "ESTOP":
                # E-STOP 래치: 판단 문서상 즉시 실패 (clear_estop이 있어야 함)
                self.fail_reason = "E-STOP 래치 거부 (rotate)"
                self._log("실패: " + self.fail_reason)
                return False
            self._log(f"회전 거부(code={code}) → 재계획")
            return True  # 방향 유지, 재계획으로 처리
        if result == MoveResult.ESTOPPED:
            self.fail_reason = "회전 중 긴급정지 (전제 위반)"
            self._log("실패: " + self.fail_reason)
            return False
        # 완료: 실측 방향(자이로)이 있으면 그 값, 없으면 done의 실측 회전각(actual_deg)으로 자세 스냅
        if getattr(self.car, "heading_deg", None) is not None:
            self._sync_heading()
        else:
            fb = getattr(self.car, "last_feedback", None)
            actual = fb.get("actual_deg") if fb else None
            if actual is not None:
                self.pose.theta_deg = normalize_deg(before + float(actual))
            else:
                self.pose.theta_deg = t
        self._stall = 0
        moved = angle_diff_deg(self.pose.theta_deg, before)
        if moved >= p.rotate_nomove_deg:
            self._rot_nomove = 0
            return True
        # 명령은 완료됐는데 차가 안 돎
        if need <= p.rotate_floor_max_deg:
            self._rot_floor = max(self._rot_floor, need + 0.1)
            self._log(
                f"회전 {need:.1f}°에 차가 안 돎 → {self._rot_floor:.1f}° 이하는 HW 최소 회전 한계로 수용"
            )
            self.pose.theta_deg = t
            return True
        self._rot_nomove += 1
        self._log(f"회전 안 됨: 요청 {need:.1f}°, 실제 {moved:.1f}° ({self._rot_nomove}회 연속)")
        if self._rot_nomove >= p.rotate_nomove_max:
            self.fail_reason = f"회전 명령에 차가 돌지 않음 ({self._rot_nomove}회 연속, 남은 각 {need:.1f}°)"
            self._log("실패: " + self.fail_reason)
            return False
        return True

    def _execute_move(
        self,
        psi: float,
        length: float,
        path: list | None = None,
        seg: _Segment | None = None,
        exact: bool = False,
    ) -> bool | None:
        """한 스텝 이동을 실행한다. exact=True면 격자 대신 1 cm 단위 (비스듬한 지름길).

        - 직전 거리 검증 (d_f − L ≥ X + 여유) 후 격자 단위로 절단
        - 이미 다녀온 간선의 재통과는 진동 신호이므로 금지하고 재계획
        - 반환: True=이동 완료 / None=재계획 필요 / False=긴급정지 실패
        """
        p = self.params
        step = (
            0.01 if exact
            else p.res
            if abs(psi % 90.0) < 1e-9
            else p.res * math.sqrt(2.0)
        )
        # 직전 거리 검증: 이동 종료 시 예측 센서값 = d_f - L >= X + 여유
        d_avail = (
            float("inf")
            if self._front is None
            else self._front - p.margin_m
        )
        l_cmd = math.floor(min(length, d_avail) / step + 1e-9) * step
        if l_cmd < p.min_step - 1e-9:
            if path is not None and seg is not None:
                self._ban_segment(path, seg)
            self._log(
                f"전방 여유 부족 (d={_fmt_dist(self._front)}) → 재계획"
            )
            return None

        ux, uy = unit(psi)
        start_cell = self.map.cell_of(self.pose.x, self.pose.y)
        end_cell = self.map.cell_of(
            self.pose.x + ux * l_cmd, self.pose.y + uy * l_cmd
        )
        pair = (
            tuple(sorted((start_cell, end_cell)))
            if start_cell is not None and end_cell is not None
            else None
        )
        if pair is not None and pair in self.traversed:
            self.banned.add(pair)
            self._log("이미 다녀온 간선 → 금지 후 재계획 (진동 방지)")
            return None

        # HW 명령 전송
        h0 = getattr(self.car, "heading_deg", None)
        result = self.car.move(l_cmd, p.v_max)
        self.budget += 1
        self._log(
            f"[{self.budget:02d}] 이동 {l_cmd:.2f}m 방향 {self.pose.theta_deg:.0f}°"
        )
        if result == MoveResult.REFUSED:
            code = getattr(self.car, "last_refused_code", "?")
            if code == "ESTOP":
                self.fail_reason = "E-STOP 래치 거부 (move)"
                self._log("실패: " + self.fail_reason)
                return False
            # 실행 전 거부(OBSTACLE 등): 충돌 위험이 아닌 막힘 → 재계획
            if path is not None and seg is not None:
                self._ban_segment(path, seg)
            self._log(f"명령 거부(code={code}) → 간선 금지 후 재계획")
            return None
        if result == MoveResult.AEB_STOPPED:
            # 이동 중 새 장애물 → 실제 간 만큼 자세 갱신, 사라질 때까지 대기 후 재계획 (설계 5) AEB '재개')
            if not self._after_aeb_stop(1.0 if l_cmd >= 0 else -1.0, h0, "이동") and path is not None and seg is not None:
                self._ban_segment(path, seg)
            return None
        if result == MoveResult.ESTOPPED:
            self.fail_reason = "이동 중 긴급정지 발동"
            self._log("실패: 긴급정지 발동 → 즉시 실패")
            return False
        # 완료: done의 실측 이동거리(actual_mm)로 자세 스냅 (feedback 없으면 목표값)
        self._apply_move_feedback(l_cmd, h0)
        self._stall = 0
        if pair is not None:
            self.traversed.add(pair)
        return True

    def _apply_move_feedback(self, l_cmd: float, h0: float | None = None) -> None:
        """이동 완료 후 done의 실측값(actual_mm)으로 자세 보정.

        CarInterface 계약상 기본은 '정확히 l_cmd 만큼 이동'. 실 HW 어댑터가
        last_feedback에 done(OK)을 제공하면 실측 이동거리를 우선 쓴다.
        """
        fb = getattr(self.car, "last_feedback", None)
        actual = fb.get("actual_mm") if fb else None
        self._advance(float(actual) / 1000.0 if actual is not None else l_cmd, h0)

    # --- 후진 주차 단계 -----------------------------------------------------

    def _after_aeb_stop(self, sign: float, h0: float | None, what: str) -> bool:
        """AEB-L1(판단 TTC 제동)로 이동 중 섰을 때.

        done의 실측 이동거리만큼 자세를 옮기고, 진행 방향 초음파가 비워질 때까지 aeb_wait_s 동안 기다린다.
        비워지면 True, 끝까지 막혀 있으면 False.
        """
        p = self.params
        fb = getattr(self.car, "last_feedback", None)
        actual = fb.get("actual_mm") if fb else None
        self._advance(float(actual) / 1000.0 if actual is not None else 0.0, h0)
        info = getattr(self.car, "last_aeb", None) or {}
        self._log(
            f"AEB-L1 정지 ({what}): TTC {info.get('ttc_s')}s, {info.get('sensor')} {info.get('dist_mm')}mm, "
            f"실제 이동 {actual}mm → 장애물이 비킬 때까지 대기"
        )
        deadline = time.monotonic() + p.aeb_wait_s
        while True:
            front, rear = self.car.read_sonar()
            d = rear if sign < 0 else front
            if d is None or d > p.clearance_m + p.aeb_clear_extra_m:
                self._log(f"진행 방향 비었음 ({_fmt_dist(d)}) → 이어서 진행")
                return True
            if time.monotonic() >= deadline:
                self._log(f"{p.aeb_wait_s:.0f}초 기다려도 막힘 ({_fmt_dist(d)}) → 막힌 것으로 봄")
                return False
            time.sleep(p.aeb_poll_s)

    def _pmove(
        self,
        direction_deg: float,
        length: float,
        reverse: bool = False,
        what: str = "정밀 이동",
        _aeb_resume: int = 1,
    ) -> bool:
        """주차 단계의 정밀(격자 무관) 이동.

        회전(필요시) → swept 검증(INFLATED 허용, 실측 장애물은 차단) →
        회전 후 신규 폴링으로 진행 방향 필수 여유 검증 → 이동 → done 실측 스냅.
        실패 시 fail_reason을 남기고 False.
        """
        p = self.params
        if not self._rotate(direction_deg):
            return False
        # swept는 실제 이동 방향 기준: 후진이면 이동은 heading 반대쪽으로 일어난다
        sweep_dir = normalize_deg(direction_deg + (180.0 if reverse else 0.0))
        blocked, _ = self._swept_blocked(
            self.pose.x, self.pose.y, sweep_dir, length, allow_inflated=True
        )
        if blocked:
            self.fail_reason = f"{what}: swept area 차단"
            self._log("실패: " + self.fail_reason)
            return False
        # 회전 후 최신 센서값으로 재폴링 (진행 방향 여유는 실측 기준)
        front, rear = self.car.read_sonar()
        self.map.update_from_pose(
            self.pose, front, rear, p.sensor_offset, p.free_half_deg, p.inflation_cells
        )
        self._front, self._rear = front, rear
        self._capture_sonar_points(front, rear)
        if self._update_from_lidar():
            # 회전 후 라이다가 새 장애물을 봤으면 이동 영역을 다시 검사
            blocked, _ = self._swept_blocked(
                self.pose.x, self.pose.y, sweep_dir, length, allow_inflated=True
            )
            if blocked:
                self.fail_reason = f"{what}: swept area 차단 (라이다)"
                self._log("실패: " + self.fail_reason)
                return False
        d = rear if reverse else front
        if d is not None and length + p.clearance_m > d:
            self.fail_reason = (
                f"{what}: 진행 방향 여유 부족 "
                f"(측정 {_fmt_dist(d)}, 필요 {length + p.clearance_m:.2f}m)"
            )
            self._log("실패: " + self.fail_reason)
            return False
        dist = -length if reverse else length
        h0 = getattr(self.car, "heading_deg", None)
        retries = p.obstacle_retry
        while True:
            result = self.car.move(dist, p.v_max)
            self.budget += 1
            self._log(
                f"[{self.budget:02d}] {what}: {length:.3f}m "
                f"{'후진' if reverse else '전진'} (방향 {self.pose.theta_deg:.0f}°)"
            )
            code = getattr(self.car, "last_refused_code", "?")
            if not (result == MoveResult.REFUSED and code == "OBSTACLE" and retries > 0
                    and self.budget < p.budget):
                break
            # 출발 전 검사에서 초음파 한 번이 가깝게 튄 경우: 다시 재서 비어 있으면 한 번 더
            retries -= 1
            front, rear = self.car.read_sonar()
            d = rear if reverse else front
            if d is not None and length + p.clearance_m > d:
                break  # 정말 막힘
            self._log(f"장애물 거부인데 다시 재니 비어 있음 ({_fmt_dist(d)}) → 한 번 더 시도")
        if result == MoveResult.REFUSED:
            code = getattr(self.car, "last_refused_code", "?")
            self.fail_reason = (
                f"{what}: E-STOP 래치 거부" if code == "ESTOP"
                else f"{what}: 명령 거부 (code={code})"
            )
            self._log("실패: " + self.fail_reason)
            return False
        if result == MoveResult.AEB_STOPPED:
            fb = getattr(self.car, "last_feedback", None)
            done_m = abs(float(fb["actual_mm"])) / 1000.0 if fb and fb.get("actual_mm") is not None else 0.0
            if not self._after_aeb_stop(-1.0 if reverse else 1.0, h0, what):
                self.fail_reason = f"{what}: AEB-L1 정지 뒤 장애물이 안 사라짐"
                self._log("실패: " + self.fail_reason)
                return False
            rest = length - done_m
            if rest <= 0.01:
                self._stall = 0
                return True
            if _aeb_resume <= 0 or self.budget >= p.budget:
                self.fail_reason = f"{what}: AEB-L1 정지가 반복됨"
                self._log("실패: " + self.fail_reason)
                return False
            return self._pmove(direction_deg, rest, reverse, what + " (이어서)", _aeb_resume - 1)
        if result == MoveResult.ESTOPPED:
            self.fail_reason = f"{what}: 긴급정지 발동"
            self._log("실패: 긴급정지 발동 → 즉시 실패")
            return False
        fb = getattr(self.car, "last_feedback", None)
        actual = fb.get("actual_mm") if fb else None
        self._advance(float(actual) / 1000.0 if actual is not None else dist, h0)
        self._stall = 0
        return True

    def _lateral_offset(self) -> float:
        """진입 축의 법선(+90°) 방향 오프셋. + = 현재 위치가 법선 쪽."""
        ux, uy = unit(self.axis_deg)
        nx, ny = -uy, ux
        dx = self.entry_point[0] - self.pose.x
        dy = self.entry_point[1] - self.pose.y
        return dx * nx + dy * ny

    def _park_align_step(self) -> str:
        """② 정렬: 축 오프셋 보정(자유 각도) → 축 방향 회전(코 = 진입점 쪽)."""
        p = self.params
        lateral = self._lateral_offset()
        if abs(lateral) > p.align_tol_m:
            self._fix_count += 1
            if self._fix_count > p.max_parking_fix:
                self.fail_reason = (
                    f"진입 정렬 초과 시도 (옆 오차 {lateral*100:.1f}cm)"
                )
                self._log("실패: " + self.fail_reason)
                return "fail"
            side_deg = (
                self.normal_deg
                if lateral > 0
                else normalize_deg(self.normal_deg + 180.0)
            )
            if not self._pmove(side_deg, abs(lateral), what="옆 정렬"):
                return "fail"
            return "pending"
        if angle_diff_deg(self.pose.theta_deg, self.axis_deg) > p.angle_tol:
            if not self._rotate(self.axis_deg):
                return "fail"
            return "pending"
        return "ok"

    def _park_goal(self) -> tuple[float, float]:
        """차 중심을 세울 목표 = 칸 중심을 후진 방향(칸 안쪽)으로 park_depth_offset_m만큼 옮긴 점."""
        ux, uy = unit(self.axis_deg)
        o = self.params.park_depth_offset_m
        if self._offset_used is not None:
            o = min(o, self._offset_used)
        return (self.slot_center[0] - ux * o, self.slot_center[1] - uy * o)

    def _park_entry_step(self) -> str:
        """③ 진입: 슬롯 중심까지 남은 축 방향 거리를 정확히 후진.

        along = (pose − C)·u: 슬롯 중심에서 축 바깥쪽으로 나와 있는 거리.
        후진하면 along이 0이 된다.
        """
        ux, uy = unit(self.axis_deg)
        gx, gy = self._park_goal()
        along = (self.pose.x - gx) * ux + (self.pose.y - gy) * uy
        # 깊이 보정은 뒤 여유가 될 때만: 보정 없이 들어갈 만큼은 되는데 보정까지 다 하면 뒤가 모자라면
        # 되는 만큼만 더 들어감 (칸 뒤에 벽이 있을 때 보정 때문에 주차를 포기하지 않게)
        o = self.params.park_depth_offset_m
        if o > 0.0:
            along0 = along - o
            full = along
            if self._rear is not None:
                room = self._rear - self.params.clearance_m - 1e-6
                if along > room:
                    along = max(along0, room)
            # 지도상 칸 뒤 장애물(벽 등)에 이동 영역이 닿으면 닿지 않는 만큼만 (1 cm 단위)
            back = normalize_deg(self.axis_deg + 180.0)
            while along > along0 + 1e-9 and self._swept_blocked(
                self.pose.x, self.pose.y, back, along, allow_inflated=True
            )[0]:
                along = max(along0, along - 0.01)
            if along < full - 1e-9:
                if along - along0 < 0.005:
                    along = along0                    # 보정을 못 하면 예전과 똑같이
                self._log(
                    f"깊이 보정 {o * 100:.1f}cm 중 {max(0.0, along - along0) * 100:.1f}cm만 (칸 뒤 여유 부족)"
                )
            # 판정 단계도 실제로 한 만큼의 보정을 목표로 (못 한 보정 때문에 '위치 오차'로 보지 않게)
            self._offset_used = max(0.0, along - along0)
        if along <= self.params.parking_pos_tol_m:
            self._phase = "finish"  # 이미 들어옴 → 판정 단계로
            return "pending"
        self._phase = "finish"
        if not self._pmove(self.axis_deg, along, reverse=True, what="후진 진입"):
            return "fail"
        return "pending"

    def _park_finish_step(self) -> str:
        """④ 판정·보정: 슬롯 중심에 차체가 있는지, 없으면 최대 보정 횟수만큼."""
        p = self.params
        gx, gy = self._park_goal()
        ex_err = gx - self.pose.x
        ey_err = gy - self.pose.y
        pos_err = math.hypot(ex_err, ey_err)
        # 각도 판정은 HW가 실제로 맞출 수 있는 정밀도까지만 요구한다. 실측 방향을 쓰기 전에는
        # 회전 뒤 자세를 목표값으로 스냅했으므로 사실상 rotate_tol이 기준이었음 (같은 동작 유지)
        ang_tol = max(p.angle_tol, p.rotate_tol_deg, self._rot_floor)
        ang_ok = angle_diff_deg(self.pose.theta_deg, self.axis_deg) <= ang_tol
        if pos_err <= p.parking_pos_tol_m and ang_ok:
            return "ok"
        if pos_err <= p.parking_pos_tol_m:
            # 위치는 맞고 각도만: 칸 안 제자리 회전은 안전하고 싸므로 위치 보정 횟수와 따로 센다
            # (실차 회전은 몇 도씩 지나쳐서, 옆 보정 뒤 각도 보정이 한 번에 안 끝나는 경우가 많음)
            self._ang_fix_count += 1
            if self._ang_fix_count > p.max_angle_fix:
                self.fail_reason = (
                    f"주차 각도 보정 초과 (각도 {angle_diff_deg(self.pose.theta_deg, self.axis_deg):.1f}°)"
                )
                self._log("실패: " + self.fail_reason)
                return "fail"
            if not self._rotate(self.axis_deg):
                return "fail"
            return "pending"
        self._fix_count += 1
        if self._fix_count > p.max_parking_fix:
            self.fail_reason = (
                f"주차 보정 초과 (위치오차 {pos_err*100:.1f}cm, "
                f"각도 {angle_diff_deg(self.pose.theta_deg, self.axis_deg):.1f}°)"
            )
            self._log("실패: " + self.fail_reason)
            return "fail"
        ux, uy = unit(self.axis_deg)
        along = (-ex_err) * ux + (-ey_err) * uy    # + = 더 후진 필요, - = 지나침
        lat = ex_err * (-uy) + ey_err * ux         # + = 법선 쪽 보정 필요
        self._log(
            f"주차 오차: 위치 {pos_err*100:.1f}cm (옆 {lat*100:+.1f}cm, 축 {along*100:+.1f}cm)"
        )
        if abs(lat) > p.align_tol_m:
            side = (
                self.normal_deg
                if lat > 0
                else normalize_deg(self.normal_deg + 180.0)
            )
            if not self._pmove(side, abs(lat), what="주차 보정(옆)"):
                return "fail"
            return "pending"
        if abs(along) > p.parking_pos_tol_m:
            if not self._pmove(
                self.axis_deg, abs(along), reverse=(along > 0), what="주차 보정(축)"
            ):
                return "fail"
            return "pending"
        if not self._rotate(self.axis_deg):
            return "fail"
        return "pending"

    def _choose_wander(self) -> tuple[float | None, float]:
        """경로·탐사 모두 불가 시의 임기응변.

        도달 가능한 이웃 셀 중, 이동 후 새로 얻을 정보(unknown)가 가장 많은
        45도 방향 한 스텝을 고른다. INFLATED(추정 버퍼)는 허용한다
        (실측 장애물은 여전히 금지). 새 자세에서 폴링/재계획으로 탈출을 노린다.
        """
        p = self.params
        cur = self.map.cell_of(self.pose.x, self.pose.y)
        if cur is None:
            return (None, 0.0)
        cx, cy = self.map.cell_center(*cur)
        best: float | None = None
        best_score = 0.0
        best_len = 0.0
        for a in range(0, 360, 45):
            af = float(a)
            if (cur, af) in self._wander_fail or (cur, a) in self._rot_blocked:
                continue  # 이전에 실패한 방향 / 돌 공간 없는 방향 제외
            step = p.res if a % 90 == 0 else p.res * math.sqrt(2.0)
            ux, uy = unit(af)
            nb = self.map.cell_of(cx + ux * step, cy + uy * step)
            if nb is None or nb == cur:
                continue
            pair = tuple(sorted((cur, nb)))
            if pair in self.traversed:
                continue
            if self._swept_blocked(cx, cy, af, step, allow_inflated=True)[0]:
                continue
            fx, fy = cx + ux * step + ux * p.sensor_offset, cy + uy * step + uy * p.sensor_offset
            rx, ry = cx + ux * step - ux * p.sensor_offset, cy + uy * step - uy * p.sensor_offset
            cnt = self._unknown_along(fx, fy, af) + self._unknown_along(rx, ry, (a + 180) % 360)
            score = cnt - angle_diff_deg(self.pose.theta_deg, af) / 360.0 * 0.2
            if score > best_score:
                best_score = score
                best = af
                best_len = step
        return (best, best_len)

    def _update_tight(self) -> None:
        """OCCUPIED 셀에서 실차 회전 반경(앞뒤 중 긴 쪽·반폭 대각선 + 여유) 안의 셀 = 돌 공간 없음."""
        if self._tight_version == self.map.version:
            return
        self._tight_version = self.map.version
        self._tight = set()
        if self.params.turn_room_cost_mult <= 1.0:
            return
        f, r, w = self._body()
        reach = math.hypot(max(f, r), w)
        m = self.map
        k = int(math.ceil(reach / m.res))
        occ = list(zip(*((m.grid == int(Cell.OCCUPIED)).nonzero())))
        for iy, ix in occ:
            ox, oy = m.cell_center(ix, iy)
            for jy in range(iy - k, iy + k + 1):
                for jx in range(ix - k, ix + k + 1):
                    if not m.contains((jx, jy)):
                        continue
                    cx, cy = m.cell_center(jx, jy)
                    if math.hypot(cx - ox, cy - oy) <= reach:
                        self._tight.add((jx, jy))

    def _cell_mult(self):
        """A* 셀 비용 배수: 칸 위(진입 전) × 회전 공간 없는 곳."""
        p = self.params
        self._update_tight()
        ko, tight = self._keepout, self._tight
        if not ko and not tight:
            return None
        km, tm = p.slot_cost_mult, p.turn_room_cost_mult

        def mult(c):
            v = 1.0
            if c in ko:
                v *= km
            if c in tight:
                v *= tm
            return v

        return mult

    def _path_cost(self, path) -> float:
        """A* 경로의 비용 (planner와 같은 셀 비용 규칙)."""
        p = self.params
        mult = self._cell_mult()
        total = 0.0
        for a, b in zip(path, path[1:]):
            st = self.map.state(b)
            cf = p.unknown_cost if st == Cell.UNKNOWN else 1.0
            mm = mult(b) if mult else 1.0
            if mm > 1.0:
                cf = max(cf, p.unknown_cost) * mm
            total += math.hypot(b[0] - a[0], b[1] - a[1]) * cf
        return total

    def _recheck_entry(self) -> None:
        """첫 측정(라이다·초음파) 뒤, 아직 움직이기 전에 두 입구까지 경로 비용을 비교해 더 나은 쪽으로."""
        self._entry_rechecked = True
        if self._alt_entry is None:
            return
        p = self.params
        start = self.map.cell_of(self.pose.x, self.pose.y)
        axis_alt, e_alt = self._alt_entry
        g_alt = self.map.cell_of(*e_alt)
        if g_alt is None or self.map.state(g_alt) == Cell.OUTSIDE:
            return
        # 반대쪽 진입 자리가 이미 막혀 있으면 바꾸지 않음
        if self._swept_blocked(e_alt[0], e_alt[1], normalize_deg(axis_alt + 180.0), self.entry_dist,
                               allow_inflated=True)[0]:
            return

        def cost_to(goal):
            saved = self.goal_cell
            self.goal_cell = goal
            try:
                path = astar(self.map, start, goal, p.unknown_cost, self.banned,
                             edge_ok=self._edge_ok, cell_mult=self._cell_mult())
            finally:
                self.goal_cell = saved
            return None if path is None else self._path_cost(path)

        c_now = cost_to(self.goal_cell)
        c_alt = cost_to(g_alt)
        if c_alt is None or (c_now is not None and c_alt >= 0.8 * c_now):
            return
        old_axis, old_e = self.axis_deg, self.entry_point
        self._log(
            f"입구 다시 고름: 첫 측정에서 본 장애물 때문에 ({old_e[0]:.2f},{old_e[1]:.2f}) 쪽 경로 비용 "
            f"{'∞' if c_now is None else f'{c_now:.0f}'} → 반대쪽 ({e_alt[0]:.2f},{e_alt[1]:.2f}) {c_alt:.0f}"
        )
        self.axis_deg = axis_alt
        self.normal_deg = normalize_deg(axis_alt + 90.0)
        self.entry_point = e_alt
        self.target = e_alt
        self.goal_cell = g_alt
        self._alt_entry = (old_axis, old_e)
        self._edge_cache = {}

    def _make_keepout(self) -> None:
        """차 중심이 여기 오면 차체가 칸에 닿을 수 있는 셀 (칸 + 차 반대각선). 진입점까지 경로 비용을 크게 해 칸을 돌아가게 함."""
        self._keepout = set()
        p = self.params
        if p.slot_cost_mult <= 1.0:
            return
        cx, cy = self.slot_center
        # 차가 어느 방향으로 지나가도 모서리가 칸에 닿지 않게: 칸 + 차 반대각선
        hw = math.hypot(p.car_len / 2.0, p.car_wid / 2.0)
        poly = _rect_poly(cx, cy, self.phi, self.slot_len / 2.0 + hw, self.slot_wid / 2.0 + hw)
        xs = [q[0] for q in poly]
        ys = [q[1] for q in poly]
        ix0, iy0, ix1, iy1 = self.map.cell_range(min(xs), min(ys), max(xs), max(ys))
        for iy in range(iy0, iy1 + 1):
            for ix in range(ix0, ix1 + 1):
                if _point_in_poly(poly, *self.map.cell_center(ix, iy)):
                    self._keepout.add((ix, iy))

    # --- 반대쪽 입구로 바꾸기 (2026-12-04) ----------------------------------

    # 입구를 바꿔 봐야 소용없는 실패 (하드웨어·안전·예산)
    _NO_SWITCH = ("E-STOP", "긴급정지", "명령 예산 초과", "회전 명령에 차가 돌지 않음")

    def _switch_entry(self) -> bool:
        """처음 입구로 가다가(travel/정렬 단계) 막혀 실패했으면, 칸 축 반대쪽 입구로 목표를 바꾼다.

        지도는 그대로 이어 쓰고(새 입구까지 탐색 영역 K를 넓혀 복사), 계획 기록(금지 간선 등)만 새로 한다.
        반환: 바꿨으면 True (다시 실행), 못 바꾸면 False.
        """
        p = self.params
        if self._entry_switched or self._alt_entry is None:
            return False
        reason = self.fail_reason or ""
        # 진입점까지 가는 중·정렬 중 실패, 또는 진입점에서 후진 시작 전 거부(칸 뒤가 막힘)만 바꿈.
        # 칸에 들어간 뒤의 보정 실패는 바꾸지 않음.
        if self._phase not in ("travel", "align") and not reason.startswith("후진 진입:"):
            return False
        if any(k in reason for k in self._NO_SWITCH) or self.budget >= p.budget - 4:
            return False
        old_entry = self.entry_point
        axis, (ex, ey) = self._alt_entry
        self._entry_switched = True
        self._alt_entry = None
        self._log(
            f"입구 바꿈: ({old_entry[0]:.2f},{old_entry[1]:.2f}) 쪽 실패 ({reason}) "
            f"→ 반대쪽 진입점 ({ex:.2f},{ey:.2f}), 축 {axis:.1f}°"
        )
        # 탐색 영역 K를 새 진입점까지 넓힌 지도로 옮김 (본 것은 그대로)
        old = self.map
        cx, cy = self.slot_center
        pts = ((0.0, 0.0), (cx, cy), old_entry, (ex, ey), (self.pose.x, self.pose.y))
        kx0 = min(q[0] for q in pts) - p.w_expand
        kx1 = max(q[0] for q in pts) + p.w_expand
        ky0 = min(q[1] for q in pts) - p.w_expand
        ky1 = max(q[1] for q in pts) + p.w_expand
        new = GridMap((kx0 - p.res, ky0 - p.res, kx1 + p.res, ky1 + p.res), p.res)
        new.set_outside_k((kx0, ky0, kx1, ky1))
        for iy in range(old.ny):
            for ix in range(old.nx):
                st = Cell(int(old.grid[iy, ix]))
                if st in (Cell.UNKNOWN, Cell.OUTSIDE):
                    continue
                c = new.cell_of(*old.cell_center(ix, iy))
                if c is not None and new.state(c) != Cell.OUTSIDE:
                    new.set_cell(c[0], c[1], st)
        self.map = new
        self._make_keepout()
        self.axis_deg = axis
        self.normal_deg = normalize_deg(axis + 90.0)
        self.entry_point = (ex, ey)
        self.target = (ex, ey)
        self.goal_cell = self.map.cell_of(ex, ey)
        self._phase = "travel"
        self._fix_count = 0
        self._ang_fix_count = 0
        self.banned = set()
        self.traversed = set()
        self._wander_fail = set()
        self._edge_cache = {}
        self._rot_blocked = set()      # 셀 번호가 바뀌었으므로 새로
        self._sc_fail = set()
        self._sc_commit = None
        self._tight, self._tight_version = set(), -1
        self._entry_rechecked = True
        self._offset_used = None
        self._stall = 0
        self._pending_move = None
        self.fail_reason = None
        return True

    # --- 메인 루프 ---------------------------------------------------------

    def run(self) -> bool:
        """자동주차 (후진 진입) 실행. 성공 True, 실패 False.

        ① travel: 진입점 E(슬롯 축 위, 입구 앞)까지 45도 격자 루프로 기동
        ② align: 축 법선 옆 정렬 보정 → 축 방향 회전 (코가 진입점 쪽)
        ③ entry: 정확한 남은 거리만큼 후진 (후방 여유 검증)
        ④ finish: 위치·각도 판정, 미달 시 최대 보정 횟수만큼 보정
        """
        p = self.params
        target = self.perceptor.detect_target()
        cx, cy = target.x_m, target.y_m
        slot_len = target.slot_len_m or p.parking_slot_len_m
        slot_wid = target.slot_wid_m or p.parking_slot_wid_m

        # 진입 축: 슬롯 축의 두 방향 중, 진입점이 시작점에 가까운 쪽.
        # 진입점 E = 슬롯 중심 + 축방향 × (슬롯 반길이 + 차체 반장 + 여유)
        entry_dist = slot_len / 2.0 + p.car_len / 2.0 + p.entry_margin_m
        options = []
        for axis in (normalize_deg(target.phi_deg), normalize_deg(target.phi_deg + 180.0)):
            ux, uy = unit(axis)
            ex, ey = cx + ux * entry_dist, cy + uy * entry_dist
            options.append((math.hypot(ex, ey), axis, (ex, ey)))  # 시작점에서의 거리
        # 진입점까지 칸을 밟지 않고 돌아가는 거리로 고름 (같으면 직선 거리) — 2026-12-04
        if p.slot_cost_mult > 1.0:
            hw = math.hypot(p.car_len / 2.0, p.car_wid / 2.0)
            avoid = _rect_poly(cx, cy, target.phi_deg, slot_len / 2.0 + hw, slot_wid / 2.0 + hw)
            options = [
                (_detour_length((0.0, 0.0), e, avoid), d, a, e) for d, a, e in options
            ]
            options.sort(key=lambda o: (round(o[0], 3), o[1]))
            options = [(d, a, e) for _, d, a, e in options]
        else:
            options.sort(key=lambda o: o[0])
        _, self.axis_deg, (ex, ey) = options[0]
        # 처음 고른 입구가 막히면 쓸 반대쪽 입구 (2026-12-04)
        self._alt_entry = (options[1][1], options[1][2])
        self.normal_deg = normalize_deg(self.axis_deg + 90.0)
        self.slot_center = (cx, cy)
        self.entry_point = (ex, ey)
        self.slot_len = slot_len
        self.slot_wid = slot_wid
        self.entry_dist = entry_dist
        self._fix_count = 0
        self._ang_fix_count = 0
        self._phase = "travel"
        self.target = (ex, ey)  # 탐사 점수용 진행 목표 (진입점)
        self.phi = normalize_deg(target.phi_deg)  # 기록용

        # 탐색 영역 K: 시작점·슬롯 중심·진입점을 포함하는 AABB ± w_expand
        # 두 입구 모두 포함 (첫 측정 뒤 장애물을 보고 입구를 다시 고를 수 있게, 2026-12-04)
        pts = ((0.0, 0.0), (cx, cy), (ex, ey), self._alt_entry[1])
        kx0 = min(q[0] for q in pts) - p.w_expand
        kx1 = max(q[0] for q in pts) + p.w_expand
        ky0 = min(q[1] for q in pts) - p.w_expand
        ky1 = max(q[1] for q in pts) + p.w_expand
        self.map = GridMap(
            (kx0 - p.res, ky0 - p.res, kx1 + p.res, ky1 + p.res), p.res
        )
        self.map.set_outside_k((kx0, ky0, kx1, ky1))
        self._make_keepout()

        self.goal_cell = self.map.cell_of(ex, ey)  # travel 단계 격자 목표 = 진입점
        self.pose = Pose(0.0, 0.0, 0.0)
        self.budget = 0
        self.banned = set()
        self.traversed = set()
        self._wander_fail = set()
        self._edge_cache = {}
        self._stall = 0
        self._pending_move = None
        self._rot_floor = 0.0
        self._rot_nomove = 0
        self._rot_blocked = set()
        self._rot_was_blocked = False
        self._sc_fail = set()
        self._sc_commit = None
        self._tight, self._tight_version = set(), -1
        self._entry_rechecked = False
        self._offset_used = None
        self._lidar_pts, self._lidar_pose = [], None
        self._sonar_pts, self._sonar_pose = [], None
        self.fail_reason = None
        self.trace = []
        self._front = None
        self._rear = None
        self._entry_switched = False
        self._log(
            f"슬롯 중심=({cx:.2f},{cy:.2f}) 축={self.axis_deg:.1f}° "
            f"후진 진입, 진입점=({ex:.2f},{ey:.2f}) "
            f"슬롯 {slot_len*100:.0f}x{slot_wid*100:.0f}cm 격자={self.map.nx}x{self.map.ny}"
        )

        ok = self._main_loop()
        # 처음 입구로 실패했고 막힘 때문이면 반대쪽 입구로 한 번 더 (2026-12-04)
        while not ok and self._switch_entry():
            ok = self._main_loop()
        return ok

    def _main_loop(self) -> bool:
        """폴링 → 지도 갱신 → 단계 머신 반복. 성공 True, 실패 False (fail_reason 기록)."""
        p = self.params
        prev_version = -1
        self._entry_checked_version = -1
        while True:
            # 1) 정지 상태 폴링 → 지도 갱신
            front, rear = self.car.read_sonar()
            self.map.update_from_pose(
                self.pose,
                front,
                rear,
                p.sensor_offset,
                p.free_half_deg,
                p.inflation_cells,
            )
            self._front, self._rear = front, rear
            self._capture_sonar_points(front, rear)
            self._update_from_lidar()
            self._log(
                f"측정 @({self.pose.x:.2f},{self.pose.y:.2f},{self.pose.theta_deg:.1f}°) "
                f"전방={_fmt_dist(front)} 후방={_fmt_dist(rear)}"
            )
            # 지도가 실제로 바뀌면 정체 카운터 리셋
            if self.map.version != prev_version:
                self._stall = 0
                prev_version = self.map.version

            # 1-a) 첫 측정 뒤 (아직 명령 0개) 장애물을 보고 입구 다시 고르기 (2026-12-04)
            if self._phase == "travel" and not self._entry_rechecked and self.budget == 0:
                self._recheck_entry()

            # 1-b) 진입점에서 칸까지 후진할 자리가 실측 장애물로 막혔으면 더 헤매지 않고 실패
            #      → run()이 반대쪽 입구로 바꿔 다시 시도 (2026-12-04)
            if self._phase == "travel" and self.map.version != self._entry_checked_version:
                self._entry_checked_version = self.map.version
                ex_, ey_ = self.entry_point
                blk, cov = self._swept_blocked(
                    ex_, ey_, normalize_deg(self.axis_deg + 180.0), self.entry_dist,
                    allow_inflated=True,
                )
                if blk:
                    bad = [c for c in cov if self.map.state(c) in (Cell.OCCUPIED, Cell.OUTSIDE)]
                    self.fail_reason = "진입 자리 막힘 (진입점~칸 사이 장애물)"
                    self._log(f"진입 자리(진입점→칸 중심 + 차 길이 반)를 막은 셀: {self._cells_str(bad)}")
                    self._log("실패: " + self.fail_reason)
                    return False

            # 2) 예산 검사 (모든 단계의 명령 공통)
            if self.budget >= p.budget:
                self.fail_reason = f"명령 예산 초과 (N={p.budget})"
                self._log("실패: " + self.fail_reason)
                return False

            # 3) 단계 머신 (travel → align → entry → finish)
            if self._phase == "travel":
                # 진입점 도달 검사
                if math.hypot(self.pose.x - self.entry_point[0], self.pose.y - self.entry_point[1]) <= p.goal_tol:
                    self._log("진입점 도달 → 사이드 정렬")
                    self._phase = "align"
                    continue  # 이 반복의 travel 계획은 건너뛴다
            elif self._phase == "align":
                status = self._park_align_step()
                if status == "fail":
                    return False
                if status == "ok":
                    self._phase = "entry"
                continue
            elif self._phase == "entry":
                status = self._park_entry_step()
                if status == "fail":
                    return False
                continue
            elif self._phase == "finish":
                status = self._park_finish_step()
                if status == "ok":
                    self._log("주차 완료 → 성공")
                    return True
                if status == "fail":
                    return False
                continue

            # 3-b) 정체 감지: 명령 없이 재계획만 반복 중이면 강제 wander로
            #      새 자세를 만들어 루프를 깬다 (주머니 갇힘 / 오프래티스 차단 대응)
            if self._stall > p.stall_limit:
                psi_w, length_w = self._choose_wander()
                if psi_w is None:
                    self.fail_reason = "계획 정체 & 탈출 불가"
                    self._log("실패: 재계획 정체, 새로 볼 방향 없음")
                    return False
                self._log(f"정체 감지 (>{p.stall_limit}) → 강제 wander")
                if angle_diff_deg(self.pose.theta_deg, psi_w) > 1e-6:
                    if not self._rotate(psi_w):
                        return False
                    if self._rot_was_blocked:
                        cur_w = self.map.cell_of(self.pose.x, self.pose.y)
                        self._wander_fail.add((cur_w, psi_w))
                        continue
                # 회전 완료 후 다음 폴링에서 예약 이동 실행 (중간에 계획기가 가로채지 않게)
                self._pending_move = (psi_w, length_w)
                continue

            # 3-c) wander 예약 이동 실행: 회전한 방향으로 반드시 한 스텝 전진
            if self._pending_move is not None:
                psi_w, length_w = self._pending_move
                self._pending_move = None
                cur = self.map.cell_of(self.pose.x, self.pose.y)
                wkey = (cur, psi_w) if cur is not None else None
                if not self._swept_blocked(
                    self.pose.x, self.pose.y, psi_w, length_w, allow_inflated=True
                )[0]:
                    result = self._execute_move(psi_w, length_w)
                    if result is False:
                        return False
                    if result is None:
                        self._stall += 1
                        if wkey is not None:
                            self._wander_fail.add(wkey)
                else:
                    self._stall += 1
                    if wkey is not None:
                        self._wander_fail.add(wkey)
                continue

            # 4) 경로 계획 (기하 실행 가능성 검증 포함)
            start_cell = self.map.cell_of(self.pose.x, self.pose.y)
            path = astar(
                self.map,
                start_cell,
                self.goal_cell,
                p.unknown_cost,
                self.banned,
                edge_ok=self._edge_ok,
                cell_mult=self._cell_mult(),
            )
            # 4-b) 경로·탐사 모두 불가 → 임기응변(wander):
            #      도달 가능한 이웃 셀 중 이동 후 새로 얻을 정보가 가장 많은
            #      방향으로 한 스텝 이동해, 새 자세에서 정보를 얻어 탈출 시도.
            if path is None or len(path) < 2:
                probe_dir = self._choose_probe()
                if probe_dir is None:
                    psi_w, length_w = self._choose_wander()
                    if psi_w is None:
                        self.fail_reason = "경로 없음 & 탐사 불가"
                        self._log("실패: 경로 없음 & 새로 볼 방향 없음")
                        return False
                    if angle_diff_deg(self.pose.theta_deg, psi_w) > 1e-6:
                        if not self._rotate(psi_w):
                            return False
                        if self._rot_was_blocked:
                            cur_w = self.map.cell_of(self.pose.x, self.pose.y)
                            self._wander_fail.add((cur_w, psi_w))
                            self._stall += 1
                            continue
                    # 회전 후 예약 이동 (중간에 계획기가 가로채지 않게)
                    self._pending_move = (psi_w, length_w)
                    continue
                if angle_diff_deg(self.pose.theta_deg, probe_dir) < 1e-6:
                    self.fail_reason = "경로 없음 & 탐사 불가"
                    self._log("실패: 경로 없음 & 새로 볼 방향 없음")
                    return False
                if not self._rotate(probe_dir):
                    return False
                continue

            # 5) 이동 스텝
            # 5-a) 계단처럼 꺾이는 구간은 비스듬한 지름길로 (2026-12-04)
            cur = self.map.cell_of(self.pose.x, self.pose.y)
            sc = None
            if self._sc_commit is not None and self._sc_commit[0] == cur:
                # 방금 이 지름길 방향으로 돌았음: 다시 계산하지 말고 그대로 (회전 왕복 방지)
                tcell = self._sc_commit[1]
                if tcell in path:
                    tx, ty = self.map.cell_center(*tcell)
                    L = math.hypot(tx - self.pose.x, ty - self.pose.y)
                    a = math.degrees(math.atan2(ty - self.pose.y, tx - self.pose.x))
                    if L <= p.l_max + 1e-9 and not self._swept_blocked(
                        self.pose.x, self.pose.y, a, L, allow_inflated=(tcell == self.goal_cell)
                    )[0]:
                        sc = (a, L, tcell)
            self._sc_commit = None
            if sc is None:
                sc = self._shortcut(path)
            if sc is not None:
                psi, length, tcell = sc
                if angle_diff_deg(self.pose.theta_deg, psi) > 1e-6:
                    if (cur, int(round(psi)) % 360) in self._rot_blocked:
                        self._sc_fail.add((cur, tcell))
                        continue
                    if not self._rotate(psi):
                        return False
                    if self._rot_was_blocked:
                        self._sc_fail.add((cur, tcell))
                        continue
                    if angle_diff_deg(self.pose.theta_deg, psi) > 1e-6:
                        self._sc_commit = (cur, tcell)   # 실제로 돌았으면 다음 폴링 뒤 이어서 이동
                        continue
                result = self._execute_move(self.pose.theta_deg, length, exact=True)
                if result is False:
                    return False
                if result is None:
                    self._sc_fail.add((cur, tcell))
                    self._stall += 1
                continue

            psi, length, seg = self._pick_segment(path)
            if psi is None:
                self._ban_segment(path, seg)
                self._stall += 1
                self._log("세그먼트 차단 → 간선 금지 후 재계획")
                continue
            if angle_diff_deg(self.pose.theta_deg, psi) > 1e-6:
                cur = self.map.cell_of(self.pose.x, self.pose.y)
                if (cur, int(round(psi)) % 360) in self._rot_blocked:
                    self._ban_segment(path, seg)
                    self._stall += 1
                    continue
                if not self._rotate(psi):
                    return False
                if self._rot_was_blocked:
                    self._ban_segment(path, seg)
                    self._stall += 1
                continue

            result = self._execute_move(psi, length, path, seg)
            if result is False:
                return False
            if result is None:
                self._stall += 1
