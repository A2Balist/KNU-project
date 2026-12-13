"""기하 유틸리티: 좌표, 각도, 다각형 연산.

좌표계: 상대좌표계 (RC카 초기 위치 (0,0), 초기 방향 0 deg).
각도: 반시계(CCW) 방향이 양수. 단위는 deg. 거리 단위는 m.
"""

from __future__ import annotations

import math
from dataclasses import dataclass


@dataclass
class Pose:
    """자세 (위치 + 방향)."""

    x: float
    y: float
    theta_deg: float

    def moved(self, distance: float) -> "Pose":
        """현재 방향으로 distance 만큼 이동한 자세 (전방 +, 후방 -)."""
        ux, uy = unit(self.theta_deg)
        return Pose(self.x + ux * distance, self.y + uy * distance, self.theta_deg)


def normalize_deg(a: float) -> float:
    """각도를 (-180, 180] 범위로 정규화."""
    return (a + 180.0) % 360.0 - 180.0


def angle_diff_deg(a: float, b: float) -> float:
    """두 각도의 절대 차 (0..180)."""
    return abs(normalize_deg(a - b))


def round_dir_45(deg: float) -> int:
    """가장 가까운 45도 단위 방향 (0, 45, ..., 315)."""
    k = int(math.floor(deg / 45.0 + 0.5))
    return (k * 45) % 360


def unit(deg: float) -> tuple[float, float]:
    """각도 단위 벡터."""
    rad = math.radians(deg)
    return (math.cos(rad), math.sin(rad))


def convex_hull(points: list[tuple[float, float]]) -> list[tuple[float, float]]:
    """Andrew monotone chain 볼록 껍질. 입력보다 작거나 같은 크기 반환."""
    pts = sorted(set(points))
    if len(pts) <= 2:
        return pts

    def cross(o, a, b):
        return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])

    lower: list[tuple[float, float]] = []
    for p in pts:
        while len(lower) >= 2 and cross(lower[-2], lower[-1], p) <= 0:
            lower.pop()
        lower.append(p)
    upper: list[tuple[float, float]] = []
    for p in reversed(pts):
        while len(upper) >= 2 and cross(upper[-2], upper[-1], p) <= 0:
            upper.pop()
        upper.append(p)
    return lower[:-1] + upper[:-1]


def poly_aabb_intersect(
    poly: list[tuple[float, float]],
    xmin: float,
    ymin: float,
    xmax: float,
    ymax: float,
) -> bool:
    """볼록 다각형과 축정렬 사각형(AABB)의 교차 여부 (SAT).

    경계에 '접촉'하는 경우는 분리된 것으로 판정한다.
    셀은 장애물 범위를 과대근사(최대 반 셀)하므로, 접촉까지 차단하면
    이중 보수가 되어 실제 존재하는 통로까지 막히게 된다.
    """
    axes: list[tuple[float, float]] = [(1.0, 0.0), (0.0, 1.0)]
    n = len(poly)
    for i in range(n):
        x1, y1 = poly[i]
        x2, y2 = poly[(i + 1) % n]
        ex, ey = x2 - x1, y2 - y1
        norm = math.hypot(ex, ey)
        if norm < 1e-12:
            continue
        axes.append((-ey / norm, ex / norm))

    for ax, ay in axes:
        pmin = pmax = None
        for x, y in poly:
            pr = ax * x + ay * y
            pmin = pr if pmin is None else min(pmin, pr)
            pmax = pr if pmax is None else max(pmax, pr)
        cx = ax * (xmin + xmax) / 2.0 + ay * (ymin + ymax) / 2.0
        radius = abs(ax) * (xmax - xmin) / 2.0 + abs(ay) * (ymax - ymin) / 2.0
        if pmax <= cx - radius or pmin >= cx + radius:
            return False
    return True
