"""상단 라이다 장애물 점 → 격자 지도 (2026-12-03 추가).

초음파 지도 갱신(GridMap.update_from_pose / mark_ray)은 그대로 두고, 그 뒤에 라이다가 본 장애물 셀만 더한다.
- 라이다는 차 위에 달려 라이다 높이만큼 키 큰 물체만 본다. 그래서 '여기 장애물 있음'(OCCUPIED)만 쓰고,
  '여기 비었음'(FREE)은 쓰지 않는다. 라이다 높이에서 비어도 그 아래(초음파 높이)는 막혀 있을 수 있음.
- 한 번 튄 점을 거르려고, 정지 후 새로 돈 여러 바퀴 중 min_scans 바퀴 모두에 찍힌 셀만 장애물로 본다.
- 표시 방식은 초음파 히트와 같음: 셀 = OCCUPIED, 주변 inflation 반경의 UNKNOWN 셀 = INFLATED.
  OUTSIDE(탐색 영역 밖) 셀은 바꾸지 않는다.
"""

from __future__ import annotations

import math
from collections import Counter
from typing import Iterable, Protocol, Sequence

from .geometry import Pose
from .grid_map import Cell, GridMap


class ObstacleSource(Protocol):
    """판단이 쓰는 라이다 모양 (인지 lidar.Lidar가 이 모양을 가짐)."""

    min_scans: int

    def read_obstacle_scans(self) -> Sequence[Iterable[tuple[float, float]]]:
        """차가 멈춘 뒤 새로 돈 바퀴들. 바퀴마다 차량 좌표계 점 [(x, y), ...] (m, X 전방 / Y 왼쪽 +)."""
        ...


def mark_lidar_obstacles(
    grid: GridMap,
    pose: Pose,
    scans: Sequence[Iterable[tuple[float, float]]],
    min_scans: int,
    inflation_cells: int,
    new_cells: list | None = None,
) -> tuple[int, int]:
    """라이다 바퀴들을 지도에 반영. 반환 (받은 점 수, 새로 OCCUPIED가 된 셀 수).

    new_cells를 주면 새로 OCCUPIED가 된 셀 번호를 거기에 넣어 줌 (로그용).
    """
    c, s = math.cos(math.radians(pose.theta_deg)), math.sin(math.radians(pose.theta_deg))
    hits: Counter = Counter()
    n_pts = 0
    for pts in scans:
        cells = set()
        for vx, vy in pts:
            n_pts += 1
            wx = pose.x + c * vx - s * vy
            wy = pose.y + s * vx + c * vy
            cell = grid.cell_of(wx, wy)
            if cell is not None:
                cells.add(cell)
        hits.update(cells)                       # 바퀴마다 셀당 1번만 셈
    need = max(1, min(int(min_scans), len(scans)))
    new = 0
    buffer_r = inflation_cells * grid.res + grid.res * 0.5
    for (ix, iy), k in hits.items():
        if k < need:
            continue
        st = grid.state((ix, iy))
        if st == Cell.OUTSIDE:
            continue
        if st != Cell.OCCUPIED:
            grid.set_cell(ix, iy, Cell.OCCUPIED)
            new += 1
            if new_cells is not None:
                new_cells.append((ix, iy))
        hx, hy = grid.cell_center(ix, iy)
        x0, y0, x1, y1 = grid.cell_range(hx - buffer_r, hy - buffer_r, hx + buffer_r, hy + buffer_r)
        for jy in range(y0, y1 + 1):
            for jx in range(x0, x1 + 1):
                if grid.state((jx, jy)) != Cell.UNKNOWN:
                    continue
                cx, cy = grid.cell_center(jx, jy)
                if math.hypot(cx - hx, cy - hy) <= buffer_r:
                    grid.set_cell(jx, jy, Cell.INFLATED)
    return n_pts, new
