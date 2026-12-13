"""5cm 격자 점유 지도 (occupancy grid)."""

from __future__ import annotations

import math
from enum import IntEnum

import numpy as np

from .geometry import Pose, normalize_deg, unit

SONAR_MAX_M = 1.0  # 초음파 최대 측정 거리


class Cell(IntEnum):
    UNKNOWN = 0  # 아직 관측되지 않음
    FREE = 1  # 비어 있음이 확인됨
    INFLATED = 2  # 장애물 인접 추정 여유 버퍼 (OCCUPIED 주변 확장)
    OCCUPIED = 3  # 실측된 장애물 셀
    OUTSIDE = 4  # 탐색 영역 K 바깥


class GridMap:
    """축정렬 격자 지도. grid[iy, ix] 형태로 저장한다."""

    def __init__(self, bounds: tuple[float, float, float, float], res: float = 0.05):
        xmin, ymin, xmax, ymax = bounds
        self.res = float(res)
        self.xmin = float(xmin)
        self.ymin = float(ymin)
        self.nx = max(1, int(math.ceil((xmax - xmin) / res)))
        self.ny = max(1, int(math.ceil((ymax - ymin) / res)))
        self.grid = np.full((self.ny, self.nx), int(Cell.UNKNOWN), dtype=np.uint8)
        self.version = 0  # 지도가 바뀔 때마다 증가 (정체 감지용)
        self.cell_epoch: dict[tuple[int, int], int] = {}  # 셀별 마지막 변경 epoch
        self._epoch = 0

    # --- 기본 조회 ---------------------------------------------------------

    def contains(self, cell: tuple[int, int]) -> bool:
        ix, iy = cell
        return 0 <= ix < self.nx and 0 <= iy < self.ny

    def cell_of(self, x: float, y: float) -> tuple[int, int] | None:
        ix = int(math.floor((x - self.xmin) / self.res))
        iy = int(math.floor((y - self.ymin) / self.res))
        if self.contains((ix, iy)):
            return (ix, iy)
        return None

    def cell_center(self, ix: int, iy: int) -> tuple[float, float]:
        return (self.xmin + (ix + 0.5) * self.res, self.ymin + (iy + 0.5) * self.res)

    def state(self, cell: tuple[int, int]) -> Cell:
        return Cell(int(self.grid[cell[1], cell[0]]))

    def set_cell(self, ix: int, iy: int, state: Cell) -> None:
        s = int(state)
        if int(self.grid[iy, ix]) != s:
            self.grid[iy, ix] = s
            self.version += 1  # 실제 상태 변화만 정체 감지에 반영
            self._epoch += 1
            self.cell_epoch[(ix, iy)] = self._epoch

    def epoch_of(self, cell: tuple[int, int]) -> int:
        """셀의 마지막 변경 epoch. 변경된 적 없으면 -1 (간선 검증 캐시용)."""
        return self.cell_epoch.get(cell, -1)

    def cell_range(
        self, x0: float, y0: float, x1: float, y1: float
    ) -> tuple[int, int, int, int]:
        """사각형 영역을 덮는 셀 인덱스 범위 (포함 양단). 지도 경계로 클램프."""
        ix0 = max(0, int(math.floor((min(x0, x1) - self.xmin) / self.res)))
        iy0 = max(0, int(math.floor((min(y0, y1) - self.ymin) / self.res)))
        ix1 = min(self.nx - 1, int(math.floor((max(x0, x1) - self.xmin) / self.res)))
        iy1 = min(self.ny - 1, int(math.floor((max(y0, y1) - self.ymin) / self.res)))
        return (ix0, iy0, ix1, iy1)

    # --- 탐색 영역 K -------------------------------------------------------

    def set_outside_k(self, k_bounds: tuple[float, float, float, float]) -> None:
        """K 바깥 셀을 OUTSIDE로 표시."""
        kx0, ky0, kx1, ky1 = k_bounds
        for iy in range(self.ny):
            for ix in range(self.nx):
                cx, cy = self.cell_center(ix, iy)
                if not (kx0 <= cx <= kx1 and ky0 <= cy <= ky1):
                    self.set_cell(ix, iy, Cell.OUTSIDE)

    # --- 초음파 레이 반영 ---------------------------------------------------

    def mark_ray(
        self,
        ox: float,
        oy: float,
        direction_deg: float,
        dist: float | None,
        free_half_deg: float,
        inflation_cells: int,
    ) -> None:
        """한 개의 초음파 레이 측정값을 지도에 반영.

        - dist None(리턴 없음): 원점에서 max_range 직전까지 원뿔 내부 = FREE
        - dist 있음: 원점에서 dist 직전까지 원뿔 내부 = FREE,
          dist 지점 셀 = OCCUPIED, 그 주변에 원형 버퍼로 INFLATED 셀 마킹
          (실측 장애물과 추정 버퍼를 구분: 버퍼 셀은 통행에는 차단되지만
           목표 셀 최종 접근 시에는 예외 허용된다)

        측정값은 "원뿔 안 가장 가까운 표면까지의 거리"이므로,
        원뿔 내부이고 원점으로부터 dist보다 가까운 영역은 확실한 free 공간이다.
        """
        if dist is None:
            d_free = SONAR_MAX_M - self.res * 0.6
        else:
            d_free = max(0.0, dist - self.res * 0.6)

        ux, uy = unit(direction_deg)
        ix0, iy0, ix1, iy1 = self.cell_range(
            ox - d_free - self.res,
            oy - d_free - self.res,
            ox + d_free + self.res,
            oy + d_free + self.res,
        )
        for iy in range(iy0, iy1 + 1):
            for ix in range(ix0, ix1 + 1):
                cx, cy = self.cell_center(ix, iy)
                vx, vy = cx - ox, cy - oy
                r = math.hypot(vx, vy)
                if r < 1e-9 or r >= d_free:
                    continue
                cosd = (vx * ux + vy * uy) / r
                if cosd <= 0.0:
                    continue  # 뒤쪽
                delta = math.degrees(math.acos(min(1.0, cosd)))
                if delta > free_half_deg:
                    continue  # 빔 원뿔 밖
                s = Cell(int(self.grid[iy, ix]))
                if s in (Cell.UNKNOWN, Cell.FREE):
                    self.set_cell(ix, iy, Cell.FREE)

        if dist is not None:
            hx, hy = ox + ux * dist, oy + uy * dist
            hit = self.cell_of(hx, hy)
            if hit is not None:
                hix, hiy = hit
                if Cell(int(self.grid[hiy, hix])) != Cell.OUTSIDE:
                    self.set_cell(hix, hiy, Cell.OCCUPIED)
                # 원형 버퍼: 히트 지점으로부터 inflation 반경(+반 셀) 이내 셀.
                # UNKNOWN 셀만 버퍼로 바꾼다 (측정된 free 증거는 유지).
                buffer_r = inflation_cells * self.res + self.res * 0.5
                ix0, iy0, ix1, iy1 = self.cell_range(
                    hx - buffer_r, hy - buffer_r, hx + buffer_r, hy + buffer_r
                )
                for iy in range(iy0, iy1 + 1):
                    for ix in range(ix0, ix1 + 1):
                        if Cell(int(self.grid[iy, ix])) != Cell.UNKNOWN:
                            continue
                        cx, cy = self.cell_center(ix, iy)
                        if math.hypot(cx - hx, cy - hy) <= buffer_r:
                            self.set_cell(ix, iy, Cell.INFLATED)

    def update_from_pose(
        self,
        pose: Pose,
        front: float | None,
        rear: float | None,
        sensor_offset: float,
        free_half_deg: float,
        inflation_cells: int,
    ) -> None:
        """정지 자세에서의 전·후방 측정값 2레이를 지도에 반영."""
        ux, uy = unit(pose.theta_deg)
        off = sensor_offset
        # 전방 레이
        self.mark_ray(
            pose.x + ux * off,
            pose.y + uy * off,
            pose.theta_deg,
            front,
            free_half_deg,
            inflation_cells,
        )
        # 후방 레이 (한 자세에서 공짜로 얻는 두 번째 방향)
        self.mark_ray(
            pose.x - ux * off,
            pose.y - uy * off,
            normalize_deg(pose.theta_deg + 180.0),
            rear,
            free_half_deg,
            inflation_cells,
        )

    # --- 시각화 ------------------------------------------------------------

    def render_ascii(
        self,
        pose: Pose | None = None,
        target: tuple[float, float] | None = None,
    ) -> str:
        symbols = {
            Cell.UNKNOWN: ".",
            Cell.FREE: " ",
            Cell.INFLATED: "-",
            Cell.OCCUPIED: "#",
            Cell.OUTSIDE: "+",
        }
        start_cell = self.cell_of(0.0, 0.0)
        goal_cell = self.cell_of(*target) if target else None
        car_cell = self.cell_of(pose.x, pose.y) if pose else None
        lines = []
        for iy in range(self.ny - 1, -1, -1):
            row = []
            for ix in range(self.nx):
                ch = symbols[Cell(int(self.grid[iy, ix]))]
                if start_cell == (ix, iy):
                    ch = "S"
                if goal_cell == (ix, iy):
                    ch = "D"
                if car_cell == (ix, iy):
                    ch = "C"
                row.append(ch)
            lines.append("".join(row))
        return "\n".join(lines)
