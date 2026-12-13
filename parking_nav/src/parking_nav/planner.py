"""격자 위 A* 경로 계획 (8방향 = 45도 단위 이동)."""

from __future__ import annotations

import heapq
import math

from .grid_map import Cell, GridMap

_DIRS8 = [
    (1, 0, 1.0),
    (1, 1, math.sqrt(2)),
    (0, 1, 1.0),
    (-1, 1, math.sqrt(2)),
    (-1, 0, 1.0),
    (-1, -1, math.sqrt(2)),
    (0, -1, 1.0),
    (1, -1, math.sqrt(2)),
]


def astar(
    grid: GridMap,
    start: tuple[int, int],
    goal: tuple[int, int],
    unknown_cost: float = 30.0,
    banned_edges: set | None = None,
    edge_ok=None,
    max_expansions: int = 5000,
    cell_mult=None,
) -> list[tuple[int, int]] | None:
    """start 셀에서 goal 셀까지 8방향 최단 경로.

    - FREE: 통과 가능 (기본 비용)
    - INFLATED: 장애물 추정 여유 버퍼 — 계획상으로는 통과 가능(기본 비용)하되,
      실제 통행 가능 여부는 edge_ok(swept area 검증)가 판단한다
    - UNKNOWN: 통과 가능하되 높은 페널티 (선호: 확인된 free 경로)
    - OCCUPIED: 통과 불가. measured 장애물 셀이므로 예외 없음.
      (주차칸이 벽 근처라 goal 셀이 INFLATED인 경우는 edge_ok의
       goal 접근 예외로 처리한다)
    - OUTSIDE: 통과 불가
    - banned_edges: 차단된 (셀A, 셀B) 인접 간선 집합 (재계획 시 우회 유도)
    - edge_ok: 실행 가능성 검사 콜백 (from_cell, to_cell) -> bool.
      차체 swept area 검증 등 기하 도달성을 계획 단계에 반영한다.
    - cell_mult: 셀별 추가 비용 배수 콜백 (cell) -> float (2026-12-04, 주차칸 위 통과 억제용).
      1보다 크면 그 셀 비용 = max(기본 비용, unknown_cost) × 배수. None이면 예전과 같음.
    """
    if start is None or goal is None:
        return None
    if grid.state(goal) == Cell.OUTSIDE:
        return None
    if start == goal:
        return [start]

    banned = banned_edges or set()

    def cost_factor(cell: tuple[int, int]) -> float | None:
        s = grid.state(cell)
        if s in (Cell.FREE, Cell.INFLATED):
            return 1.0
        if s == Cell.UNKNOWN:
            return unknown_cost
        return None  # OCCUPIED, OUTSIDE 통과 불가

    def h(cell: tuple[int, int]) -> float:
        dx = abs(cell[0] - goal[0])
        dy = abs(cell[1] - goal[1])
        return (dx + dy) + (math.sqrt(2.0) - 2.0) * min(dx, dy)

    open_heap: list[tuple[float, int, tuple[int, int]]] = [(h(start), 0, start)]
    g_score = {start: 0.0}
    came_from: dict[tuple[int, int], tuple[int, int]] = {}
    counter = 1
    closed: set[tuple[int, int]] = set()
    expansions = 0

    while open_heap:
        if expansions > max_expansions:
            return None  # 탐색 한도 초과 (이상 거대 지도 방어)
        expansions += 1
        _, _, cur = heapq.heappop(open_heap)
        if cur in closed:
            continue
        closed.add(cur)
        if cur == goal:
            path = [cur]
            while cur in came_from:
                cur = came_from[cur]
                path.append(cur)
            path.reverse()
            return path
        x, y = cur
        for dx, dy, base in _DIRS8:
            nb = (x + dx, y + dy)
            if nb in closed or not grid.contains(nb):
                continue
            cf = cost_factor(nb)
            if cf is None:
                continue
            if cell_mult is not None:
                m = cell_mult(nb)
                if m > 1.0:
                    # 이미 비었다고 확인된 셀이라도 '모르는 셀'보다 싸지 않게 (칸 위 FREE 셀로 지름길 방지)
                    cf = max(cf, unknown_cost) * m
            edge = (min(cur, nb), max(cur, nb))
            if edge in banned:
                continue
            if edge_ok is not None and not edge_ok(cur, nb):
                continue  # 기하적으로 불가능한 간선
            ng = g_score[cur] + base * cf
            if ng < g_score.get(nb, math.inf):
                g_score[nb] = ng
                came_from[nb] = cur
                heapq.heappush(open_heap, (ng + h(nb), counter, nb))
                counter += 1
    return None

