import math

from parking_nav.grid_map import Cell, GridMap
from parking_nav.planner import astar


def make_map():
    return GridMap((-0.25, -0.25, 1.25, 1.25), res=0.05)


def test_astar_empty_map():
    m = make_map()
    start = m.cell_of(0.0, 0.0)
    goal = m.cell_of(1.0, 1.0)
    path = astar(m, start, goal)
    assert path is not None
    assert path[0] == start and path[-1] == goal


def test_astar_around_wall():
    m = make_map()
    # 가로 벽: y=0.5 근처 셀 행을 x=0.0..1.0 구간 occupied로 지정
    for x in [i * 0.05 for i in range(5, 25)]:
        c = m.cell_of(x, 0.5)
        m.set_cell(c[0], c[1], Cell.OCCUPIED)
        m.set_cell(c[0], c[1] + 1, Cell.OCCUPIED)
    start = m.cell_of(0.5, 0.0)
    goal = m.cell_of(0.5, 1.0)
    path = astar(m, start, goal)
    assert path is not None
    for cell in path[1:-1]:
        assert m.state(cell) != Cell.OCCUPIED


def test_astar_blocked():
    m = make_map()
    # 시작(0.5,0.5)과 목표(0.5,0.7) 사이를 가로지르는 가로 벽
    start = m.cell_of(0.5, 0.5)
    goal = m.cell_of(0.5, 0.7)
    wall_iy = (start[1] + goal[1]) // 2
    for ix in range(m.nx):
        m.set_cell(ix, wall_iy, Cell.OCCUPIED)
        m.set_cell(ix, wall_iy + 1, Cell.OCCUPIED)
    assert astar(m, start, goal) is None


def test_astar_start_equals_goal():
    m = make_map()
    c = m.cell_of(0.3, 0.3)
    assert astar(m, c, c) == [c]


def test_astar_refuses_measured_obstacle_goal():
    """실측 장애물(OCCUPIED) 목표 셀은 진입하지 않는다 (v2 정책)."""
    m = make_map()
    goal = m.cell_of(0.5, 0.5)
    m.set_cell(goal[0], goal[1], Cell.OCCUPIED)
    start = m.cell_of(0.4, 0.4)
    assert astar(m, start, goal) is None
