import math

from parking_nav.geometry import Pose
from parking_nav.grid_map import Cell, GridMap


def make_map():
    return GridMap((-1.0, -1.0, 1.0, 1.0), res=0.05)


def test_cell_lookup():
    m = make_map()
    assert m.cell_of(0.0, 0.0) is not None
    assert m.cell_of(5.0, 0.0) is None
    ix, iy = m.cell_of(0.0, 0.0)
    cx, cy = m.cell_center(ix, iy)
    assert abs(m.xmin + (ix + 0.5) * 0.05 - cx) < 1e-9


def test_ray_front_hit():
    m = make_map()
    m.update_from_pose(
        Pose(0.0, 0.0, 0.0), front=0.4, rear=None, sensor_offset=0.10,
        free_half_deg=7.5, inflation_cells=2,
    )
    # 전방 0.4m 장애물: 센서(0.1,0) 기준 free 구간 r < 0.37
    # (셀 중심은 y=±0.025에 위치 + 빔 반각 7.5° → 축선 근처 셀만 free 판정)
    assert m.state(m.cell_of(0.4, 0.0)) == Cell.FREE
    # 히트 지점(0.5,0) 셀과 inflation → occupied
    assert m.state(m.cell_of(0.5, 0.0)) == Cell.OCCUPIED
    # 그 너머는 미관측
    assert m.state(m.cell_of(0.8, 0.0)) == Cell.UNKNOWN
    # 후방 리턴 없음 → 후방 1m 직전까지 free
    assert m.state(m.cell_of(-0.8, 0.0)) == Cell.FREE


def test_ray_no_return_free_cone():
    m = make_map()
    m.update_from_pose(
        Pose(0.0, 0.0, 90.0), front=None, rear=None, sensor_offset=0.10,
        free_half_deg=7.5, inflation_cells=2,
    )
    # 위쪽(y+)으로 1m까지 free, 좌우 원뿔 밖은 unknown
    assert m.state(m.cell_of(0.0, 0.8)) == Cell.FREE
    assert m.state(m.cell_of(0.5, 0.8)) == Cell.UNKNOWN
    assert m.state(m.cell_of(-0.5, 0.8)) == Cell.UNKNOWN


def test_occupied_overrides_free():
    m = make_map()
    m.update_from_pose(
        Pose(0.0, 0.0, 0.0), front=None, rear=None, sensor_offset=0.10,
        free_half_deg=15.0, inflation_cells=2,
    )
    assert m.state(m.cell_of(0.5, 0.0)) == Cell.FREE
    # 더 가까운 장애물 재관측 → occupied가 free를 덮어씀
    m.update_from_pose(
        Pose(0.0, 0.0, 0.0), front=0.4, rear=None, sensor_offset=0.10,
        free_half_deg=15.0, inflation_cells=2,
    )
    assert m.state(m.cell_of(0.5, 0.0)) == Cell.OCCUPIED


def test_inflated_ring_separate_from_occupied():
    m = make_map()
    m.update_from_pose(
        Pose(0.0, 0.0, 90.0), front=0.6, rear=None, sensor_offset=0.10,
        free_half_deg=7.5, inflation_cells=1,
    )
    # 히트 셀(0,0.7 근처)은 OCCUPIED, 주변 버퍼 셀은 INFLATED
    hit = m.cell_of(0.0, 0.7)
    assert m.state(hit) == Cell.OCCUPIED
    ring_found = False
    cx0, cy0 = m.cell_center(*hit)
    for dx in (-1, 0, 1):
        for dy in (-2, -1, 0, 1, 2):
            cell = (hit[0] + dx, hit[1] + dy)
            if not m.contains(cell):
                continue
            if m.state(cell) == Cell.INFLATED:
                ring_found = True
            assert m.state(cell) != Cell.OCCUPIED or cell == hit
    assert ring_found, "INFLATED 버퍼 링이 없음"
    # 버퍼에서 한참 떨어진, 빔 원뿔 안의 셀은 free 유지
    assert m.state(m.cell_of(0.0, 0.425)) == Cell.FREE


def test_version_bumps_only_on_real_change():
    m = make_map()
    v0 = m.version
    m.update_from_pose(
        Pose(0.0, 0.0, 0.0), front=0.4, rear=None, sensor_offset=0.10,
        free_half_deg=7.5, inflation_cells=1,
    )
    assert m.version > v0
    v1 = m.version
    # 동일 측정 반복: 실제로 바뀌는 셀이 없으면 version 유지 (캐시/정체 감지용)
    m.update_from_pose(
        Pose(0.0, 0.0, 0.0), front=0.4, rear=None, sensor_offset=0.10,
        free_half_deg=7.5, inflation_cells=1,
    )
    assert m.version == v1


def test_outside_k():
    m = make_map()
    m.set_outside_k((-0.2, -0.2, 0.2, 0.2))
    assert m.state(m.cell_of(0.0, 0.0)) == Cell.UNKNOWN
    assert m.state(m.cell_of(0.8, 0.8)) == Cell.OUTSIDE


def test_cell_range_clamps():
    m = make_map()
    assert m.cell_range(-9.0, -9.0, 9.0, 9.0) == (0, 0, m.nx - 1, m.ny - 1)
