from parking_nav.geometry import (
    Pose,
    angle_diff_deg,
    convex_hull,
    normalize_deg,
    poly_aabb_intersect,
    round_dir_45,
    unit,
)


def test_round_dir_45():
    assert round_dir_45(20.0) == 0
    assert round_dir_45(25.0) == 45
    assert round_dir_45(-20.0) == 0
    assert round_dir_45(-25.0) == 315
    assert round_dir_45(90.0) == 90
    assert round_dir_45(350.0) == 0
    assert round_dir_45(270.0) == 270


def test_normalize_and_diff():
    assert normalize_deg(190.0) == -170.0
    assert normalize_deg(-350.0) == 10.0
    assert abs(angle_diff_deg(170.0, -170.0) - 20.0) < 1e-9


def test_unit_and_pose():
    ux, uy = unit(90.0)
    assert abs(ux) < 1e-9 and abs(uy - 1.0) < 1e-9
    p = Pose(1.0, 2.0, 30.0).moved(2.0)
    assert abs(p.x - (1.0 + 2.0 * 0.5 * (3**0.5))) < 1e-9
    assert abs(p.y - (2.0 + 1.0)) < 1e-9


def test_convex_hull():
    pts = [(0, 0), (2, 0), (2, 2), (0, 2), (1, 1)]
    hull = convex_hull(pts)
    assert len(hull) == 4


def test_poly_aabb_intersect():
    square = [(0.0, 0.0), (1.0, 0.0), (1.0, 1.0), (0.0, 1.0)]
    assert poly_aabb_intersect(square, 0.5, 0.5, 2.0, 2.0)
    assert poly_aabb_intersect(square, 2.0, 0.5, 3.0, 2.0) is False
    assert poly_aabb_intersect(square, -3.0, -3.0, -1.0, -1.0) is False
