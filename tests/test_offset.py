import pytest
from pytest import approx

from post808.geometry import Arc, GeometryError, Line, Point, mirror_x, radius
from post808.offset import denormalize, normalize, offset_profile, p_path
from tests.fixtures import T3


def test_p_path_cylinder_keeps_diameter():
    p = p_path([Line(Point(0, 10), Point(-20, 10))], T3)
    assert p[0].a == approx(Point(-0.8, 10)) and p[0].b == approx(Point(-20.8, 10))


def test_p_path_face_and_convex_corner():
    p = p_path([Line(Point(0, 0), Point(0, 10)), Line(Point(0, 10), Point(-20, 10))], T3)
    assert p[0].a == approx(Point(0, -0.8)) and p[0].b == approx(Point(0, 9.2))
    assert isinstance(p[1], Arc) and p[1].cw is False and p[1].c == approx(Point(-0.8, 9.2)) and p[1].b == approx(Point(-0.8, 10))
    assert p[2].a == approx(Point(-0.8, 10))


def test_p_path_inside_corner_hits_theoretical_tip():
    p = p_path([Line(Point(0, 10), Point(-20, 10)), Line(Point(-20, 10), Point(-20, 15))], T3)
    assert len(p) == 2 and p[0].b == approx(Point(-20, 10)) and p[1].a == approx(Point(-20, 10))


def test_p_path_chamfer_45_shift():
    p = p_path([Line(Point(0, 9), Point(-1, 10))], T3)
    assert p[0].a == approx(Point(-0.2343, 8.7657), abs=1e-4)


def test_offset_tangent_join_needs_nothing():
    prof = [Line(Point(0, 10), Point(-5, 10)), Arc(Point(-5, 10), Point(-10, 5), Point(-5, 5), cw=False)]
    out = offset_profile(prof, 0.8, left=False)
    assert len(out) == 2 and out[0].b == approx(out[1].a)
    assert radius(out[1]) == approx(5.8) and out[1].c == approx(Point(-5, 5))


def test_offset_left_is_mirror_of_right():
    prof = [Line(Point(0, 0), Point(0, 10)), Line(Point(0, 10), Point(-20, 10))]
    r = offset_profile(prof, 0.8, left=False)
    m = offset_profile([mirror_x(e) for e in prof], 0.8, left=True)
    assert len(m) == len(r) == 3 and m[1].cw is True
    assert m[1].c == approx(Point(0, -10)) and m[1].a == approx(mirror_x(r[1]).a)


def test_offset_concave_arc_too_small():
    prof = [Line(Point(0, 10), Point(-5, 10)),
            Arc(Point(-5, 10), Point(-5.5, 10.5), Point(-5, 10.5), cw=True),
            Line(Point(-5.5, 10.5), Point(-5.5, 15))]
    with pytest.raises(GeometryError):
        offset_profile(prof, 0.8, left=False)


def test_offset_concave_arc_big_enough_shrinks():
    prof = [Line(Point(0, 10), Point(-5, 10)),
            Arc(Point(-5, 10), Point(-7, 12), Point(-5, 12), cw=True),
            Line(Point(-7, 12), Point(-7, 15))]
    out = offset_profile(prof, 0.8, left=False)
    assert radius(out[1]) == approx(1.2) and len(out) == 3


def test_offset_self_intersection():
    # a narrow slot, 0.5 wide, offset by 0.8 into the air: offsets cross
    prof = [Line(Point(0, 10), Point(-5, 10)), Line(Point(-5, 10), Point(-5, 10.5)),
            Line(Point(-5, 10.5), Point(-10, 10.5)), Line(Point(-10, 10.5), Point(-10, 10))]
    with pytest.raises(GeometryError):
        offset_profile(prof, 0.8, left=False)


def test_normalize_roundtrip():
    prof = [Line(Point(0, 1), Point(-2, 3))]
    assert normalize(prof, "outer") == prof
    assert denormalize(normalize(prof, "inner"), "inner") == prof
    assert normalize(prof, "inner")[0].a == Point(0, -1)
