from math import pi, isclose

import pytest

from post808.geometry import *


def test_arc_cw_is_g2_view():  # пример EN p.189: дуга под центром выше, движение влево = G2
    a = arc_from_radius(Point(-8.48, 14.0), Point(-45.712, 20.0), 23.0, cw=True)
    assert a.c.x > 20  # центр сверху


def test_arc_from_radius_minor_and_large():
    a = arc_from_radius(Point(0, 0), Point(-10, 10), 10, cw=False)
    assert isclose(sweep(a), pi / 2, abs_tol=1e-9)
    b = arc_from_radius(Point(0, 0), Point(-10, 10), 10, cw=False, large=True)
    assert isclose(sweep(b), 3 * pi / 2, abs_tol=1e-9)


def test_arc_chord_too_long_raises():
    with pytest.raises(GeometryError):
        arc_from_radius(Point(0, 0), Point(-30, 0), 10, cw=True)


def test_line_line_intersect():
    assert intersect(Line(Point(0, 0), Point(-10, 10)), Line(Point(-10, 0), Point(0, 10))) == [Point(-5, 5)]


def test_line_arc_intersect_two_points():  # окружность r=5 вокруг (0,0), горизонталь x=3 → z=±4
    arc = Arc(Point(5, 0), Point(-5, 0), Point(0, 0), cw=False)  # верхняя полуокружность
    pts = intersect(Line(Point(-10, 3), Point(10, 3)), arc)
    assert sorted(round(p.z, 9) for p in pts) == [-4.0, 4.0]
    assert all(isclose(p.x, 3.0, abs_tol=1e-9) for p in pts)


def test_x_hits_on_arc_and_line():
    assert x_hits(Line(Point(0, 0), Point(-10, 10)), 4) == [-4.0]
    arc = Arc(Point(5, 0), Point(-5, 0), Point(0, 0), cw=False)
    assert sorted(round(z, 9) for z in x_hits(arc, 3)) == [-4.0, 4.0]


def test_right_normal_conventions():
    assert right_normal((-1.0, 0.0)) == (0.0, 1.0)   # ход к патрону → воздух сверху
    assert right_normal((0.0, 1.0)) == (1.0, 0.0)    # ход вверх по торцу → воздух в +Z


def test_mirror_flips_direction():
    m = mirror_x(Arc(Point(0, 1), Point(-1, 0), Point(-1, 1), cw=True))
    assert m.cw is False and m.a == Point(0, -1)


def test_tangent_length_point_at_reverse_translate():
    arc = arc_from_radius(Point(0, 0), Point(-10, 10), 10, cw=False)  # центр (-10,0)
    assert isclose(length(arc), 5 * pi, abs_tol=1e-9)
    tz, tx = tangent_start(arc)
    assert isclose(tz, 0, abs_tol=1e-9) and isclose(tx, 1, abs_tol=1e-9)
    p = point_at(arc, length(arc))
    assert isclose(p.z, -10, abs_tol=1e-9) and isclose(p.x, 10, abs_tol=1e-9)
    assert reverse(arc).cw is True and reverse(arc).a == arc.b
    assert translate(Line(Point(0, 0), Point(-3, 4)), 1, 2) == Line(Point(1, 2), Point(-2, 6))
    assert point_at(Line(Point(0, 0), Point(-3, 4)), 2.5) == Point(-1.5, 2.0)


UPPER = Arc(Point(10, 0), Point(-10, 0), Point(0, 0), cw=False)  # r=10, upper half


@pytest.mark.parametrize("off,hits", [(0, 1), (1e-8, 1), (5e-7, 1), (1e-5, 0)])
def test_near_tangent_within_eps(off, hits):
    assert len(intersect(Line(Point(-5, 10 + off), Point(5, 10 + off)), UPPER)) == hits
    assert len(x_hits(UPPER, 10 + off)) == hits


def test_x_hits_cw_arc_follows_travel_direction():
    arc = Arc(Point(-5, 0), Point(5, 0), Point(0, 0), cw=True)  # over the top, left to right
    assert [round(z, 9) for z in x_hits(arc, 3)] == [-4.0, 4.0]


def test_line_hit_outside_arc_span_is_filtered():
    assert intersect(Line(Point(-10, -3), Point(10, -3)), UPPER) == []
    assert len(intersect(Line(Point(-1e-4, 0), Point(1e-4, 0)), Arc(Point(1e-4, 0), Point(-1e-4, 0), Point(0, 0), cw=False))) == 2
