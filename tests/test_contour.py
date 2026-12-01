from __future__ import annotations

from math import isclose

import pytest
from pytest import approx

from post808.contour import ArcEl, Contour, ContourError, Coord, LineEl, Transition, resolve
from post808.geometry import Arc, Line, Point, radius


def test_abs_and_inc_same_profile():
    a = resolve(Contour(0, 0, [LineEl(x=Coord(20)), LineEl(z=Coord(-15)), LineEl(x=Coord(30)), LineEl(z=Coord(-30))]))
    b = resolve(Contour(0, 0, [LineEl(x=Coord(20, True)), LineEl(z=Coord(-15, True)),
                               LineEl(x=Coord(10, True)), LineEl(z=Coord(-15, True))]))
    assert a == b and a[0].b == Point(0, 10.0)  # diameter 20 -> radius 10


def test_line_by_angle_and_length():
    p = resolve(Contour(0, 20, [LineEl(angle=135, length=2 ** 0.5)]))
    assert p[0].b == approx(Point(-1, 11))


def test_line_by_angle_and_axis():
    p = resolve(Contour(0, 20, [LineEl(angle=135, z=Coord(-1))]))
    assert p[0].b == approx(Point(-1, 11))
    p = resolve(Contour(0, 20, [LineEl(angle=180, z=Coord(-5, True))]))
    assert p[0].b == approx(Point(-5, 10))


def test_line_angle_and_both_axes_must_agree():
    p = resolve(Contour(0, 20, [LineEl(angle=135, z=Coord(-1), x=Coord(22))]))
    assert p[0].b == approx(Point(-1, 11))
    with pytest.raises(ContourError) as e:
        resolve(Contour(0, 20, [LineEl(angle=120, z=Coord(-1), x=Coord(22))]))
    assert e.value.index == 0


def test_chamfer_between_lines():  # ch2 p.223: G1 X20 CHF=1 -> leg 1
    p = resolve(Contour(0, 0, [LineEl(x=Coord(20), after=Transition("chamfer", 1)), LineEl(z=Coord(-15.5))]))
    assert p[0].b == Point(0, 9) and p[1] == Line(Point(0, 9), Point(-1, 10))
    assert p[2].a == Point(-1, 10)


def test_round_between_lines():
    # heading -Z then +X is a right turn: clockwise (G2) in the Z-right/X-up view
    p = resolve(Contour(0, 20, [LineEl(z=Coord(-10), after=Transition("round", 2)), LineEl(x=Coord(30))]))
    assert isinstance(p[1], Arc) and isclose(radius(p[1]), 2) and p[1].cw is True
    assert p[1].a == approx(Point(-8, 10)) and p[1].b == approx(Point(-10, 12)) and p[1].c == approx(Point(-8, 12))
    assert p[0].b == approx(Point(-8, 10)) and p[2].a == approx(Point(-10, 12))


def test_round_left_turn_is_ccw():
    p = resolve(Contour(0, 20, [LineEl(z=Coord(-10), after=Transition("round", 2)), LineEl(x=Coord(0))]))
    assert p[1].cw is False and p[1].c == approx(Point(-8, 8))


def test_round_acute_corner_tangent_distance():
    p = resolve(Contour(0, 0, [LineEl(z=Coord(-10), x=Coord(0), after=Transition("round", 1)),
                               LineEl(z=Coord(-10), x=Coord(20))]))
    # right-angle corner (turn 90 deg): tangent distance == radius
    assert p[0].b == approx(Point(-9, 0)) and p[2].a == approx(Point(-10, 1))


def test_arc_by_end_and_radius():
    p = resolve(Contour(0, 0, [ArcEl(cw=True, z=Coord(5), x=Coord(10), radius=5)]))
    assert p[0].c == approx(Point(5, 0)) and p[0].cw and isclose(radius(p[0]), 5)
    big = resolve(Contour(0, 0, [ArcEl(cw=True, z=Coord(5), x=Coord(10), radius=5, large=True)]))
    assert big[0].c != approx(p[0].c)


def test_arc_by_center_incremental():  # centre relative to arc start
    p = resolve(Contour(0, 0, [ArcEl(cw=False, z=Coord(10), x=Coord(0), cz=Coord(5, True), cx=Coord(10, True))]))
    assert p[0].c == approx(Point(5, 5)) and isclose(radius(p[0]), 50 ** 0.5)  # diameter 10 -> radius 5


def test_arc_by_center_absolute():
    p = resolve(Contour(0, 0, [ArcEl(cw=False, z=Coord(10), x=Coord(0), cz=Coord(5), cx=Coord(10))]))
    assert p[0].c == approx(Point(5, 5))


def test_arc_radius_too_small():
    with pytest.raises(ContourError) as e:
        resolve(Contour(0, 0, [LineEl(x=Coord(20)), ArcEl(cw=True, z=Coord(-40), radius=5)]))
    assert e.value.index == 1


def test_arc_center_inconsistent():
    with pytest.raises(ContourError) as e:
        resolve(Contour(0, 0, [LineEl(x=Coord(20)),
                               ArcEl(cw=True, z=Coord(10), x=Coord(0), cz=Coord(3), cx=Coord(4))], x_mode="radius"))
    assert e.value.index == 1


def test_inc_after_transition_uses_raw_end():
    a = resolve(Contour(0, 0, [LineEl(x=Coord(20), after=Transition("chamfer", 1)), LineEl(z=Coord(-15, True))]))
    assert a[2].b == Point(-15, 10)


def test_transition_on_arc_not_supported():
    with pytest.raises(ContourError) as e:
        resolve(Contour(0, 0, [ArcEl(cw=True, z=Coord(5), x=Coord(10), radius=5, after=Transition("round", 1)),
                               LineEl(z=Coord(20))]))
    assert e.value.index == 0
    with pytest.raises(ContourError) as e:
        resolve(Contour(0, 0, [LineEl(x=Coord(20), after=Transition("chamfer", 1)),
                               ArcEl(cw=True, z=Coord(-5), radius=5)]))
    assert e.value.index == 0


def test_transition_on_last_element():
    with pytest.raises(ContourError) as e:
        resolve(Contour(0, 0, [LineEl(x=Coord(20), after=Transition("chamfer", 1))]))
    assert e.value.index == 0


def test_transition_does_not_fit():
    with pytest.raises(ContourError) as e:
        resolve(Contour(0, 0, [LineEl(x=Coord(4), after=Transition("chamfer", 3)), LineEl(z=Coord(-15))]))
    assert e.value.index == 0
    # two chamfers share one short line: 2 + 2 > 3
    with pytest.raises(ContourError):
        resolve(Contour(0, 0, [LineEl(x=Coord(20), after=Transition("chamfer", 2)),
                               LineEl(z=Coord(-3), after=Transition("chamfer", 2)), LineEl(x=Coord(40))]))


def test_transition_collinear_lines():
    with pytest.raises(ContourError):
        resolve(Contour(0, 0, [LineEl(x=Coord(20), after=Transition("round", 1)), LineEl(x=Coord(40))]))


def test_no_data_and_zero_length():
    with pytest.raises(ContourError) as e:
        resolve(Contour(0, 0, [LineEl(x=Coord(20)), LineEl()]))
    assert e.value.index == 1
    with pytest.raises(ContourError):
        resolve(Contour(0, 0, [LineEl(x=Coord(0))]))
    with pytest.raises(ContourError):
        resolve(Contour(0, 0, [ArcEl(cw=True, z=Coord(0), x=Coord(0), radius=5)]))
    with pytest.raises(ContourError):
        resolve(Contour(0, 0, [ArcEl(cw=True, z=Coord(5))]))


def test_non_finite_and_bad_values():
    with pytest.raises(ContourError):
        resolve(Contour(0, 0, [LineEl(z=Coord(float("nan")))]))
    with pytest.raises(ContourError):
        resolve(Contour(0, 0, [LineEl(angle=90, z=Coord(5))]))  # angle parallel to X cannot reach a Z target
    with pytest.raises(ContourError):
        resolve(Contour(0, 0, [LineEl(angle=0, length=-1)]))
    with pytest.raises(ContourError):
        resolve(Contour(0, 0, [LineEl(x=Coord(1))], x_mode="bogus"))


def test_radius_x_mode():
    p = resolve(Contour(0, 0, [LineEl(x=Coord(10))], x_mode="radius"))
    assert p[0].b == Point(0, 10)
