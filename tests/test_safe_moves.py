from post808.geometry import Point
from post808.model import Blank, SafeOverride, SafeSettings
from post808.safe_moves import approach_moves, change_point, retract_moves

B = Blank(32, 60, 1.0)
S = SafeSettings()
OV = SafeOverride()


def pts(ms):
    return [(m.kind, m.end.z, m.end.x) for m in ms]


def test_change_point_radius():
    assert change_point(S) == Point(100, 100)


def test_approach_outer_order():
    ms = approach_moves(Point(100, 100), Point(3.5, 20), "outer", B, S, OV, 0.1)
    assert pts(ms) == [("rapid", 3, 100), ("rapid", 3, 20), ("rapid", 3.5, 20)]


def test_approach_feed_into_blank():
    ms = approach_moves(Point(100, 100), Point(0, -1.3), "outer", B, S, OV, 0.1)
    assert ms[-1].kind == "line" and ms[-1].feed == 0.1


def test_approach_inner_order():
    b = Blank(32, 60, 1.0, 10)
    ms = approach_moves(Point(100, 100), Point(-5, 4), "inner", b, S, OV, 0.1)
    assert pts(ms) == [("rapid", 3, 100), ("rapid", 3, 4), ("rapid", -5, 4)]
    # target below the bore radius is material-free only above it: inside the blank wall -> feed
    ms = approach_moves(Point(100, 100), Point(-5, 6), "inner", b, S, OV, 0.1)
    assert ms[-1].kind == "line" and ms[-1].feed == 0.1


def test_retract_outer_x_first():
    ms = retract_moves(Point(-20, 10), "outer", B, S, OV)
    assert pts(ms) == [("rapid", -20, 18), ("rapid", 100, 18), ("rapid", 100, 100)]


def test_retract_outer_above_clearance_no_x_down():
    ms = retract_moves(Point(-20, 50), "outer", B, S, OV)
    assert pts(ms) == [("rapid", 100, 50), ("rapid", 100, 100)]
    assert all(m.end.x >= 50 for m in ms)


def test_retract_inner_axis_then_z():
    b = Blank(32, 60, 1.0, 10)
    ms = retract_moves(Point(-20, 4), "inner", b, S, OV)
    assert ms[0].kind == "line" and ms[0].end == Point(-20, 2)
    assert pts(ms[1:]) == [("rapid", 3, 2), ("rapid", 3, 100), ("rapid", 100, 100)]


def test_retract_inner_not_below_axis():
    b = Blank(32, 60, 1.0, 10)
    assert retract_moves(Point(-20, 1), "inner", b, S, OV)[0].end == Point(-20, 0)


def test_override_clearance():
    ms = approach_moves(Point(100, 100), Point(5, 20), "outer", B, S, SafeOverride(clear_axial=5), 0.1)
    assert ms[0].end == Point(6, 100)


def test_disabled_single_moves():
    ov = SafeOverride(enabled=False)
    a = approach_moves(Point(100, 100), Point(0, -1.3), "outer", B, S, ov, 0.1)
    assert pts(a) == [("rapid", 0, -1.3)]
    assert pts(retract_moves(Point(-20, 10), "outer", B, S, ov)) == [("rapid", 100, 100)]
