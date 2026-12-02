"""Final fix wave (stage 1 review): machine safety A1-A9, validation B1-B6, output consistency C, see final-fix-list.md."""
import pytest

from post808.checks import check_project
from post808.contour import Contour, Coord, LineEl, Transition
from post808.geometry import Line, Point
from post808.model import Blank, CutData, Facing, Finishing, Roughing, SafeOverride, SafeSettings
from post808.safe_moves import approach_moves
from post808.toolpath import Move, facing_path, finishing_path
from post808.tools import Tool
from tests.fixtures import BORE_PROFILE, CUT, STEPPED, T3, T_BORE
from tests.test_scenarios import BORE, TODAY, build, invariant, render

C = Coord
CNMG = Tool(1, 1, "outer", 0.8, 3, 80, 95)
VBMT = Tool(2, 1, "outer", 0.4, 3, 35, 93)


def codes(res, level=None):
    return [i.code for i in res.issues if level is None or i.level == level]


# ---------- A1 / A2: approach to a target that is not free ----------
def _c1_outer(mode):
    c = Contour(0, 0, [LineEl(x=C(30)), LineEl(z=C(-10)), LineEl(x=C(22), z=C(-15)), LineEl(z=C(-25)),
                       LineEl(x=C(30)), LineEl(z=C(-35))])
    p = build(contour=c, blank=Blank(40, 60), tools=[CNMG, VBMT])
    p.operations[1].output = "expanded"
    p.operations[2] = Finishing(2, CutData(0.1, vc=220), range=(3, 3), output="expanded", comp=mode)
    return p


def _c1_inner(mode):
    p = build()
    p.blank = Blank(60, 60, bore_diameter=20)
    p.tools = [BORE]
    p.settings.safe.lead_len = 1.0
    p.contour = Contour(0, 26, [LineEl(z=C(-10)), LineEl(z=C(-12), x=C(30)), LineEl(z=C(-25))])
    p.operations = [Roughing(4, CutData(0.2, vc=150), side="inner", output="expanded"),
                    Finishing(4, CutData(0.1, vc=160), side="inner", range=(2, 2), output="expanded", comp=mode)]
    return p


def _no_z_feed_through_part(res, x_min, x_max):
    """No feed move changes Z while the nose is in the radial band of the part."""
    for a, b in zip(res.moves, res.moves[1:]):
        if b.kind == "line" and b.pos and abs(b.end.z - a.end.z) > 1e-6:
            assert not (x_min < b.end.x < x_max), "feed along Z at x=%s" % b.end.x


@pytest.mark.parametrize("mode", ["controller", "computed"])
def test_c1_inner_approach_is_radial_and_ok(mode):
    res = invariant(_c1_inner(mode), True)
    assert "RAPID_IN_PART" not in codes(res)
    _no_z_feed_through_part(res, 10.0, 100.0)


def test_c1_outer_approach_is_radial_and_ok():
    res = invariant(_c1_outer("controller"), True)
    _no_z_feed_through_part(res, 11.0, 21.9)
    assert any(m.kind == "line" and m.pos and m.end.x < 20 for m in res.moves)


def test_approach_not_free_goes_around_at_clear_radius():
    ms = approach_moves(Point(100, 100), Point(-15.5, 13), "outer", Blank(40, 60, 1.0), SafeSettings(), SafeOverride(), 0.1)
    assert [(m.kind, m.end.z, m.end.x) for m in ms] == [
        ("rapid", 3, 100), ("rapid", 3, 22), ("rapid", -15.5, 22), ("line", -15.5, 13)]
    assert ms[-1].feed == 0.1 and ms[-1].pos
    ms = approach_moves(Point(100, 100), Point(-12, 14), "inner", Blank(60, 60, 1.0, 20), SafeSettings(), SafeOverride(), 0.1)
    assert [(m.kind, m.end.z, m.end.x) for m in ms] == [
        ("rapid", 3, 100), ("rapid", 3, 8), ("rapid", -12, 8), ("line", -12, 14)]


def _owned(p, moves, op_index):
    res = render(p)
    chg = res.moves[0]
    ms = [chg] + moves
    return check_project(p, res.previews, ms, [-1] + [op_index] * len(moves))


def test_a2_check_fires_on_old_outer_path():
    p = _c1_outer("computed")
    old = [Move("rapid", Point(3, 100)), Move("rapid", Point(3, 13)), Move("line", Point(-15.54, 13), 0.1, pos=True)]
    assert "RAPID_IN_PART" in [i.code for i in _owned(p, old, 2)]
    new = [Move("rapid", Point(3, 100)), Move("rapid", Point(3, 22)), Move("rapid", Point(-15.54, 22)),
           Move("line", Point(-15.54, 13), 0.1, pos=True)]
    assert "RAPID_IN_PART" not in [i.code for i in _owned(p, new, 2)]


def test_a2_check_fires_on_old_inner_path():
    p = _c1_inner("computed")
    old = [Move("rapid", Point(3, 100)), Move("rapid", Point(3, 8)), Move("rapid", Point(3, 14)),
           Move("line", Point(-12.5, 14), 0.1, pos=True)]
    assert "RAPID_IN_PART" in [i.code for i in _owned(p, old, 1)]


def test_a2_check_includes_nose_radius_and_stock_beyond_end():
    p = _c1_outer("computed")
    # P at x=21 -> nose centre 21.4 beside the part? part is x<=18 so clear; into the bar beyond the profile end is not
    beyond = [Move("rapid", Point(3, 100)), Move("rapid", Point(-37, 100)), Move("rapid", Point(-37, 18))]
    assert "RAPID_IN_PART" in [i.code for i in _owned(p, beyond, 2)]
    clear = [Move("rapid", Point(3, 100)), Move("rapid", Point(-37, 100)), Move("rapid", Point(-37, 21))]
    assert "RAPID_IN_PART" not in [i.code for i in _owned(p, clear, 2)]


# ---------- A3: lead beyond the profile end ----------
@pytest.mark.parametrize("mode", ["controller", "computed"])
@pytest.mark.parametrize("lead_len", [2.0, 5.0])
def test_a3_range_ending_on_last_element_uses_normal_lead(mode, lead_len):
    op = finishing_path(STEPPED, Blank(32, 60), T3, Finishing(1, CUT, range=(2, 2), comp=mode),
                        SafeSettings(lead_len=lead_len))
    assert not [i for i in op.issues if i.level == "error"]
    b = op.moves[-1].end
    assert b.z > -35 - 1e-6 and b.x > 15, b  # radial lead into air, not along Z into the bar stock


# ---------- A4: cycle mode keeps the gouge check ----------
def test_a4_cycle_finishing_gouge_blocks_roughing_warns():
    c = Contour(0, 0, [LineEl(x=C(20)), LineEl(z=C(-20), after=Transition("round", 0.3)), LineEl(x=C(30)), LineEl(z=C(-35))])
    p = build(contour=c, blank=Blank(40, 60), tools=[CNMG, VBMT])
    res = render(p)  # default output=cycle
    assert not res.ok and "GOUGE" in codes(res, "error")
    assert "GOUGE" in codes(res, "warning")


# ---------- A5: facing interlock ----------
def test_a5_no_facing_with_big_face_allowance():
    p = build(blank=Blank(32, 60, face_allowance=5.0))
    del p.operations[0]
    assert "NO_FACING" in codes(render(p), "error")
    p = build(blank=Blank(32, 60, face_allowance=0.5))
    del p.operations[0]
    assert "NO_FACING" not in codes(render(p))
    assert "NO_FACING" not in codes(render(build(blank=Blank(32, 60, face_allowance=5.0))))


# ---------- A6: edge codes ----------
@pytest.mark.parametrize("pos", [1, 4, 9])
def test_a6_only_code_3_outer(pos):
    p = build(tools=[Tool(1, 1, "outer", 0.8, pos), Tool(2, 1, "outer", 0.4, 3)])
    assert "BAD_PARAM" in codes(render(p), "error")


def test_a6_inner_needs_code_2_and_bad_pos_is_error_not_exception():
    p = build(tools=[Tool(1, 1, "outer", 0.8, 3), Tool(2, 1, "outer", 0.4, 3)])
    p.blank = Blank(60, 60, bore_diameter=20)
    p.tools = [Tool(4, 1, "boring", 0.4, 3)]
    p.operations = [Roughing(4, CutData(0.2, vc=150), side="inner")]
    assert "BAD_PARAM" in codes(render(p), "error")
    for pos in (0, 10, 12):
        res = render(build(tools=[Tool(1, 1, "outer", 0.8, pos), Tool(2, 1, "outer", 0.4, 3)]))
        assert "BAD_PARAM" in codes(res, "error")


# ---------- A7 / A8 ----------
def test_a7_blank_too_short():
    c = Contour(0, 0, [LineEl(x=C(20)), LineEl(z=C(-35))])
    assert "BLANK_TOO_SHORT" in codes(render(build(contour=c, blank=Blank(32, 20))), "error")
    assert "BLANK_TOO_SHORT" not in codes(render(build(contour=c, blank=Blank(32, 37))))
    assert "BLANK_TOO_SHORT" in codes(render(build(contour=c, blank=Blank(32, 36.9))), "error")


def test_a8_facing_into_part():
    p = build()
    p.operations[0].z_final = -1.0
    assert "FACE_INTO_PART" in codes(render(p), "error")
    p.operations[0].z_final = 0.0
    assert "FACE_INTO_PART" not in codes(render(p))


# ---------- A9: facing return clearance ----------
def test_a9_facing_clearance_with_big_nose():
    big = Tool(1, 1, "outer", 2.5, 3)
    op = facing_path(Blank(40, 60, 1.0), big, Facing(1, CUT, depth=1), SafeSettings())
    assert not op.issues
    for m in [Move("rapid", op.start)] + [m for m in op.moves if m.kind == "rapid" and m.end.x > 0]:
        assert m.end.x + 2.5 >= 20 + 2.5 + 0.5 - 1e-9, m
    bad = facing_path(Blank(40, 60, 1.0), big, Facing(1, CUT, depth=1, x_from=40), SafeSettings())
    assert [i.code for i in bad.issues] == ["BAD_PARAM"] and not bad.moves


def test_a9_default_unchanged_for_small_nose():
    op = facing_path(Blank(32, 60, 1.0), T3, Facing(1, CUT, depth=0.5), SafeSettings())
    assert op.start == pytest.approx(Point(0.5, 16 + 2 - 0.8))
