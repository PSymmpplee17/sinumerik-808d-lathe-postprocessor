from math import hypot

from pytest import approx

from post808.geometry import Line, Point
from post808.model import Blank, CutData, Facing, Finishing, SafeSettings
from post808.shadow import reachable_profile
from post808.toolpath import closed_profile, facing_path, finishing_path
from post808.tools import Tool
from tests.fixtures import BORE_PROFILE, CNMG, CUT, STEPPED, T3, T_BORE, VBMT, VGROOVE


def _fin(profile, tool=T3, blank=None, safe=None, **kw):
    return finishing_path(profile, blank or Blank(32, 60), tool, Finishing(tool.t, CUT, **kw), safe or SafeSettings())


def test_facing_levels_and_past_center():
    op = facing_path(Blank(32, 60, 1.0), T3, Facing(1, CutData(0.15, vc=180), depth=0.5), SafeSettings())
    feeds = [m for m in op.moves if m.kind == "line"]
    assert [m.end.z for m in feeds] == approx([0.5, 0.0]) and feeds[-1].end.x == approx(-0.8)
    assert all(m.feed == 0.15 for m in feeds)
    assert op.start == approx(Point(0.5, 16 + 2 - 0.8)) and op.start.x > 16 - 0.8
    assert [m.kind for m in op.moves[:3]] == ["line", "rapid", "rapid"]


def test_facing_diameter_limits_and_bore_default():
    op = facing_path(Blank(32, 60, 0.5), T3, Facing(1, CUT, depth=1, x_from=40, x_to=10), SafeSettings())
    assert op.start.x == approx(20 - 0.8) and op.moves[0].end.x == approx(5 - 0.8)
    b = facing_path(Blank(60, 40, 0.5, bore_diameter=20), T3, Facing(1, CUT, depth=1), SafeSettings())
    assert b.moves[0].end.x == approx(10 - 2 - 0.8)


def test_closed_profile():
    assert closed_profile(STEPPED, Blank(32, 60), "outer")[-1] == Line(Point(-35, 15), Point(-35, 16))
    assert len(closed_profile(STEPPED, Blank(30, 60), "outer")) == 3
    assert closed_profile(BORE_PROFILE, Blank(60, 40, bore_diameter=20), "inner")[-1] == Line(Point(-25, 12), Point(-25, 10))


def test_finishing_computed_matches_p_path():
    op = _fin(STEPPED, comp="computed")
    assert any(m.end == approx(Point(-20, 10)) for m in op.moves)
    assert not op.issues and all(m.comp is None for m in op.moves)
    assert op.moves[0].end == approx(Point(-0.8, 10))


def test_finishing_controller_g42_outer_g41_inner():
    out = _fin(STEPPED)
    assert [m.comp for m in out.moves if m.comp] == ["G42", "G40"]
    assert out.moves[0].end == Point(0, 10) and out.moves[0].comp == "G42"
    inn = finishing_path(BORE_PROFILE, Blank(60, 40, bore_diameter=20), T_BORE,
                         Finishing(4, CUT, side="inner", comp="controller"), SafeSettings())
    assert [m.comp for m in inn.moves if m.comp] == ["G41", "G40"]
    assert inn.moves[0].end == Point(0, 16) and inn.start.x > 0  # true (non-mirrored) coords
    assert all(m.end.x > 0 for m in inn.moves)


def test_finishing_lead_in_length_exceeds_radius():
    big = Tool(1, 1, "outer", 1.5, 3)
    for mode in ("computed", "controller"):
        op = _fin(STEPPED, tool=big, blank=Blank(30, 60), comp=mode, safe=SafeSettings(lead_len=1.0))
        assert hypot(op.start.z - op.moves[0].end.z, op.start.x - op.moves[0].end.x) >= 1.6 - 1e-9


def test_finishing_undercut_error_and_allowed():
    bad = _fin(VGROOVE, tool=CNMG)
    assert bad.moves == [] and [(i.level, i.code) for i in bad.issues] == [("error", "UNDERCUT")]
    ok = _fin(VGROOVE, tool=CNMG, allow_undercut=True)
    assert ok.moves and [(i.level, i.code) for i in ok.issues] == [("warning", "UNDERCUT")]


def test_finishing_gouge_issue():
    from post808.geometry import Arc
    concave = [Line(Point(0, 10), Point(-5, 10)), Arc(Point(-5, 10), Point(-5.5, 10.5), Point(-5, 10.5), True),
               Line(Point(-5.5, 10.5), Point(-10, 10.5))]
    op = _fin(concave, comp="computed")
    assert op.moves == [] and [(i.level, i.code) for i in op.issues] == [("error", "GOUGE")]


def test_range_uses_normal_lead_when_tangent_hits_shoulder():
    hook = [Line(Point(0, 10), Point(-3, 10)), Line(Point(-3, 10), Point(-3, 13)),
            Line(Point(-3, 13), Point(-6, 10)), Line(Point(-6, 10), Point(-12, 10))]
    safe = SafeSettings(lead_len=4)
    op = _fin(hook, tool=VBMT, blank=Blank(20, 60), safe=safe, range=(3, 3))
    assert not op.issues and op.start == approx(Point(-6, 14))
    op0 = _fin(hook, tool=VBMT, blank=Blank(20, 60), safe=safe, range=(0, 0))  # both lead-outs touch the riser corner
    assert op0.moves == [] and [i.code for i in op0.issues] == ["LEAD"]


def test_undercut_allowed_keeps_face_first_and_continuous():
    prof = [Line(Point(0, 0), Point(0, 10))] + VGROOVE
    full = closed_profile(prof, Blank(32, 60), "outer")
    red, changed = reachable_profile(full, CNMG, True)
    op = _fin(prof, tool=CNMG, allow_undercut=True)
    assert changed and red[0].a.z == 0
    assert op.moves[0].end == red[0].a == Point(0, 0)
    assert [m.end for m in op.moves[1:-1]] == [e.b for e in red]
    assert all(abs(a.b.z - b.a.z) + abs(a.b.x - b.a.x) < 1e-9 for a, b in zip(red, red[1:]))


def test_passes_repeat_with_rapid_to_start():
    one, two = _fin(STEPPED), _fin(STEPPED, passes=2)
    assert len(two.moves) > 2 * len(one.moves) - 1
    assert two.moves[len(one.moves)].kind == "rapid" and two.moves[-1].comp == "G40"


RIDGE = [Line(Point(0, 10), Point(-5, 10)), Line(Point(-5, 10), Point(-10, 14)),
         Line(Point(-10, 14), Point(-15, 10)), Line(Point(-15, 10), Point(-25, 10))]


def test_tangent_lead_never_enters_material_at_range_boundary():
    for mode in ("controller", "computed"):
        op = _fin(RIDGE, tool=VBMT, blank=Blank(28, 60), range=(1, 1), comp=mode)
        assert not op.issues and op.start.z > -5 and op.start.x >= 10 - 1e-9, mode
        op = _fin(RIDGE, tool=VBMT, blank=Blank(28, 60), range=(1, 2), comp=mode)
        assert not op.issues and op.moves[-1].end.z < -15 and op.moves[-1].end.x >= 10 - 1e-9, mode


def test_passes_return_clears_ridge():
    for rng in ((1, 1), (1, 2)):
        op = _fin(RIDGE, tool=VBMT, blank=Blank(28, 60), range=rng, passes=2)
        rapids = [m for m in op.moves if m.kind == "rapid"]
        assert len(rapids) == 3 and rapids[0].end.x >= 14 + 2 - 1e-9 and rapids[1].end.x >= 16 - 1e-9


def test_bad_range_and_empty_profile():
    for rng in ((5, 6), (2, 1), (-1, 1)):
        op = _fin(STEPPED, range=rng)
        assert op.moves == [] and [i.code for i in op.issues] == ["BAD_PARAM"]
    op = _fin([])
    assert op.moves == [] and [i.code for i in op.issues] == ["BAD_PARAM"]


def test_controller_mode_also_reports_gouge():
    from post808.geometry import Arc
    concave = [Line(Point(0, 10), Point(-5, 10)), Arc(Point(-5, 10), Point(-5.5, 10.5), Point(-5, 10.5), True),
               Line(Point(-5.5, 10.5), Point(-10, 10.5))]
    op = _fin(concave, comp="controller")
    assert op.moves == [] and [i.code for i in op.issues] == ["GOUGE"]


def _above(pt, fullp, tol=1e-6):
    from post808.toolpath import _tops
    tops = [h for e in fullp for h in _tops(e, pt.z)]
    return not tops or pt.x >= max(tops) - tol or any(
        isinstance(e, Line) and abs(e.a.z - e.b.z) < 1e-9 and abs(e.a.z - pt.z) < 1e-6 for e in fullp)


def test_computed_range_is_slice_of_full_p_path():
    from post808.offset import p_path
    for tool in (T3, VBMT):
        blank = Blank(28, 60)
        fullp = p_path(closed_profile(RIDGE, blank, "outer"), tool)
        for rng in ((0, 0), (1, 1)):
            op = _fin(RIDGE, tool=tool, blank=blank, range=rng, comp="computed")
            assert not op.issues
            pts = [op.start] + [m.end for m in op.moves]
            assert all(_above(q, fullp) for q in pts), (tool.nose_radius, rng)
            if rng == (0, 0):
                assert op.moves[-2].end.z == approx(fullp[0].b.z) and op.moves[-2].end.x == approx(10.0)
            else:
                assert op.moves[0].end == approx(fullp[1].a)


def _ridge_tight():
    from post808.geometry import Arc
    return RIDGE[:3] + [Line(Point(-15, 10), Point(-25, 10)),
                        Arc(Point(-25, 10), Point(-25.5, 10.5), Point(-25, 10.5), True),
                        Line(Point(-25.5, 10.5), Point(-30, 10.5))]


def test_computed_range_ignores_gouge_elsewhere_but_not_at_boundary():
    from post808.offset import p_path
    prof = _ridge_tight()
    blank = Blank(21, 60)
    op = _fin(prof, blank=blank, range=(0, 0), comp="computed")
    assert not op.issues
    ext = p_path(prof[0:2], T3)
    assert op.moves[-2].end == approx(ext[0].b) and op.moves[-2].end.z == approx(-5.52, abs=0.01)
    assert all(_above(m.end, ext) for m in op.moves)
    adj = _fin(prof, blank=blank, range=(3, 3), comp="computed")
    assert adj.moves == [] and [i.code for i in adj.issues] == ["GOUGE"]


def test_range_with_allowed_undercut_is_rejected():
    op = _fin(VGROOVE, tool=CNMG, allow_undercut=True, range=(0, 2))
    assert op.moves == [] and [i.code for i in op.issues] == ["BAD_PARAM"]
