from pytest import approx

from post808.geometry import Arc, Line, Point, translate
from post808.model import Blank, Roughing, SafeSettings
from post808.toolpath import _in_material, closed_profile, roughing_path
from post808.tools import Tool
from tests.fixtures import BORE_PROFILE, CUT, STEPPED, T3, T_BORE, VBMT, VGROOVE


def _rough(profile, tool=T3, blank=None, **kw):
    kw.setdefault("output", "expanded")
    return roughing_path(profile, blank or Blank(32, 60, 1.0), tool, Roughing(tool.t, CUT, **kw), SafeSettings())


def _codes(op):
    return [(i.level, i.code) for i in op.issues]


def test_roughing_levels_stepped_shaft():
    op = _rough(STEPPED, depth=2.0)
    passes = [m for m in op.moves if m.kind == "line" and m.end.z == approx(-19.9)]
    assert [m.end.x for m in passes][:3] == approx([14.1, 12.2, 10.3])
    assert op.start == approx(Point(3.0, 18.0)) and not op.issues
    assert all(m.feed == CUT.feed for m in op.moves if m.kind != "rapid")


def test_roughing_final_profile_pass_ends_at_blank():
    op = _rough(STEPPED)
    assert op.moves[-1].kind == "line" and op.moves[-1].end.x + 0.8 >= 16 - 1e-9  # P is the code-3 corner, 0.8 below the nose centre


def test_roughing_retract_never_exceeds_step():
    op = _rough(STEPPED, depth=2.0, retract=5.0)
    i = next(k for k, m in enumerate(op.moves) if m.kind == "line" and m.end.x == approx(14.1))
    a, b = op.moves[i].end, op.moves[i + 1].end
    assert b.x - a.x == approx(1.9) and b.z - a.z == approx(1.9)


def test_roughing_every_rapid_in_air():
    op = _rough(STEPPED, allow_x=0.3, allow_z=0.1)
    obstacle = [translate(e, 0.1, 0.3) for e in closed_profile(STEPPED, Blank(32, 60, 1.0), "outer")]
    cur, n = op.start, 0
    for m in op.moves:
        if m.kind == "rapid":
            for i in range(0, 41):
                q = Point(cur.z + (m.end.z - cur.z) * i / 40, cur.x + (m.end.x - cur.x) * i / 40)
                assert not _in_material(q, obstacle)
            n += 1
        cur = m.end
    assert n >= 4


def test_roughing_pocket_left_warning():
    op = _rough(VGROOVE, tool=VBMT)
    assert ("warning", "POCKET_LEFT") in _codes(op) and op.moves


def test_roughing_gouge_is_error():
    concave = [Line(Point(0, 10), Point(-5, 10)), Arc(Point(-5, 10), Point(-5.5, 10.5), Point(-5, 10.5), True),
               Line(Point(-5.5, 10.5), Point(-10, 10.5))]
    op = _rough(concave)
    assert ("error", "GOUGE") in _codes(op)  # A6: no path without nose offset


def test_inner_roughing_requires_bore():
    op = _rough(BORE_PROFILE, tool=T_BORE, blank=Blank(60, 40), side="inner")
    assert _codes(op) == [("error", "NO_BORE")] and op.moves == []


def test_inner_roughing_bore_too_big():
    op = _rough(BORE_PROFILE, tool=T_BORE, blank=Blank(60, 40, bore_diameter=40), side="inner")
    assert ("warning", "NOTHING_TO_CUT") in _codes(op) and op.moves == []


def test_roughing_bad_depth():
    for kw in ({"depth": 0.0}, {"retract": -1.0}):
        op = _rough(STEPPED, **kw)
        assert _codes(op) == [("error", "BAD_PARAM")] and op.moves == []


def test_roughing_no_stock():
    shaft = [Line(Point(0, 15), Point(-20, 15))]
    op = _rough(shaft, tool=Tool(1, 1, "outer", 0.8, 9), blank=Blank(30, 60, 0.0), allow_x=0.0, allow_z=0.0)
    assert ("warning", "NOTHING_TO_CUT") in _codes(op) and op.moves == []


def test_inner_roughing_mirrors_outer():
    op = _rough(BORE_PROFILE, tool=T_BORE, blank=Blank(60, 40, bore_diameter=20), side="inner", depth=2.0)
    cuts = [m for m in op.moves if m.kind == "line"][:8:2]  # first G1 of each of the first four passes
    lv = [m.end.x for m in cuts]
    assert lv[0] > 10 and lv == sorted(lv) and lv[1] - lv[0] == approx(lv[2] - lv[1])
    assert all(b.end.x < a.end.x for a, b in zip(cuts, [m for m in op.moves if m.kind == "line"][1:8:2]))  # retract goes inward
    assert op.start == approx(Point(3.0, 8.0)) and not op.issues


FACED = [Line(Point(0, 0), Point(0, 10))] + STEPPED


def test_roughing_leading_face_levels_and_no_air_pass():
    op = _rough(FACED, depth=2.0, allow_x=0.3, allow_z=0.1)
    passes = [m for m in op.moves if m.kind == "line" and m.end.z == approx(-19.9)]
    assert [m.end.x for m in passes][:3] == approx([14.1, 12.2, 10.3])
    last_rapid = max(k for k, m in enumerate(op.moves) if m.kind == "rapid")
    assert all(m.end.z <= 1e-9 for m in op.moves[:last_rapid] if m.kind == "line")


def test_roughing_leading_face_every_rapid_in_air():
    op = _rough(FACED, depth=2.0, allow_x=0.3, allow_z=0.1)
    obstacle = [translate(e, 0.1, 0.3) for e in closed_profile(FACED, Blank(32, 60, 1.0), "outer")]
    cur, n = op.start, 0
    for m in op.moves:
        if m.kind == "rapid":
            for i in range(0, 41):
                q = Point(cur.z + (m.end.z - cur.z) * i / 40, cur.x + (m.end.x - cur.x) * i / 40)
                assert not _in_material(q, obstacle)
            n += 1
        cur = m.end
    assert n >= 4
