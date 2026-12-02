from datetime import date
from math import hypot

import pytest

from post808.backplot import BackplotError, ParsedMove, parse_program
from post808.geometry import Point, arc_from_radius, radius
from post808.post_siemens import render_program
from tests.conftest import expanded_project, sample_project

MOTION = ("rapid", "line", "arc")


def assert_paths_equal(parsed, moves, tol=1e-3):
    got = [m for m in parsed if m.kind in MOTION]
    assert len(got) == len(moves)
    for k, (p, m) in enumerate(zip(got, moves)):
        assert p.kind == m.kind, k
        assert hypot(p.end.z - m.end.z, p.end.x - m.end.x) < tol, k
        if m.kind == "arc":
            assert hypot(p.center.z - m.center.z, p.center.x - m.center.x) < tol, k
            assert p.cw == m.cw, k


def test_backplot_roundtrip_expanded():
    res = render_program(expanded_project(), today=date(2026, 12, 2))
    assert res.ok, res.issues
    assert_paths_equal(parse_program(res.text), res.moves)


def test_backplot_roundtrip_cycle_and_cycle_moves():
    res = render_program(sample_project(), today=date(2026, 12, 2))
    parsed = parse_program(res.text)
    assert_paths_equal(parsed, res.moves)
    assert [m.name for m in parsed if m.kind == "cycle"] == ["CYCLE95", "CYCLE95"]
    assert parsed[-1].line < len(res.text.splitlines())  # contour section after M30 is not parsed


def test_backplot_large_arc_negative_cr():
    text = "G0 X20 Z0\nG2 X20 Z-10 CR=-8 F0.1\nG3 X20 Z0 CR=8\nM30\n"
    a, b = parse_program(text)[1:]
    want = arc_from_radius(Point(0, 10), Point(-10, 10), 8, cw=True, large=True)
    assert (a.kind, a.cw) == ("arc", True) and hypot(a.center.z - want.c.z, a.center.x - want.c.x) < 1e-9
    assert radius(arc_from_radius(Point(0, 10), Point(-10, 10), 8, cw=False)) == pytest.approx(8)
    assert b.kind == "arc" and b.cw is False


def test_backplot_modal_axes_and_comp():
    p = parse_program("G0 X20 Z5\nG1 X10 F0.1\nZ-5\nG42 G1 X12 Z-6\nG40 G0 X30 Z-6\nM30\n")
    assert [(m.kind, m.end) for m in p if m.kind != "comp"] == [
        ("rapid", Point(5, 10)), ("line", Point(5, 5)), ("line", Point(-5, 5)), ("line", Point(-6, 6)),
        ("rapid", Point(-6, 15))]
    assert [m.name for m in p if m.kind == "comp"] == ["G42", "G40"]


def test_backplot_rejects_unknown_word():
    with pytest.raises(BackplotError) as e:
        parse_program("G0 X20 Z0\nG1 X10 RND=2\nM30\n")
    assert e.value.word == "RND=2" and e.value.line == 2


@pytest.mark.parametrize("bad", ["G4 F1", "G94", "G1 I3", "G2 X1 Z1"])
def test_backplot_rejects_other_blocks(bad):
    with pytest.raises(BackplotError):
        parse_program("G0 X20 Z0\n%s\nM30\n" % bad)


def test_backplot_axes_without_known_g_rejected():
    with pytest.raises(BackplotError):
        parse_program("X10 Z5" + chr(10) + "M30")
