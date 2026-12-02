from datetime import date
from pathlib import Path

from post808.contour import Contour, Coord, LineEl
from post808.cycles import contour_section, cycle95_call, validate_cycle95_contour
from post808.contour import resolve
from post808.geometry import Arc, Line, Point
from post808.model import CutData, Finishing, Roughing
from post808.post_siemens import render_program
from tests.fixtures import CNMG
from tests.conftest import sample_project

GOLDEN = Path(__file__).parent / "golden"
DAY = date(2026, 12, 2)


def test_cycle95_call_rough():
    assert cycle95_call("CON1", Roughing(1, CutData(0.25, vc=180), depth=2, feed_plunge=0.12)) == \
        'CYCLE95("CON1:CON1_E", 2, 0.1, 0.3, 0, 0.25, 0.12, 0.125, 1, , , 1)'


def test_cycle95_call_variants():
    r = Roughing(1, CutData(0.25, vc=180), side="inner", dt=0.5, dam=3, retract=0.5)
    assert cycle95_call("CON2", r) == 'CYCLE95("CON2:CON2_E", 2, 0.1, 0.3, 0, 0.25, 0.125, 0.125, 3, 0.5, 3, 0.5)'
    f = Finishing(2, CutData(0.1, vc=220))
    assert cycle95_call("CON1", f) == 'CYCLE95("CON1:CON1_E", 1, 0, 0, 0, 0.1, 0.1, 0.1, 5, , , 1)'
    f.side = "inner"
    assert cycle95_call("CON1", f).split(", ")[8] == "7"


def test_contour_section_like_manual():  # shape as ch2 p.223-224
    prof = resolve(Contour(0, 0, [LineEl(x=Coord(20)), LineEl(z=Coord(-20)), LineEl(x=Coord(30))]))
    assert contour_section("CON1", prof) == ["CON1:", "G0 Z0 X0", "G1 X20", "Z-20", "X30", "CON1_E:"]


def test_contour_section_arc_has_g_and_cr():
    a = Arc(Point(-5, 10), Point(-7, 12), Point(-5, 12), True)  # quarter, cw
    lines = contour_section("CON1", [Line(Point(0, 10), Point(-5, 10)), a, Line(Point(-7, 12), Point(-9, 12))])
    assert lines == ["CON1:", "G0 Z0 X20", "G1 Z-5", "G2 Z-7 X24 CR=2", "G1 Z-9", "CON1_E:"]


def test_cycle_rejects_short_contour():
    errs = validate_cycle95_contour([Line(Point(0, 5), Point(-5, 5)), Line(Point(-5, 5), Point(-5, 8))], "outer", CNMG)
    assert errs and errs[0].code == "CYCLE_CONTOUR" and "развёрнутый код" in errs[0].message


def test_cycle_rejects_arc_over_180():
    arc = Arc(Point(-3, 10), Point(-5, 12), Point(-5, 10), True)  # 270 deg
    errs = validate_cycle95_contour([Line(Point(0, 10), Point(-3, 10)), arc, Line(Point(-5, 12), Point(-8, 12))],
                                    "outer", CNMG)
    assert errs and errs[0].code == "CYCLE_CONTOUR" and "180" in errs[0].message


def test_cycle_rejects_overhang():
    prof = [Line(Point(0, 5), Point(-10, 5)), Line(Point(-10, 5), Point(-5, 8)), Line(Point(-5, 8), Point(-5, 10))]
    errs = validate_cycle95_contour(prof, "outer", CNMG)
    assert errs and "развёрнутый код" in errs[0].message


def test_cycle_accepts_sample_contour():
    from post808.toolpath import closed_profile
    p = sample_project()
    prof = closed_profile(resolve(p.contour), p.blank, "outer")
    assert validate_cycle95_contour(prof, "outer", p.tools[0]) == []


def test_invalid_contour_blocks_op():
    p = sample_project()
    p.operations = [p.operations[1]]
    p.contour.elements = [LineEl(z=Coord(-20)), LineEl(x=Coord(32))]
    res = render_program(p, today=DAY)
    assert not res.ok and any(i.code == "CYCLE_CONTOUR" for i in res.issues)
    assert "CYCLE95" not in res.text and res.previews == []


def test_cycle_program_matches_golden():
    res = render_program(sample_project(), today=DAY)
    assert res.ok, res.issues
    assert res.text == (GOLDEN / "cycle_shaft.MPF").read_bytes().decode("ascii")


def test_same_contour_reuses_label():
    t = render_program(sample_project(), today=DAY).text
    assert t.splitlines().count("CON1:") == 1 and "CON2" not in t and t.count("CYCLE95") == 2
    assert t.index("M30") < t.index("\nCON1:\n")
    assert t.splitlines()[-1] == "CON1_E:"


def test_moves_and_previews_cycle():
    res = render_program(sample_project(), today=DAY)
    assert [(p.op_index, p.approximate) for p in res.previews] == [(0, False), (1, True), (2, True)]
    assert all(m.kind == "rapid" or m.feed is not None for m in res.moves)


def test_explicit_retract_after_cycle():
    lines = render_program(sample_project(), today=DAY).text.splitlines()
    idx = [i for i, l in enumerate(lines) if "CYCLE95" in l]
    assert len(idx) == 2
    for i in idx:
        assert [l.split(" ", 1)[1] for l in lines[i + 1:i + 4]] == ["G0 X36", "Z100", "X200"]


def test_cycle_finishing_range_or_passes_rejected():
    for kw in ({"range": (0, 1)}, {"passes": 2}):
        p = sample_project()
        for k, v in kw.items():
            setattr(p.operations[2], k, v)
        res = render_program(p, today=DAY)
        assert not res.ok and any(i.code == "BAD_PARAM" and "развёрнутый код" in i.message for i in res.issues)
        assert res.text.count("CYCLE95") == 1


def test_inner_retract_explicit_after_cycle():
    p = sample_project()
    p.blank.bore_diameter = 10
    p.operations = [Finishing(2, CutData(0.1, vc=220), side="inner")]
    p.contour = Contour(0, 20, [LineEl(z=Coord(-10)), LineEl(x=Coord(12)), LineEl(z=Coord(-20))])
    res = render_program(p, today=DAY)
    lines = res.text.splitlines()
    i = next(k for k, l in enumerate(lines) if "CYCLE95" in l)
    assert [l.split(" ", 1)[1] for l in lines[i + 1:i + 4]] == ["G1 X2 Z3 F0.1", "G0 X200", "Z100"]
