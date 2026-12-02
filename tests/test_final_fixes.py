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
    if mode == "controller":
        assert "BAD_PARAM" in codes(invariant(_c1_inner(mode), False), "error")  # R28 guard
        return
    res = invariant(_c1_inner(mode), True)
    assert "RAPID_IN_PART" not in codes(res)
    _no_z_feed_through_part(res, 10.0, 100.0)


def test_c1_outer_approach_is_radial_and_ok():
    res = invariant(_c1_outer("controller"), False)  # R28 guard refuses range + controller comp
    assert "BAD_PARAM" in codes(res, "error")


def test_r28_range_finishing_with_controller_comp_refused():
    op = finishing_path(STEPPED, Blank(32, 60), T3, Finishing(1, CUT, range=(2, 2), comp="controller"), SafeSettings())
    assert op.moves == [] and [(i.level, i.code) for i in op.issues] == [("error", "BAD_PARAM")]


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
@pytest.mark.parametrize("mode", ["computed"])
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


# ---------- B1-B3, B6: validation ----------
def test_b1_blank_and_bore_checks():
    assert "BLANK_TOO_SMALL" in codes(render(build(blank=Blank(25, 60))), "error")
    assert "BAD_PARAM" in codes(render(build(blank=Blank(0, 60))), "error")
    assert "BAD_PARAM" in codes(render(build(blank=Blank(40, 0))), "error")
    from tests.test_scenarios import _inner
    p = build(mutate=_inner)
    p.blank.bore_diameter = 40
    assert "BORE_TOO_BIG" in codes(render(p), "error")


def test_b2_duplicate_tool():
    p = build(tools=[Tool(1, 1, "outer", 0.8, 3), Tool(1, 1, "outer", 0.1, 3), Tool(2, 1, "outer", 0.4, 3)])
    assert "DUP_TOOL" in codes(render(p), "error")


@pytest.mark.parametrize("bad", [float("nan"), float("inf")])
def test_b3_non_finite_numbers(bad):
    for mut in (lambda p: setattr(p.operations[1].cut, "feed", bad), lambda p: setattr(p.operations[1], "depth", bad),
                lambda p: setattr(p.blank, "diameter", bad), lambda p: setattr(p.settings.safe, "clear_radial", bad),
                lambda p: setattr(p.tools[0], "nose_radius", bad)):
        p = build()
        mut(p)
        res = render(p)
        assert not res.ok and "BAD_PARAM" in codes(res, "error") and "nan" not in res.text.lower()


def test_b3_retract_must_be_positive():
    p = build()
    p.operations[1].retract = 0.0
    assert "BAD_PARAM" in codes(render(p), "error")


def test_b6_change_z_beyond_face():
    p = build()
    p.settings.safe.change_z = 2.5  # face_allowance 1 + clear_axial 2 = 3
    assert "CHANGE_POINT" in codes(render(p), "error")


# ---------- B4: load_project types and enums ----------
def _loaded(tmp_path, mut):
    import json
    from post808.model import load_project, save_project
    f = tmp_path / "p.json"
    save_project(build(), f)
    d = json.loads(f.read_text(encoding="utf-8"))
    mut(d)
    f.write_text(json.dumps(d), encoding="utf-8")
    return load_project(f)


@pytest.mark.parametrize("mut,field", [
    (lambda d: d["operations"][1]["cut"].__setitem__("coolant", "false"), "coolant"),
    (lambda d: d["blank"].__setitem__("diameter", True), "diameter"),
    (lambda d: d["blank"].__setitem__("diameter", "40"), "diameter"),
    (lambda d: d["tools"][0].__setitem__("edge_pos", 3.5), "edge_pos"),
    (lambda d: d["operations"][1].__setitem__("side", "middle"), "side"),
    (lambda d: d["operations"][1].__setitem__("output", "gcode"), "output"),
    (lambda d: d["operations"][2].__setitem__("comp", "none"), "comp"),
    (lambda d: d["tools"][0].__setitem__("kind", "saw"), "kind"),
    (lambda d: d["contour"].__setitem__("x_mode", "inch"), "x_mode"),
    (lambda d: d["contour"]["elements"][0]["after"].__setitem__("kind", "bevel"), "kind"),
    (lambda d: d["operations"][1]["cut"].__setitem__("spindle_dir", "M5"), "spindle_dir"),
    (lambda d: d["name"].__class__ and d.__setitem__("name", 5), "name"),
    (lambda d: d["contour"]["elements"][0]["x"].__setitem__("inc", "no"), "inc"),
])
def test_b4_load_rejects_wrong_types_and_enums(tmp_path, mut, field):
    with pytest.raises(ValueError) as e:
        _loaded(tmp_path, mut)
    assert field in str(e.value)


def test_b4_valid_project_still_loads(tmp_path):
    assert _loaded(tmp_path, lambda d: None).name == "TEST"


# ---------- B5: CLI ----------
def test_b5_cli_bad_output_stem_and_stale_file_warning(tmp_path):
    from post808.model import save_project
    from tests.test_scenarios import cli
    src = tmp_path / "p.json"
    save_project(build(), src)
    r = cli("build", src, "-o", tmp_path / "bad name.MPF")
    assert r.returncode == 1 and "NAME" in r.stdout and not list(tmp_path.glob("*.MPF"))
    out = tmp_path / "TEST.MPF"
    out.write_text("OLD", encoding="ascii")
    p = build()
    p.operations[1].cut.feed = 0.0
    save_project(p, src)
    r = cli("build", src)
    assert r.returncode == 1 and "WARNING" in r.stdout and "НЕ обновлён" in r.stdout
    assert out.read_text(encoding="ascii") == "OLD"


def test_b5_cli_internal_error_one_line(tmp_path, monkeypatch, capsys):
    from post808 import __main__ as m
    from post808.model import save_project
    src = tmp_path / "p.json"
    save_project(build(), src)
    monkeypatch.setattr(m, "render_program", lambda p: 1 / 0)
    assert m.main(["build", str(src)]) == 3
    out = capsys.readouterr().out.strip().splitlines()
    assert len(out) == 1 and out[0].startswith("внутренняя ошибка: ZeroDivisionError")


def test_b5_cli_oserror_without_strerror(tmp_path, monkeypatch, capsys):
    from post808 import __main__ as m

    def boom(path):
        raise OSError("sporadic failure")
    monkeypatch.setattr(m, "load_project", boom)
    assert m.main(["build", "x.json"]) == 2
    assert "sporadic failure" in capsys.readouterr().out


# ---------- C: output consistency ----------
def test_c1_f_rewritten_after_cycle95():
    p = build()
    p.operations[0].cut.feed = 0.15
    p.operations[2].cut.feed = 0.15
    p.operations[2].output, p.operations[2].comp = "expanded", "computed"  # facing(expanded) F0.15, cycle roughing, finishing F0.15
    text = render(p).text
    assert text.count("F0.15") >= 2 and "CYCLE95" in text


def test_c2_writer_skips_zero_length_and_flags_closed_arc():
    from post808.geometry import Arc, radius, sweep
    from post808.post_siemens import _Writer
    w = _Writer(Point(5, 10))
    w.fresh = False
    w.move(Move("line", Point(5.0001, 10.00002), 0.1))
    w.move(Move("rapid", Point(5.0002, 10.00001)))
    assert w.lines == [] and len(w.moves) == 0 and not w.errors
    tiny = Arc(Point(5, 10), Point(5.0004, 10), Point(5.0002, 10.0002), False)
    big = [cw for cw in (False, True) if radius(Arc(Point(5, 10), Point(5.0004, 10), Point(5.0002, 10.5), cw)) * sweep(
        Arc(Point(5, 10), Point(5.0004, 10), Point(5.0002, 10.5), cw)) > 1]
    w.move(Move("arc", tiny.b, 0.1, tiny.c, False))  # a speck: skipped silently
    assert w.lines == [] and not w.errors
    w.move(Move("arc", Point(5.0004, 10), 0.1, Point(5.0002, 10.5), big[0]))  # a whole circle: refuse
    assert w.lines == [] and w.errors and "R0.5" in w.errors[0]


def test_c2_near_tangent_join_has_no_empty_blocks():
    c = Contour(0, 0, [LineEl(x=C(20)), LineEl(z=C(-20), after=Transition("round", 2)), LineEl(x=C(30)), LineEl(z=C(-35))])
    p = build(contour=c, blank=Blank(40, 60))
    for op in p.operations[1:]:
        op.output = "expanded"
    res = render(p)
    assert all(l.split(" ", 1)[-1].strip() != "" for l in res.text.splitlines() if l.startswith("N"))


def test_c3_contour_section_cr_rounded_up_and_checked():
    from post808.checks import check_program_text
    from post808.cycles import contour_section
    from post808.geometry import Arc
    a, b = Point(0, 5), Point(0, 8.0003)
    sec = contour_section("CON1", [Arc(a, b, Point(0, 6.50015), True)])
    assert any(l.endswith("CR=1.501") for l in sec), sec
    bad = "M30\nCON1:\nG0 Z0 X10\nG3 Z0 X16.001 CR=1.5\nCON1_E:\n"
    assert "ARC_CR" in [i.code for i in check_program_text(bad)]
    assert "ARC_CR" not in [i.code for i in check_program_text(bad.replace("CR=1.5", "CR=1.501"))]


def test_c4_compare_detects_minor_major_swap():
    from post808.backplot import compare_moves, parse_program
    from post808.geometry import arc_from_radius
    a, b = Point(0, 10), Point(-3, 13)
    parsed = parse_program("G0 X20 Z0\nG3 X26 Z-3 CR=3\nM30\n")
    ok, swapped = (arc_from_radius(a, b, 3, False, large) for large in (False, True))
    assert compare_moves(parsed, [Move("rapid", a), Move("arc", b, 0.1, ok.c, False)]) is None
    assert "центр" in compare_moves(parsed, [Move("rapid", a), Move("arc", b, 0.1, swapped.c, False)])


def test_c5_arc_by_centre_snapped_and_radius_xor_centre():
    from post808.contour import ArcEl, ContourError, resolve
    from post808.geometry import radius
    c = Contour(0, 10, [ArcEl(cw=False, z=C(-3), x=C(16), cz=C(0.001), cx=C(16.004))], x_mode="diameter")
    arc = resolve(c)[0]
    assert abs(((arc.a.z - arc.c.z) ** 2 + (arc.a.x - arc.c.x) ** 2) ** 0.5 - ((arc.b.z - arc.c.z) ** 2 + (arc.b.x - arc.c.x) ** 2) ** 0.5) < 1e-12
    both = Contour(0, 10, [ArcEl(cw=False, z=C(-3), x=C(16), cz=C(0), cx=C(16), radius=3)])
    with pytest.raises(ContourError, match="радиус, либо центр"):
        resolve(both)


def test_c6_shadow_chord_tolerance():
    from post808 import shadow
    assert shadow.CHORD <= 0.001
