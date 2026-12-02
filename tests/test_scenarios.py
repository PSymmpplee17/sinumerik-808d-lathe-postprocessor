"""Failure and odd-input scenarios. Invariant: render_program never raises/hangs; ok=True => safe, consistent program."""
import copy
import json
import re
import subprocess
import sys
import time
from datetime import date
from pathlib import Path

import pytest

from post808.backplot import parse_program
from post808.contour import ArcEl, Coord, Contour, LineEl, Transition, resolve
from post808.geometry import Arc, Point, length, point_at
from post808.model import Blank, CutData, Facing, Finishing, Project, Roughing, Settings, save_project
from post808.post_siemens import render_program
from post808.tools import Tool
from tests.conftest import sample_project

ROOT = Path(__file__).resolve().parent.parent
C = Coord
TODAY = date(2026, 12, 2)


# ---------- helpers ----------
def build(contour=None, blank=None, tools=None, ops=None, name="TEST", mutate=None, side="outer"):
    p = sample_project()
    p.name = name
    if contour is not None:
        p.contour = contour
    if blank is not None:
        p.blank = blank
    if tools is not None:
        p.tools = tools
    if ops is not None:
        p.operations = ops
    if mutate:
        mutate(p)
    return p


def render(p, limit=5.0):
    t0 = time.perf_counter()
    res = render_program(p, today=TODAY)  # an exception here fails the scenario
    assert time.perf_counter() - t0 < limit, "render too slow"
    return res


def _code(raw):
    return re.sub(r"^N\d+\s*", "", raw.split(";")[0].strip())


def assert_program_sane(text):
    lines = text.splitlines()
    m30 = [i for i, l in enumerate(lines) if "M30" in _code(l).split()]
    assert len(m30) == 1, "exactly one M30 block expected"
    rest = [l for l in lines[m30[0] + 1:] if l.strip()]
    assert not rest or re.fullmatch(r"\S+:", rest[0].strip()), "only label sections may follow M30"
    comp = False
    for l in lines:
        code = _code(l)
        words = code.split()
        if not code or code.endswith(":") or code.startswith("CYCLE"):
            continue
        assert len([w for w in words if re.fullmatch(r"X-?[\d.]+", w)]) <= 1, l
        assert len([w for w in words if re.fullmatch(r"Z-?[\d.]+", w)]) <= 1, l
        if any(re.fullmatch(r"T\d+", w) for w in words):
            assert not comp, "tool change under active radius compensation: " + l
        comps = [w for w in words if w in ("G40", "G41", "G42")]
        if comps and "G18" not in words:  # header line carries a plain G40
            assert ("G0" in words or "G1" in words), "comp without G0/G1: " + l
            assert any(w.startswith("X") for w in words) and any(w.startswith("Z") for w in words), l
        for w in comps:
            comp = w != "G40"
    parse_program(text)  # must not raise


def invariant(p, expect=None):
    res = render(p)
    if res.ok:
        assert_program_sane(res.text)
        assert not [i for i in res.issues if i.code in ("RAPID_IN_PART", "SELF_CHECK", "NO_M30")]
    else:
        assert any(i.level == "error" for i in res.issues)
    if expect is not None:
        assert res.ok is expect, [(i.level, i.code) for i in res.issues]
    return res


def _inside(p, poly):
    ins = False
    for i in range(len(poly)):
        a, b = poly[i], poly[(i + 1) % len(poly)]
        if (a.x > p.x) != (b.x > p.x) and p.z < a.z + (p.x - a.x) * (b.z - a.z) / (b.x - a.x):
            ins = not ins
    return ins


def _dist(p, a, b):
    dz, dx = b.z - a.z, b.x - a.x
    n2 = dz * dz + dx * dx
    t = 0 if n2 == 0 else max(0, min(1, ((p.z - a.z) * dz + (p.x - a.x) * dx) / n2))
    return ((p.z - a.z - t * dz) ** 2 + (p.x - a.x - t * dx) ** 2) ** 0.5


def assert_g0_outside_part(p, res):
    prof = resolve(p.contour)
    pts = [prof[0].a]
    for e in prof:
        n = max(1, int(length(e) / 0.1))
        pts += [point_at(e, length(e) * k / n) for k in range(1, n)] + [e.b]
    poly = pts + [Point(pts[-1].z, 0.0), Point(pts[0].z, 0.0)]
    for k in range(1, len(res.moves)):
        mv = res.moves[k]
        if mv.kind != "rapid":
            continue
        a = res.moves[k - 1].end
        for i in range(41):
            q = Point(a.z + (mv.end.z - a.z) * i / 40, a.x + (mv.end.x - a.x) * i / 40)
            if _inside(q, poly) and min(_dist(q, poly[j], poly[(j + 1) % len(poly)]) for j in range(len(poly))) > 0.01:
                raise AssertionError("G0 inside part at move %d %s" % (k, q))


# ---------- 1. odd inputs ----------
T08 = Tool(1, 1, "outer", 0.8, 3)
T04 = Tool(2, 1, "outer", 0.4, 3)
BORE = Tool(4, 1, "boring", 0.4, 2)


def ops_outer(cut_r=None, cut_f=None):
    return [Facing(1, CutData(0.15, vc=180)), Roughing(1, cut_r or CutData(0.25, vc=200)),
            Finishing(2, cut_f or CutData(0.1, vc=220))]


def inner_ops():
    return [Roughing(4, CutData(0.2, vc=150), side="inner"), Finishing(4, CutData(0.1, vc=160), side="inner")]


def stepped():
    return Contour(0, 0, [LineEl(x=C(20)), LineEl(z=C(-20)), LineEl(x=C(30)), LineEl(z=C(-35))])


def _set(**kw):
    def f(p):
        for k, v in kw.items():
            obj = p
            *path, last = k.split("__")
            for a in path:
                obj = obj[int(a)] if a.isdigit() else getattr(obj, a)
            setattr(obj, last, v)
    return f


def _op(i, **kw):
    def f(p):
        for k, v in kw.items():
            tgt = p.operations[i]
            if k.startswith("cut_"):
                setattr(tgt.cut, k[4:], v)
            else:
                setattr(tgt, k, v)
    return f


def _inner(p):
    p.blank = Blank(60, 60, bore_diameter=20)
    p.tools = [BORE]
    p.operations = inner_ops()
    p.contour = Contour(0, 32, [LineEl(z=C(-1), x=C(30)), LineEl(z=C(-15)), LineEl(x=C(24)), LineEl(z=C(-25))])


ODD = [
    ("empty_contour", dict(contour=Contour(0, 0, [])), False),
    ("single_element", dict(contour=Contour(0, 0, [LineEl(x=C(20))])), None),
    ("zero_length_el", dict(contour=Contour(0, 0, [LineEl(z=C(0), x=C(0)), LineEl(x=C(20))])), False),
    ("never_reaches_blank_dia", dict(contour=Contour(0, 0, [LineEl(x=C(10)), LineEl(z=C(-20))])), None),
    ("blank_smaller_than_part", dict(blank=Blank(25, 60)), False),
    ("bore_larger_than_part_inner", dict(mutate=lambda p: (_inner(p), setattr(p.blank, "bore_diameter", 40))), False),
    ("bore_zero_inner_ops", dict(mutate=lambda p: (_inner(p), setattr(p.blank, "bore_diameter", 0.0))), False),
    ("neg_feed", dict(mutate=_op(1, cut_feed=-0.2)), False),
    ("zero_feed", dict(mutate=_op(1, cut_feed=0.0)), False),
    ("zero_depth", dict(mutate=_op(1, depth=0.0)), False),
    ("neg_depth", dict(mutate=_op(1, depth=-1.0)), False),
    ("neg_vc", dict(mutate=_op(1, cut_vc=-5.0)), False),
    ("zero_rpm", dict(mutate=_op(1, cut_vc=None, cut_rpm=0)), False),
    ("neg_rpm", dict(mutate=_op(1, cut_vc=None, cut_rpm=-500)), False),
    ("vc_and_rpm", dict(mutate=_op(1, cut_rpm=800)), False),
    ("neither_vc_nor_rpm", dict(mutate=_op(1, cut_vc=None)), False),
    ("rpm_over_limit", dict(mutate=_op(1, cut_vc=None, cut_rpm=9000)), False),
    ("huge_nose_radius", dict(tools=[Tool(1, 1, "outer", 5.0, 3), Tool(2, 1, "outer", 5.0, 3)]), None),
    ("tool_not_in_library", dict(mutate=_op(1, tool_t=9)), False),
    ("duplicate_tool_numbers", dict(tools=[Tool(1, 1, "outer", 0.8, 3), Tool(1, 1, "outer", 0.1, 3), Tool(2, 1, "outer", 0.4, 3)]), False),
    ("name_cyrillic", dict(name="ВАЛ"), False),
    ("name_spaces", dict(name="MY PART"), False),
    ("name_25_chars", dict(name="A" * 25), False),
    ("name_empty", dict(name=""), False),
    ("work_offset_G99", dict(mutate=_set(settings__output__work_offset="G99")), False),
    ("change_point_inside_blank", dict(mutate=_set(settings__safe__change_x=30.0)), False),
    ("no_operations", dict(ops=[]), None),
    ("nan_feed", dict(mutate=_op(1, cut_feed=float("nan"))), False),
    ("inf_depth", dict(mutate=_op(1, depth=float("inf"))), None),
    ("fine_feature_huge_nose", dict(contour=Contour(0, 0, [LineEl(x=C(20)), LineEl(z=C(-20), after=Transition("round", 0.4)), LineEl(x=C(30)), LineEl(z=C(-35))]), tools=[Tool(1, 1, "outer", 5.0, 3), Tool(2, 1, "outer", 5.0, 3)]), None),
    ("zero_nose_radius", dict(tools=[Tool(1, 1, "outer", 0.0, 3), Tool(2, 1, "outer", 0.0, 3)]), None),
    ("bad_edge_pos", dict(tools=[Tool(1, 1, "outer", 0.8, 12), Tool(2, 1, "outer", 0.4, 3)]), False),
    ("zero_blank_dia", dict(blank=Blank(0, 60)), False),
]


XF = {  # confirmed implementation defects (see scenario-report.md)
    "blank_smaller_than_part": "WRONG PART: blank D25 < part D36 builds ok=True, no issue",
    "bore_larger_than_part_inner": "WRONG PART: bore D40 wider than the part D30 builds ok=True, air cutting",
    "duplicate_tool_numbers": "WRONG PART: duplicate T1 D1 with different nose radius ok=True, first one silently wins",
    "nan_feed": "CONTROLLER ALARM: feed=NaN (JSON NaN literal) ok=True, 'nan' written into CYCLE95 call",
    "inf_depth": "EXCEPTION: roughing depth=inf -> ZeroDivisionError at toolpath.py:256",
    "bad_edge_pos": "EXCEPTION: tool edge_pos=12 -> KeyError at tools.py:32 (edge_pos not validated)",
    "zero_blank_dia": "WRONG PART: blank diameter 0 builds ok=True, no issue",
}


def _xf(i):
    return [pytest.mark.xfail(strict=True, reason=XF[i])] if i in XF else []


@pytest.mark.parametrize("kw,expect", [pytest.param(k, e, id=i, marks=_xf(i)) for i, k, e in ODD])
def test_odd_input(kw, expect):
    invariant(build(**kw), expect)


# ---------- 2/3. realistic parts ----------
def taper():
    return Contour(0, 0, [LineEl(x=C(20)), LineEl(z=C(-10)), LineEl(x=C(22), angle=170.0), LineEl(z=C(-35)), LineEl(x=C(40))])


def chamfer_fillet():
    return Contour(0, 0, [LineEl(x=C(30), after=Transition("chamfer", 1)), LineEl(z=C(-20), after=Transition("round", 2)),
                          LineEl(x=C(36)), LineEl(z=C(-35))])


def groove_fillet(r):
    return Contour(0, 0, [LineEl(x=C(20)), LineEl(z=C(-20), after=Transition("round", r)), LineEl(x=C(30)),
                          LineEl(z=C(-35))])


def dome():
    return Contour(0, 0, [ArcEl(cw=False, z=C(-10), x=C(20), cz=C(-10), cx=C(0)), LineEl(z=C(-25)), LineEl(x=C(30)),
                          LineEl(z=C(-35))])


OUTER = {"taper": taper, "chamfer_fillet": chamfer_fillet, "fillet_r2_nose08": lambda: groove_fillet(2),
         "fillet_r08": lambda: groove_fillet(0.8), "fillet_r04": lambda: groove_fillet(0.4), "dome": dome}
MODES = [("cycle", "controller"), ("expanded", "controller"), ("expanded", "computed")]


def with_mode(p, out, comp):
    for op in p.operations:
        if op.kind in ("roughing", "finishing"):
            op.output = out
        if op.kind == "finishing":
            op.comp = comp
    return p


@pytest.mark.parametrize("out,comp", MODES, ids=["cycle", "exp_ctrl", "exp_comp"])
@pytest.mark.parametrize("part", sorted(OUTER))
def test_outer_part(part, out, comp):
    p = with_mode(build(contour=OUTER[part](), blank=Blank(40, 60)), out, comp)
    res = invariant(p, None if part == "fillet_r04" else True)  # r0.4 under a 0.8 nose may legitimately GOUGE
    if res.ok:
        assert_g0_outside_part(p, res)


@pytest.mark.parametrize("tool_r", [0.4, 0.8])
def test_fillet_r2_with_each_nose(tool_r):
    p = with_mode(build(contour=groove_fillet(2), blank=Blank(40, 60),
                        tools=[Tool(1, 1, "outer", tool_r, 3), Tool(2, 1, "outer", tool_r, 3)]), "expanded", "computed")
    invariant(p, True)


@pytest.mark.parametrize("out,comp", MODES, ids=["cycle", "exp_ctrl", "exp_comp"])
def test_bore_two_steps(out, comp):
    p = build(mutate=_inner)
    invariant(with_mode(p, out, comp))


def test_realistic_outer_is_ok_baseline():
    # the plain stepped shaft must build in every mode (otherwise the matrix above proves nothing)
    for out, comp in MODES:
        invariant(with_mode(build(contour=stepped(), blank=Blank(40, 60)), out, comp), True)


# ---------- 4. CLI ----------
def cli(*args):
    return subprocess.run([sys.executable, "-m", "post808", *map(str, args)], cwd=str(ROOT), capture_output=True,
                          text=True, encoding="utf-8", errors="replace", timeout=30)


def _no_tb(r):
    assert "Traceback" not in r.stderr and "Traceback" not in r.stdout


def test_cli_invalid_json(tmp_path):
    f = tmp_path / "p.json"
    f.write_text("{not json", encoding="utf-8")
    r = cli("build", f)
    assert r.returncode != 0 and not list(tmp_path.glob("*.MPF")) and "Traceback" not in r.stderr


def test_cli_missing_key(tmp_path):
    f = tmp_path / "p.json"
    f.write_text(json.dumps({"name": "A"}), encoding="utf-8")
    r = cli("build", f)
    assert r.returncode != 0 and not list(tmp_path.glob("*.MPF")) and "Traceback" not in r.stderr


def test_cli_cyrillic_name(tmp_path):
    f = tmp_path / "p.json"
    save_project(build(name="ВАЛ"), f)
    r = cli("build", f)
    assert r.returncode != 0 and not list(tmp_path.glob("*.MPF")) and "Traceback" not in r.stderr


_TB = pytest.mark.xfail(strict=True, reason="EXCEPTION: wrong JSON value type passes load_project and crashes "
                        "render_program/resolve: CLI prints a Traceback instead of a message")


@pytest.mark.parametrize("mut", [lambda d: d["blank"].pop("length"), lambda d: d["contour"].__setitem__("elements", "x"),
                                 lambda d: d["operations"].append({"kind": "drill"}),
                                 pytest.param(lambda d: d["tools"][0].__setitem__("t", "a"), marks=_TB),
                                 lambda d: d.__setitem__("blank", None),
                                 lambda d: d["contour"]["elements"][0].__setitem__("type", "spline"),
                                 pytest.param(lambda d: d["contour"]["elements"][0].__setitem__("x", {"value": "abc", "inc": False}), marks=_TB)],
                         ids=["no_length", "elements_str", "bad_op_kind", "tool_t_str", "blank_null", "bad_el_type",
                              "coord_str"])
def test_cli_malformed_structure(tmp_path, mut):
    f = tmp_path / "p.json"
    save_project(build(), f)
    d = json.loads(f.read_text(encoding="utf-8"))
    mut(d)
    f.write_text(json.dumps(d), encoding="utf-8")
    r = cli("build", f)
    assert r.returncode != 0 and not list(tmp_path.glob("*.MPF"))
    _no_tb(r)


def test_cli_unwritable_output_dir(tmp_path):
    f = tmp_path / "p.json"
    save_project(build(), f)
    r = cli("build", f, "-o", tmp_path / "nodir" / "x.MPF")
    assert r.returncode != 0 and "Traceback" not in r.stderr


# ---------- 5. timing ----------
@pytest.mark.parametrize("contour", [
    Contour(0, 0, [LineEl(x=C(20)), LineEl(z=C(-200))]),
    Contour(0, 0, [LineEl(x=C(20)), LineEl(z=C(-0.05)), LineEl(x=C(21)), LineEl(z=C(-0.1)), LineEl(x=C(20)),
                   LineEl(z=C(-30)), LineEl(x=C(40)), LineEl(z=C(-60))]),
], ids=["long_shaft", "micro_steps"])
@pytest.mark.parametrize("small_depth", [0.001, 2.0])
def test_timing_fine_depth(contour, small_depth):
    p = build(contour=contour, blank=Blank(40, 260))
    p.operations[1].depth = small_depth
    invariant(p)
