import re
from datetime import date
from pathlib import Path

from post808.post_siemens import ascii_comment, fmt, render_program
from tests.conftest import expanded_project, sample_project

GOLDEN = Path(__file__).parent / "golden"
DAY = date(2026, 12, 2)


def _text(p=None):
    return render_program(p or expanded_project(), today=DAY).text


def test_fmt():
    assert [fmt(20.0), fmt(-15.5), fmt(0.0004), fmt(-0.0001), fmt(17.53137)] == ["20", "-15.5", "0", "0", "17.531"]


def test_ascii_comment():
    assert ascii_comment("Вал Ø20") == "Val ?20"
    assert ascii_comment("Щётка") == "Shhetka"


def test_expanded_program_matches_golden():
    res = render_program(expanded_project(), today=DAY)
    assert res.ok, res.issues
    assert res.text == (GOLDEN / "expanded_shaft.MPF").read_bytes().decode("ascii")


def test_safe_line_and_end():
    t = _text().splitlines()
    assert any(l.endswith("G18 G90 G40 G71 G95 DIAMON") for l in t) and t[-1].endswith("M30")
    assert _text().endswith("\n")


def test_numbering_comments_unnumbered():
    for l in _text().splitlines():
        assert l.startswith(";") != bool(re.match(r"N\d+ ", l))


def test_g96_has_lims_capped_by_tool():
    p = expanded_project()
    p.tools[0].max_rpm = 3000
    t = _text(p)
    assert "G96 S180 LIMS=3000 M3" in t and "G96 S220 LIMS=4000 M3" in t


def test_g97_rpm():
    p = expanded_project()
    p.operations[0].cut.vc, p.operations[0].cut.rpm = None, 1200
    assert "G97 S1200 M3" in _text(p)


def test_m6_separate_block():
    p = expanded_project()
    p.settings.output.m6 = True
    lines = _text(p).splitlines()
    i = next(i for i, l in enumerate(lines) if re.search(r"T1 D1$", l))
    assert lines[i + 1].endswith(" M6")


def test_both_axes_after_tool_change_and_comp_blocks():
    p = expanded_project()
    p.operations[2].comp = "controller"
    lines = [l for l in _text(p).splitlines() if not l.startswith(";")]
    for i, l in enumerate(lines):
        if re.search(r" T\d+ D\d+$", l):
            nxt = next(m for m in lines[i + 1:] if re.search(r" [XZ]-?[\d.]+", m))
            assert " X" in nxt and " Z" in nxt
        if re.search(r"G4[012]", l) and "G18" not in l:
            assert " X" in l and " Z" in l


def test_g40_before_every_tool_change():
    comp = None
    for l in _text().splitlines():
        for g in re.findall(r"\bG4[012]\b", l):
            comp = None if g == "G40" else g
        if re.search(r"\bT\d+\b", l) and not l.startswith(";"):
            assert comp is None


def test_controller_comp_blocks_and_g40_discipline():
    p = expanded_project()
    p.operations[2].comp = "controller"
    t = _text(p)
    assert "G42" in t
    comp = None
    for l in t.splitlines():
        for g in re.findall(r"\bG4[012]\b", l):
            comp = None if g == "G40" else g
        if re.search(r"\bT\d+\b", l) and not l.startswith(";"):
            assert comp is None


def test_f_modal_and_not_on_rapid():
    for l in _text().splitlines():
        if re.search(r"\bG0\b", l):
            assert " F" not in l
    fs = re.findall(r" F([\d.]+)", _text())
    assert all(a != b for a, b in zip(fs, fs[1:]))


def test_cycle_not_implemented():
    res = render_program(sample_project(), today=DAY)
    assert not res.ok and any(i.code == "NOT_IMPLEMENTED" for i in res.issues)


def test_moves_and_previews():
    res = render_program(expanded_project(), today=DAY)
    assert len(res.previews) == 3 and res.moves[0].kind == "rapid"
    assert res.moves[0].end.x == 100 and res.moves[0].end.z == 100


def test_warnings_listed_and_ascii():
    p = expanded_project()
    p.settings.output.eol = "\r\n"
    res = render_program(p, today=DAY)
    assert res.text.endswith("\r\n") and all(ord(c) < 128 for c in res.text)


def test_missing_tool_is_error_not_crash():
    p = expanded_project()
    p.operations[0].tool_t = 9
    res = render_program(p, today=DAY)
    assert not res.ok and any(i.level == "error" for i in res.issues)


def test_comp_blocks_carry_explicit_g():
    p = expanded_project()
    p.operations[2].comp = "controller"
    p.operations.append(p.operations[2])
    comp_lines = [l for l in _text(p).splitlines() if re.search(r"G4[012]", l) and "G18" not in l]
    assert len(comp_lines) >= 4
    for l in comp_lines:
        assert re.search(r"\bG[01]\b", l) and " X" in l and " Z" in l, l


def test_user_text_cannot_make_blocks():
    for ascii_on in (True, False):
        p = expanded_project()
        p.settings.output.ascii_comments = ascii_on
        p.name, p.tools[1].comment = "a\nG1 X1", "c\r\nM30"
        lines = _text(p).splitlines()
        assert "; PROGRAM a G1 X1" in lines and "; T2 D1 OUTER R0.4 POS3 c  M30" in lines
        assert not any(re.match(r"(G1 X1|M30)$", l) for l in lines[:-1])
