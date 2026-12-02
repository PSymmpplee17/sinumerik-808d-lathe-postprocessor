from datetime import date

import pytest

from post808.checks import check_program_text, check_project, validate_program_name
from post808.contour import Contour, Coord, LineEl
from post808.geometry import Point
from post808.post_siemens import render_program
from post808.toolpath import Move
from tests.conftest import expanded_project, sample_project

DAY = date(2026, 12, 2)


def codes(issues, level=None):
    return [i.code for i in issues if level is None or i.level == level]


def text_codes(body):
    return codes(check_program_text(body + "\nM30\n"), "error")


def test_name_rules():
    assert validate_program_name("SHAFT_01") is None
    assert "24" in validate_program_name("A" * 25) and "VAL" in validate_program_name("ВАЛ")
    for bad in ("", "1AB", "ab", "A B", "A\n"):
        assert validate_program_name(bad)


def test_clean_text_has_no_issues():
    for p in (sample_project(), expanded_project()):
        assert check_program_text(render_program(p, today=DAY).text) == []


def test_t_with_active_comp_detected():
    assert "T_WITH_COMP" in text_codes("G1 G42 X10 Z0\nT2 D1")
    assert text_codes("G1 G42 X10 Z0\nG1 G40 X20 Z0\nT2 D1") == []


def test_comp_on_arc_or_one_axis_or_without_g_detected():
    assert "COMP_NOT_LINEAR" in text_codes("G2 G41 X10 Z0 CR=5")
    assert "COMP_NOT_LINEAR" in text_codes("G1 G41 X10")
    assert "COMP_NOT_LINEAR" in text_codes("G41 X10 Z0")
    assert "COMP_NOT_LINEAR" in text_codes("G1 X10 Z0\nG40 X20 Z0")
    assert text_codes("G18 G90 G40 G71 G95 DIAMON") == []


def test_six_m_detected():
    assert "TOO_MANY_M" in text_codes("M3 M8 M9 M5 M4 M3")
    assert text_codes("M3 M8 M9 M5 M4") == []


def test_dup_address_block_length_no_m30_labels():
    assert "DUP_ADDRESS" in text_codes("G1 X10 X20")
    assert text_codes("G1 G42 X10 Z1 M3 M8") == []
    assert "BLOCK_TOO_LONG" in text_codes("; " + "A" * 200)
    assert "NO_M30" in codes(check_program_text("G0 X1 Z1\n"))
    assert "LABEL" in codes(check_program_text("M30\nTOOLONGLABEL:\nG0 X1 Z1\n"))
    assert "LABEL" in codes(check_program_text("M30\nA:\nG0 X1 Z1\n"))
    assert codes(check_program_text("M30\nCON1:\nG0 X1 Z1\nCON1_E:\n")) == []


def test_comp_in_contour_detected():
    assert "COMP_IN_CONTOUR" in codes(check_program_text("M30\nCON1:\nG1 G41 X1 Z1\nCON1_E:\n"))


def project_codes(p, level="error"):
    res = render_program(p, today=DAY)
    return codes(check_project(p, res.previews, res.moves, res.owners), level)


def test_samples_are_clean():
    assert project_codes(sample_project()) == [] and project_codes(expanded_project()) == []


def test_cyrillic_name_blocks_build():
    p = sample_project()
    p.name = "ВАЛ"
    res = render_program(p, today=DAY)
    assert not res.ok and "NAME" in codes(res.issues, "error")


def test_vc_rpm_params():
    for kw in ({"vc": None, "rpm": None}, {"vc": 100, "rpm": 500}, {"vc": -1}, {"feed": 0.0001}):
        p = sample_project()
        for k, v in kw.items():
            setattr(p.operations[1].cut, k, v)
        assert "BAD_PARAM" in project_codes(p), kw


def test_rpm_over_limit_and_bad_work_offset_and_depth():
    p = sample_project()
    p.operations[1].cut.vc, p.operations[1].cut.rpm = None, 9000
    assert "RPM" in project_codes(p)
    p = sample_project()
    p.settings.output.work_offset = "G54\nM30"
    assert "BAD_PARAM" in project_codes(p)
    p = sample_project()
    p.operations[1].depth = 0
    assert "BAD_PARAM" in project_codes(p)


def test_envelope_and_soft_limits():
    p = sample_project()
    p.settings.machine.max_turn_dia = 20
    assert "ENVELOPE" in project_codes(p)
    p = sample_project()
    p.settings.machine.max_turn_len = 10
    assert "ENVELOPE" in project_codes(p)
    p = sample_project()
    p.settings.machine.soft_limits = (0, 100, -100, 50)  # change point Z100, X200 are outside
    assert "ENVELOPE" in project_codes(p)
    p.settings.machine.soft_limits = (-10, 400, -100, 150)
    assert project_codes(p) == []


def test_change_point_low():
    p = sample_project()
    p.settings.safe.change_x = 33  # blank D32 + clearance 2 -> radius 18 needed
    assert "CHANGE_POINT" in project_codes(p)


def test_finishing_without_roughing_blocks():
    p = sample_project()
    del p.operations[1]
    res = render_program(p, today=DAY)
    assert not res.ok and "NO_ROUGHING" in codes(res.issues, "error")
    p = sample_project()  # d30 shaft in a d32 blank: 1 mm per side is allowed without roughing
    p.contour = Contour(0.0, 30.0, [LineEl(z=Coord(-20)), LineEl(x=Coord(31)), LineEl(z=Coord(-35))])
    del p.operations[1]
    assert "NO_ROUGHING" not in project_codes(p)


def test_safe_off_warning():
    p = sample_project()
    p.operations[2].safe.enabled = False
    assert "SAFE_OFF" in project_codes(p, "warning")


def test_inner_bore_too_small():
    p = sample_project()
    p.blank.bore_diameter = 3  # radius 1.5 - clearance 2 < 0
    p.operations[1].side = "inner"
    assert "NO_BORE" in project_codes(p)


def test_rapid_through_part_detected():
    p = expanded_project()
    res = render_program(p, today=DAY)
    assert "RAPID_IN_PART" not in codes(check_project(p, res.previews, res.moves, res.owners))
    # a rapid straight down through the d20 shoulder at z=-10, owned by the roughing op
    moves = res.moves + [Move("rapid", Point(-10, 0))]
    assert "RAPID_IN_PART" in codes(check_project(p, res.previews, moves, res.owners + [1]), "error")


def test_rapid_in_bore_part_uses_inner_side():
    p = expanded_project()
    res = render_program(p, today=DAY)
    p.operations[1].side = "inner"  # same moves judged against the bore profile: the d32 area beyond d20 is material
    moves = res.moves + [Move("rapid", Point(-10, 12))]
    assert "RAPID_IN_PART" in codes(check_project(p, res.previews, moves, res.owners + [1]), "error")


def test_semicircle_cr_rounded_up_and_arc_cr_clean():
    from post808.geometry import Arc
    from post808.post_siemens import _Writer
    w = _Writer(Point(-10, 15))
    third = 10 / 3
    w.move(Move("arc", Point(-10 - 2 * third, 15), 0.1, Point(-10 - third, 15), False))
    assert "CR=3.334" in w.lines[-1] and "Z-16.667" in w.lines[-1]
    assert codes(check_program_text("G0 X30 Z-10\n" + w.lines[-1] + "\nM30\n")) == []


def test_arc_cr_chord_too_long_detected():
    assert "ARC_CR" in text_codes("G0 X30 Z-10\nG3 X30 Z-16.667 CR=3.333")
    assert "ARC_CR" not in text_codes("G0 X30 Z-10\nG3 X30 Z-16.667 CR=3.334")
    assert "ARC_CR" not in text_codes("G0 X30 Z-10\nG3 X30 Z-20 CR=-8")


def test_self_check_on_goldens_and_corrupted_text():
    from post808.backplot import compare_moves, parse_program
    for p in (sample_project(), expanded_project()):
        res = render_program(p, today=DAY)
        assert "SELF_CHECK" not in codes(res.issues)
        assert compare_moves(parse_program(res.text), res.moves) is None
        bad = res.text.replace("G1 X-1.6", "G1 X-1.5", 1) if "G1 X-1.6" in res.text else res.text.replace("Z-20", "Z-21", 1)
        assert compare_moves(parse_program(bad), res.moves)


def test_cycle_contour_beyond_envelope_even_without_preview():
    p = sample_project()
    p.contour.elements[2].x.value = 400
    assert "ENVELOPE" in codes(check_project(p, []), "error")
