"""Last gate before the file is written: text checks of the finished program and checks of the project."""
from __future__ import annotations

import re
from math import ceil, hypot
from typing import List, Optional, Sequence, Set, Tuple

from .contour import ContourError, resolve
from .geometry import Point, length, point_at
from .issues import Issue
from .model import Facing, Project, find_tool
from .post_siemens import Preview, ascii_comment
from .safe_moves import change_point, _clear
from .toolpath import Move, closed_profile

_NAME = re.compile(r"[A-Z][A-Z0-9_]*")
_LABEL = re.compile(r"[A-Z_][A-Z_][A-Z0-9_]{0,6}")
_OFFSETS = {"G54", "G55", "G56", "G57", "G58", "G59", "G500"}
_TOL = 0.001


def validate_program_name(name: str) -> Optional[str]:
    if not 1 <= len(name) <= 24:
        return "Имя программы: от 1 до 24 символов"
    if _NAME.fullmatch(name):
        return None
    sug = re.sub(r"[^A-Z0-9_]", "_", ascii_comment(name).upper())
    if not sug[:1].isalpha():
        sug = "P" + sug
    return "Имя программы: только латинские A–Z, цифры и _, первая — буква; например %s" % sug[:24]


def check_program_text(text: str) -> List[Issue]:
    out: List[Issue] = []
    comp = False
    after_m30 = has_m30 = False
    g = None
    pos = None  # written (z, x diameter)
    for no, raw in enumerate(text.splitlines(), 1):
        def err(code, msg, level="error"):
            out.append(Issue(level, code, msg, no))
        if len(raw) > 200:
            err("BLOCK_TOO_LONG", "Кадр длиннее 200 символов")
        code = re.sub(r"^N\d+\s*", "", raw.split(";")[0].strip())
        if not code:
            continue
        if re.fullmatch(r"\S+:", code):
            if not _LABEL.fullmatch(code[:-1]):
                err("LABEL", "Метка «%s»: 2–8 символов, буквы/цифры/_, начало — две буквы или _" % code[:-1])
            continue
        if code.startswith("CYCLE"):
            continue
        words = code.split()
        gs = {w for w in words if re.fullmatch(r"G\d+", w)}
        ms = [w for w in words if re.fullmatch(r"M\d+", w)]
        if len(ms) > 5:
            err("TOO_MANY_M", "В кадре больше 5 M-функций")
        addr = [re.match(r"[A-Z]+", w).group(0) for w in words if re.match(r"[A-Z]+", w)]
        dup = sorted({a for a in addr if a not in ("G", "M") and addr.count(a) > 1})
        if dup:
            err("DUP_ADDRESS", "Повтор адреса в кадре: %s" % ", ".join(dup))
        if after_m30:
            if gs & {"G41", "G42"}:
                err("COMP_IN_CONTOUR", "G41/G42 в секции контура недопустимы")
            continue
        axes = {w[0] for w in words if re.fullmatch(r"[XZ]-?[\d.]+", w)}
        motion = gs & {"G0", "G1", "G2", "G3"}
        for m in motion:
            g = m
        val = {w[0]: float(w[1:]) for w in words if re.fullmatch(r"[XZ]-?[\d.]+", w)}
        crw = [float(w[3:]) for w in words if re.fullmatch(r"CR=-?[\d.]+", w)]
        if axes:
            end = (val.get("Z", pos[0] if pos else None), val.get("X", pos[1] if pos else None))
            if g in ("G2", "G3") and crw and pos and None not in end:  # R21: chord of the WRITTEN points <= 2|CR|
                if hypot(end[0] - pos[0], (end[1] - pos[1]) / 2) > 2 * abs(crw[0]) + 1e-9:
                    err("ARC_CR", "Хорда дуги длиннее 2·|CR|: стойка может выдать аварию")
            pos = end if None not in end else None
        if gs & {"G41", "G42"} or (("G40" in gs) and (axes or motion)):
            if not (motion in ({"G0"}, {"G1"}) and axes == {"X", "Z"}):
                err("COMP_NOT_LINEAR", "G40/G41/G42 допустимы только в кадре G0/G1 с обеими осями X и Z")
        if "G40" in gs:
            comp = False
        if gs & {"G41", "G42"}:
            comp = True
        if comp and any(re.fullmatch(r"T\d+", w) for w in words):
            err("T_WITH_COMP", "Смена инструмента при включённой коррекции на радиус")
        if "M30" in ms:
            has_m30 = after_m30 = True
    if not has_m30:
        out.append(Issue("error", "NO_M30", "В программе нет M30"))
    return out


def _poly(profile) -> List[Point]:
    pts = [profile[0].a]
    for e in profile:
        n, ln = max(1, ceil(length(e) / 0.25)), length(e)
        pts += [point_at(e, ln * k / n) for k in range(1, n)] + [e.b]
    return pts


def _seg_dist(p: Point, a: Point, b: Point) -> float:
    dz, dx = b.z - a.z, b.x - a.x
    n2 = dz * dz + dx * dx
    t = 0.0 if n2 == 0 else max(0.0, min(1.0, ((p.z - a.z) * dz + (p.x - a.x) * dx) / n2))
    return hypot(p.z - a.z - t * dz, p.x - a.x - t * dx)


def _deep_inside(p: Point, poly: Sequence[Point]) -> bool:
    """Strictly inside the polygon by more than _TOL (even-odd rule)."""
    inside = False
    n = len(poly)
    for i in range(n):
        a, b = poly[i], poly[(i + 1) % n]
        if (a.x > p.x) != (b.x > p.x) and p.z < a.z + (p.x - a.x) * (b.z - a.z) / (b.x - a.x):
            inside = not inside
    return inside and all(_seg_dist(p, poly[i], poly[(i + 1) % n]) > _TOL for i in range(n))


def check_project(project: Project, previews: List[Preview], moves: Optional[List[Move]] = None,
                  owners: Optional[List[int]] = None) -> List[Issue]:
    """`moves[k]` was written by operation `owners[k]` (-1: the start); without them only move-free checks run."""
    out: List[Issue] = []
    st, blank = project.settings, project.blank
    msg = validate_program_name(project.name)
    if msg:
        out.append(Issue("error", "NAME", msg))
    if st.output.work_offset not in _OFFSETS:
        out.append(Issue("error", "BAD_PARAM", "Смещение %r: допустимы G54–G59 и G500" % st.output.work_offset))
    chg = change_point(st.safe)
    if chg.x < blank.diameter / 2 + st.safe.clear_radial:
        out.append(Issue("error", "CHANGE_POINT", "Точка смены инструмента ниже заготовки с зазором"))
    try:
        profile = resolve(project.contour)
    except ContourError:
        profile = None  # reported as CONTOUR by render_program
    for n, op in enumerate(project.operations, 1):
        def err(code, text, level="error"):
            out.append(Issue(level, code, "Операция %d: %s" % (n, text)))
        side = getattr(op, "side", "outer")
        c = op.cut
        if (c.vc is None) == (c.rpm is None):
            err("BAD_PARAM", "задайте либо Vc, либо обороты (одно из двух)")
        if (c.vc is not None and c.vc <= 0) or (c.rpm is not None and c.rpm <= 0):
            err("BAD_PARAM", "Vc и обороты должны быть больше нуля")
        if c.feed < 0.001:
            err("BAD_PARAM", "подача должна быть не меньше 0.001")
        if getattr(op, "depth", 1) <= 0:
            err("BAD_PARAM", "глубина резания должна быть больше нуля")
        if not op.safe.enabled:
            err("SAFE_OFF", "безопасные перемещения отключены — подвод и отход без защиты", "warning")
        try:
            tool = find_tool(project, op.tool_t, op.tool_d)
            lim = min(st.machine.max_rpm, st.machine.chuck_max_rpm, tool.max_rpm)
            if c.rpm is not None and c.rpm > lim:
                err("RPM", "обороты %d выше предела %d" % (c.rpm, lim))
        except KeyError:
            pass  # NO_TOOL comes from render_program
        if side == "inner" and blank.bore_diameter / 2 - _clear(st.safe, op.safe)[0] <= 0:
            err("NO_BORE", "отверстие меньше безопасного зазора")
        if op.kind == "finishing" and profile and not any(
                o.kind == "roughing" and o.side == side for o in project.operations[:n - 1]):
            xs = [p.x for p in _poly(profile)]
            stock = blank.diameter / 2 - min(xs) if side == "outer" else max(xs) - blank.bore_diameter / 2
            if stock > 1:  # shortcut: radial stock only (the face allowance is not counted)
                err("NO_ROUGHING", "чистовая без предшествующей черновой с той же стороны при припуске %.1f мм "
                    "на сторону (больше 1 мм)" % stock)
    done: Set[Tuple[int, str]] = set()
    for i, op in enumerate(project.operations):  # R23: cycle ops are judged by their contour, not by the preview
        if profile and getattr(op, "output", "") == "cycle" and op.kind != "facing":
            pts = _poly(closed_profile(profile, blank, op.side))
            if any(2 * p.x > st.machine.max_turn_dia + 1e-6 or p.z < -st.machine.max_turn_len - 1e-6 for p in pts):
                done.add((i, "w"))
                out.append(Issue("error", "ENVELOPE", "Операция %d: контур за пределами Ø%g / длины %g"
                                 % (i + 1, st.machine.max_turn_dia, st.machine.max_turn_len)))
    for pv in previews:  # working moves only; shortcut: arc bulge between the end points is not checked
        for mv in pv.path.moves:
            if mv.kind != "rapid" and (2 * mv.end.x > st.machine.max_turn_dia + 1e-6
                                       or mv.end.z < -st.machine.max_turn_len - 1e-6) and (pv.op_index, "w") not in done:
                done.add((pv.op_index, "w"))
                out.append(Issue("error", "ENVELOPE", "Операция %d: рабочий ход за пределами Ø%g / длины %g"
                                 % (pv.op_index + 1, st.machine.max_turn_dia, st.machine.max_turn_len)))
    if moves is None or owners is None:
        return out
    if st.machine.soft_limits is not None:
        x0, x1, z0, z1 = st.machine.soft_limits
        for mv, o in zip(moves, owners):
            if not (x0 - 1e-6 <= 2 * mv.end.x <= x1 + 1e-6 and z0 - 1e-6 <= mv.end.z <= z1 + 1e-6) and (o, "s") not in done:
                done.add((o, "s"))
                out.append(Issue("error", "ENVELOPE", "Движение за программными ограничителями: X%g Z%g"
                                 % (2 * mv.end.x, mv.end.z)))
    if profile:
        polys = {}
        for s in ("outer", "inner"):
            top = max(blank.diameter / 2, max(p.x for p in _poly(profile)))
            far = Point(profile[-1].b.z, 0.0 if s == "outer" else top)
            polys[s] = _poly(profile) + [far, Point(profile[0].a.z, far.x)]
        for k in range(1, len(moves)):
            mv, o = moves[k], owners[k]
            if mv.kind != "rapid" or o < 0 or (o, "r") in done:
                continue
            a = moves[k - 1].end
            poly = polys[getattr(project.operations[o], "side", "outer")]
            steps = max(1, ceil(hypot(mv.end.z - a.z, mv.end.x - a.x) / 0.5))
            if any(_deep_inside(Point(a.z + (mv.end.z - a.z) * i / steps, a.x + (mv.end.x - a.x) * i / steps), poly)
                   for i in range(steps + 1)):
                done.add((o, "r"))
                out.append(Issue("error", "RAPID_IN_PART", "Операция %d: ускоренный ход проходит через готовую деталь" % (o + 1)))
    return out
