"""Last gate before the file is written: text checks of the finished program and checks of the project."""
from __future__ import annotations

import re
from math import ceil, hypot
from typing import List, Optional, Sequence, Set, Tuple

from .contour import ContourError, resolve
from .geometry import EPS, Line, Point, length, point_at, radius
from .issues import Issue
from .model import Facing, Project, find_tool
from .post_siemens import Preview, ascii_comment
from .safe_moves import change_point, _clear
from .toolpath import Move, closed_profile
from .tools import EDGE_OFFSETS, edge_offset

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
        if after_m30:  # contour sections: only the arc chord (R21) is checked, as in the main program
            if gs & {"G41", "G42"}:
                err("COMP_IN_CONTOUR", "G41/G42 в секции контура недопустимы")
            continue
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
        # arcs: sagitta <= 0.0004 mm so a concave fillet is not over-stated by the chords
        ln = length(e)
        n = max(1, ceil(ln / (0.25 if isinstance(e, Line) else min(0.25, (0.0032 * radius(e)) ** 0.5))))
        pts += [point_at(e, ln * k / n) for k in range(1, n)] + [e.b]
    return pts


def _seg_dist(p: Point, a: Point, b: Point) -> float:
    dz, dx = b.z - a.z, b.x - a.x
    n2 = dz * dz + dx * dx
    t = 0.0 if n2 == 0 else max(0.0, min(1.0, ((p.z - a.z) * dz + (p.x - a.x) * dx) / n2))
    return hypot(p.z - a.z - t * dz, p.x - a.x - t * dx)


def _keepout(sc: Point, r: float, poly: Sequence[Point], stock, end_z: float) -> float:
    """Depth by which the nose circle (centre sc, radius r) enters the part polygon or the stock beyond end_z."""
    lo, hi = stock
    dz, dx = sc.z - end_z, max(lo - sc.x, sc.x - hi)
    sd = max(dz, dx) if dz < 0 and dx < 0 else hypot(max(dz, 0.0), max(dx, 0.0))
    depth = r - sd
    zs, xs = [p.z for p in poly], [p.x for p in poly]
    if min(zs) - r <= sc.z <= max(zs) + r and min(xs) - r <= sc.x <= max(xs) + r:
        d = min(_seg_dist(sc, poly[i], poly[(i + 1) % len(poly)]) for i in range(len(poly)))
        inside = False
        for i in range(len(poly)):
            a, b = poly[i], poly[(i + 1) % len(poly)]
            if (a.x > sc.x) != (b.x > sc.x) and sc.z < a.z + (sc.x - a.x) * (b.z - a.z) / (b.x - a.x):
                inside = not inside
        depth = max(depth, r + d if inside else r - d)
    return depth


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
    if chg.z <= blank.face_allowance + st.safe.clear_axial:
        out.append(Issue("error", "CHANGE_POINT", "Точка смены инструмента по Z должна быть дальше торца заготовки с зазором"))
    if blank.diameter <= 0 or blank.length <= 0:
        out.append(Issue("error", "BAD_PARAM", "Диаметр и длина заготовки должны быть больше нуля"))
    seen: Set[Tuple[int, int]] = set()
    for t in project.tools:
        if (t.t, t.d) in seen:
            out.append(Issue("error", "DUP_TOOL", "Инструмент T%d D%d задан в библиотеке дважды" % (t.t, t.d)))
        seen.add((t.t, t.d))
    try:
        profile = resolve(project.contour)
    except ContourError:
        profile = None  # reported as CONTOUR by render_program
    for t in project.tools:
        if t.edge_pos not in EDGE_OFFSETS:
            out.append(Issue("error", "BAD_PARAM", "Инструмент T%d D%d: код положения кромки %s вне 1–9" % (t.t, t.d, t.edge_pos)))
    if profile:
        pts = _poly(profile)
        if max(p.x for p in pts) > blank.diameter / 2 + EPS:
            out.append(Issue("error", "BLANK_TOO_SMALL", "Заготовка меньше детали: наибольший диаметр контура Ø%g, заготовка Ø%g"
                             % (2 * max(p.x for p in pts), blank.diameter)))
        if any(getattr(o, "side", "outer") == "inner" for o in project.operations) and                 blank.bore_diameter / 2 >= max(p.x for p in pts) - EPS:
            out.append(Issue("error", "BORE_TOO_BIG", "Отверстие в заготовке не меньше внутреннего контура: нечего растачивать"))
        if min(p.z for p in pts) < -(blank.length - blank.face_allowance - 1):
            out.append(Issue("error", "BLANK_TOO_SHORT", "Заготовка короче детали: деталь плюс 1 мм должна поместиться "
                             "в длину заготовки за вычетом припуска на торец"))
    for n, op in enumerate(project.operations, 1):
        def err(code, text, level="error"):
            out.append(Issue(level, code, "Операция %d: %s" % (n, text)))
        side = getattr(op, "side", "outer")
        if op.kind == "facing" and profile and op.z_final < max(p.z for p in _poly(profile)) - EPS:
            err("FACE_INTO_PART", "торцовка до Z%g заходит в готовую деталь" % op.z_final)
        if side == "outer" and op.kind in ("roughing", "finishing") and blank.face_allowance > 0.5 and not any(
                o.kind == "facing" for o in project.operations[:n - 1]):
            err("NO_FACING", "добавьте торцовку перед черновой или уменьшите припуск на торец (больше 0.5 мм)")
        try:
            ep = find_tool(project, op.tool_t, op.tool_d).edge_pos
            if ep in EDGE_OFFSETS and ep != (2 if side == "inner" else 3):
                err("BAD_PARAM", "в версии 1 поддерживаются коды кромки 3 (наружный) и 2 (расточной)")
        except KeyError:
            pass
        c = op.cut
        if (c.vc is None) == (c.rpm is None):
            err("BAD_PARAM", "задайте либо Vc, либо обороты (одно из двух)")
        if (c.vc is not None and c.vc <= 0) or (c.rpm is not None and c.rpm <= 0):
            err("BAD_PARAM", "Vc и обороты должны быть больше нуля")
        if c.feed < 0.001:
            err("BAD_PARAM", "подача должна быть не меньше 0.001")
        if getattr(op, "depth", 1) <= 0:
            err("BAD_PARAM", "глубина резания должна быть больше нуля")
        if op.kind == "roughing" and op.retract <= 0:
            err("BAD_PARAM", "отвод (retract) должен быть больше нуля")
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
        end_z = profile[-1].b.z
        top = max(blank.diameter / 2, max(p.x for p in _poly(profile)))
        poly = _poly(profile)
        parts = {"outer": poly + [Point(end_z, 0.0), Point(profile[0].a.z, 0.0)],
                 "inner": poly + [Point(end_z, top), Point(profile[0].a.z, top)]}
        # bar stock beyond the profile end: (x_lo, x_hi) radii, z < end_z
        stock = {"outer": (-1e9, blank.diameter / 2), "inner": (blank.bore_diameter / 2, 1e9)}
        for k in range(1, len(moves)):
            mv, o = moves[k], owners[k]
            if not (mv.kind == "rapid" or mv.pos) or o < 0 or (o, "r") in done:
                continue
            op = project.operations[o]
            side = getattr(op, "side", "outer")
            try:
                tool = find_tool(project, op.tool_t, op.tool_d)
                dz, dx = edge_offset(tool.edge_pos, tool.nose_radius)
            except KeyError:
                continue  # NO_TOOL / BAD_PARAM are reported elsewhere
            r, a = tool.nose_radius, moves[k - 1].end
            n = max(1, ceil(hypot(mv.end.z - a.z, mv.end.x - a.x) / 0.5))
            # a comp block ends on the profile: the controller shifts the nose, only a G40 end point is a real position
            idx = [n] if mv.comp == "G40" else [] if mv.comp else range(n + 1)
            for i in idx:
                sc = Point(a.z + (mv.end.z - a.z) * i / n - dz, a.x + (mv.end.x - a.x) * i / n - dx)  # nose centre S = P - offset
                if _keepout(sc, r, parts[side], stock[side], end_z) > _TOL:
                    done.add((o, "r"))
                    out.append(Issue("error", "RAPID_IN_PART", "Операция %d: подвод/отвод/быстрый ход проходит через готовую "
                                     "деталь или заготовку за концом контура (с учётом радиуса пластины)" % (o + 1)))
                    break
    return out
