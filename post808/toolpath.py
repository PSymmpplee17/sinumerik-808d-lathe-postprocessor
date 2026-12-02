"""Facing and finishing toolpaths. Points are radii (z, x); `OpPath.start` is always in air."""
from __future__ import annotations

from dataclasses import dataclass
from math import ceil, hypot
from typing import List, Optional

from .geometry import (EPS, Arc, Element, GeometryError, Line, Point, intersect, length, point_at, right_normal,
                       tangent_end, tangent_start, translate, x_hits)
from .issues import Issue
from .model import Blank, Facing, Finishing, Roughing, SafeSettings
from .offset import denormalize, normalize, normalize_tool, offset_profile, p_path
from .shadow import reachable_profile
from .tools import Tool, edge_offset


@dataclass
class Move:
    kind: str  # rapid | line | arc
    end: Point
    feed: Optional[float] = None
    center: Optional[Point] = None
    cw: bool = False
    comp: Optional[str] = None  # G41|G42|G40 on the engage/disengage block
    pos: bool = False  # positioning move (approach/retract/lead): checked against the part like a rapid


@dataclass
class OpPath:
    start: Point
    moves: List[Move]
    side: str
    issues: List[Issue]


def closed_profile(profile: List[Element], blank: Blank, side: str) -> List[Element]:
    """Append the vertical closing the profile to the blank (outer) or bore (inner) radius."""
    last = profile[-1].b
    if side == "outer":
        r = blank.diameter / 2
        return profile + [Line(last, Point(last.z, r))] if last.x < r - EPS else list(profile)
    r = blank.bore_diameter / 2
    return profile + [Line(last, Point(last.z, r))] if last.x > r + EPS else list(profile)


def facing_path(blank: Blank, tool: Tool, op: Facing, safe: SafeSettings) -> OpPath:
    cr = safe.clear_radial if op.safe.clear_radial is None else op.safe.clear_radial
    ca = safe.clear_axial if op.safe.clear_axial is None else op.safe.clear_axial
    clear = blank.diameter / 2 + max(cr, tool.nose_radius + 0.5)  # S.x of the return rapids: nose circle >= 0.5 above the blank
    x_from = clear if op.x_from is None else op.x_from / 2
    if x_from < clear - EPS:
        return _fail("outer", [], "BAD_PARAM", "Торцовка: начальный диаметр слишком мал, вернувшийся резец заденет заготовку "
                     "(нужно не меньше Ø%.3f)" % (2 * clear))
    if op.x_to is not None:
        x_to = op.x_to / 2
    else:
        x_to = blank.bore_diameter / 2 - cr if blank.bore_diameter > 0 else 0.0
    n = max(1, ceil((blank.face_allowance - op.z_final) / op.depth - 1e-9))
    dz, dx = edge_offset(tool.edge_pos, tool.nose_radius)
    moves: List[Move] = []
    start: Optional[Point] = None
    for i in range(1, n + 1):
        z = blank.face_allowance - (blank.face_allowance - op.z_final) * i / n
        cut = offset_profile([Line(Point(z, x_from), Point(z, x_to))], tool.nose_radius, left=True)[0]
        a, b = translate(cut, dz, dx).a, translate(cut, dz, dx).b
        if start is None:
            start = a
        else:
            moves.append(Move("rapid", a))
        moves += [Move("line", b, op.cut.feed), Move("rapid", Point(b.z + ca, b.x)),
                  Move("rapid", Point(b.z + ca, a.x))]
    return OpPath(start, moves, "outer", [])


def _blocked(seg: Line, obstacle: List[Element], p: Point, tol: float = 1e-6) -> bool:
    return any(hypot(q.z - p.z, q.x - p.x) > tol for e in obstacle for q in intersect(seg, e))


def _tops(e: Element, z: float) -> List[float]:
    """x of element e at the given z (constant-z lines are walls and give none)."""
    if isinstance(e, Line):
        dz = e.b.z - e.a.z
        t = (z - e.a.z) / dz if abs(dz) > EPS else -1.0
        return [e.a.x + t * (e.b.x - e.a.x)] if -1e-9 <= t <= 1 + 1e-9 else []
    far = 1e6
    return [q.x for q in intersect(Line(Point(z, -far), Point(z, far)), e)]


def _in_material(q: Point, obstacle: List[Element], end: Optional[Point] = None) -> bool:
    """True if q lies strictly below the profile at its z (points on a constant-z wall are surface).
    `end` = (z, x) of the closed profile's last point: beyond it (z lower) the bar is material up to that x."""
    if end is not None and q.z < end.z - 1e-6 and q.x < end.x - 1e-6:
        return True
    tops = [h for e in obstacle for h in _tops(e, q.z)]
    on_wall = any(isinstance(e, Line) and abs(e.b.z - e.a.z) < EPS and abs(e.a.z - q.z) < 1e-6
                  and min(e.a.x, e.b.x) - 1e-6 <= q.x <= max(e.a.x, e.b.x) + 1e-6 for e in obstacle)
    return bool(tops) and q.x < max(tops) - 1e-6 and not on_wall


def _lead(path: List[Element], obstacle: List[Element], length: float, first: bool, end: Optional[Point] = None,
          tol: float = 1e-6) -> Optional[Point]:
    """Tangent lead-in (backward) or lead-out (forward); a normal into air if the tangent hits or enters material."""
    p = path[0].a if first else path[-1].b
    t = tangent_start(path[0]) if first else tangent_end(path[-1])
    k = -length if first else length
    for d, kk in ((t, k), (right_normal(t), length)):
        q = Point(p.z + kk * d[0], p.x + kk * d[1])
        seg = Line(p, q)
        pts = [Point(p.z + (q.z - p.z) * i / 8, p.x + (q.x - p.x) * i / 8) for i in range(1, 9)]
        if not _blocked(seg, obstacle, p, tol) and not any(
                _in_material(u, obstacle, end) for u in pts if hypot(u.z - p.z, u.x - p.x) > tol):
            return q
    return None


def _moves(path: List[Element], feed: float, controller: bool, a: Point, b: Point) -> List[Move]:
    out = [Move("line", path[0].a, feed, comp="G42" if controller else None, pos=True)]
    for e in path:
        out.append(Move("line", e.b, feed) if isinstance(e, Line) else Move("arc", e.b, feed, e.c, e.cw))
    out.append(Move("line", b, feed, comp="G40" if controller else None, pos=True))
    return out


def _range_slice(fullp: List[Element], full: List[Element], nt: Tool, i: int, j: int) -> List[Element]:
    """Elements of the full P-path generated by profile elements i..j (corner arcs only between them)."""
    dz, dx = edge_offset(nt.edge_pos, nt.nose_radius)
    out: List[Element] = []
    ptr = 0
    for k in range(len(full)):
        el = fullp[ptr]
        ptr += 1
        join = None
        if k < len(full) - 1 and ptr < len(fullp) and isinstance(fullp[ptr], Arc) \
                and hypot(fullp[ptr].c.z - full[k].b.z - dz, fullp[ptr].c.x - full[k].b.x - dx) < 1e-6:
            join = fullp[ptr]
            ptr += 1
        if i <= k <= j:
            out.append(el)
            if join is not None and k < j:
                out.append(join)
    return out


def _fail(side: str, issues: List[Issue], code: str, msg: str) -> OpPath:
    return OpPath(Point(0.0, 0.0), [], side, issues + [Issue("error", code, msg)])


def finishing_path(profile: List[Element], blank: Blank, tool: Tool, op: Finishing, safe: SafeSettings) -> OpPath:
    side = op.side
    if not profile:
        return _fail(side, [], "BAD_PARAM", "Контур пуст: нечего обрабатывать")
    full = normalize(closed_profile(profile, blank, side), side)
    prof = full
    if op.range is not None:
        i, j = op.range
        if not 0 <= i <= j < len(full):
            return _fail(side, [], "BAD_PARAM", "Диапазон элементов %s вне контура (элементов: %d)" % (list(op.range), len(full)))
        if op.comp == "controller":  # R28: nose positions at G41/G42 engage/disengage are unchecked, stage 2
            return _fail(side, [], "BAD_PARAM", "чистовая по участку контура с коррекцией в стойке пока не поддерживается — "
                         "выберите пересчёт (comp: computed)")
        prof = full[i:j + 1]
    nt = normalize_tool(tool, side)
    prof, changed = reachable_profile(prof, nt, True)
    issues: List[Issue] = []
    if changed:
        issues.append(Issue("warning" if op.allow_undercut else "error", "UNDERCUT",
                            "Профиль имеет поднутрение, недоступное инструменту T%d" % tool.t
                            + ("; обработка по достижимому профилю" if op.allow_undercut else "")))
        if not op.allow_undercut:
            return OpPath(Point(0.0, 0.0), [], side, issues)
        if op.range is not None:  # shortcut: range indices cannot map onto a reshaped reachable profile, stage 3
            return _fail(side, [], "BAD_PARAM", "Участок контура вместе с «допускаю недорез» пока не поддерживается: "
                         "уберите участок или выберите другой резец")
    controller = op.comp == "controller"
    # P-path check runs in both modes (the controller would alarm at the machine); with a range, the range
    # plus one neighbour each side, so the joins at the range ends are exact.
    lo, hi = (0, len(full)) if op.range is None else (max(op.range[0] - 1, 0), min(op.range[1] + 2, len(full)))
    ext = prof if op.range is None else full[lo:hi]
    try:
        ext_p = p_path(ext, nt)
    except GeometryError as ex:
        return _fail(side, issues, "GOUGE", "Радиус пластины не позволяет обработать контур: %s" % ex)
    if op.range is None:
        path, obstacle = (prof if controller else ext_p), (prof if controller else ext_p)
    else:
        path = prof if controller else _range_slice(ext_p, ext, nt, op.range[0] - lo, op.range[1] - lo)
        obstacle = full if controller else ext_p
    length = max(safe.lead_len, tool.nose_radius + 0.1)
    a, b = _lead(path, obstacle, length, True, full[-1].b), _lead(path, obstacle, length, False, full[-1].b)
    if a is None or b is None:
        return _fail(side, issues, "LEAD", "Не удаётся построить безопасный подвод или отвод к контуру")
    seq = _moves(path, op.cut.feed, controller, a, b)
    if op.passes > 1:
        cr = safe.clear_radial if op.safe.clear_radial is None else op.safe.clear_radial
        xs = max([a.x, b.x] + [q.x for e in obstacle for q in (e.a, e.b)])
        if side == "outer":
            xs = max(xs, blank.diameter / 2 + cr)
        up = [Line(a, Point(a.z, xs)), Line(b, Point(b.z, xs))]
        if _blocked(up[0], obstacle, a) or _blocked(up[1], obstacle, b):
            return _fail(side, issues, "LEAD", "Не удаётся построить безопасный возврат для повторного прохода")
        for _ in range(op.passes - 1):
            seq += [Move("rapid", Point(b.z, xs)), Move("rapid", Point(a.z, xs)), Move("rapid", a)]
            seq += _moves(path, op.cut.feed, controller, a, b)
    if side == "inner":
        m = lambda q: None if q is None else Point(q.z, -q.x)
        seq = [Move(v.kind, m(v.end), v.feed, m(v.center), (not v.cw) if v.kind == "arc" else v.cw,
                    "G41" if v.comp == "G42" else v.comp, v.pos) for v in seq]
        a = m(a)
    return OpPath(a, seq, side, issues)


def _first_over(path: List[Element], level: float, z_start: float) -> Optional[float]:
    """First z, going from z_start toward the chuck, where the upper envelope of the path exceeds level + EPS."""
    lim = level + EPS
    zs = {z_start}
    for e in path:
        zs.update((e.a.z, e.b.z))
        zs.update(x_hits(e, lim))

    def over(z: float) -> bool:
        walls = [q.x for e in path if isinstance(e, Line) and abs(e.a.z - e.b.z) < EPS and abs(e.a.z - z) < 1e-6
                 for q in (e.a, e.b)]
        return any(h > lim for h in walls + [h for e in path for h in _tops(e, z)])

    cs = sorted((z for z in zs if z <= z_start + EPS), reverse=True)
    for i, c in enumerate(cs):
        if over(c) or (i + 1 < len(cs) and over((c + cs[i + 1]) / 2)):
            return c
    return None


def roughing_path(profile: List[Element], blank: Blank, tool: Tool, op: Roughing, safe: SafeSettings) -> OpPath:
    side = op.side
    if op.depth <= 0 or op.retract <= 0:
        return _fail(side, [], "BAD_PARAM", "Глубина резания и отвод должны быть больше 0")
    if not profile:
        return _fail(side, [], "BAD_PARAM", "Контур пуст: нечего обрабатывать")
    if side == "inner" and blank.bore_diameter <= 0:
        return _fail(side, [], "NO_BORE", "Для чернового растачивания задайте диаметр отверстия в заготовке")
    nt = normalize_tool(tool, side)
    reach, changed = reachable_profile(normalize(closed_profile(profile, blank, side), side), nt, False)
    issues: List[Issue] = []
    if changed:
        issues.append(Issue("warning", "POCKET_LEFT", "Карманы контура остаются необработанными в развёрнутой черновой"))
    b = reach
    try:
        if op.allow_contour > 0:
            b = offset_profile(reach, op.allow_contour, left=False)
        b = [translate(e, op.allow_z, op.allow_x) for e in b]
        path = p_path(b, nt)
    except GeometryError as ex:
        issues.append(Issue("error", "GOUGE", "Радиус пластины не позволяет обойти контур: %s" % ex))
        path = b
    cr = safe.clear_radial if op.safe.clear_radial is None else op.safe.clear_radial
    ca = safe.clear_axial if op.safe.clear_axial is None else op.safe.clear_axial
    x_top = blank.diameter / 2 if side == "outer" else -blank.bore_diameter / 2
    z_start = blank.face_allowance + ca
    first = path[0].a
    f = b[0]
    face = len(b) > 1 and isinstance(f, Line) and abs(f.b.z - f.a.z) < EPS and f.b.x > f.a.x
    floor_src = _range_slice(path, b, nt, 1, len(b) - 1) if face and path is not b else path  # R17: skip leading face and its join arc
    pts = [q for e in floor_src for q in [e.a, e.b] + [point_at(e, length(e) * k / 16) for k in range(1, 16)]
           if q.z <= first.z - 0.001]
    x_floor = min((q.x for q in pts), default=x_top)
    if x_top - x_floor <= EPS:
        return OpPath(Point(0.0, 0.0), [], side, issues + [Issue("warning", "NOTHING_TO_CUT", "Нет припуска для черновой обработки")])
    n = ceil((x_top - x_floor) / op.depth - 1e-9)
    d = (x_top - x_floor) / n
    v = min(op.retract, d)
    feed = op.cut.feed
    seq: List[Move] = []
    for i in range(1, n + 1):
        lvl = x_top - d * i
        zc = _first_over(path, lvl, z_start)
        if zc is None or zc >= z_start - EPS:
            continue
        seq += [Move("rapid", Point(z_start, lvl)), Move("line", Point(zc, lvl), feed),
                Move("line", Point(min(zc + v, z_start), lvl + v), feed), Move("rapid", Point(z_start, lvl + v))]
    seq += [Move("rapid", Point(z_start, first.x)), Move("line", first, feed)]
    for e in path:
        seq.append(Move("line", e.b, feed) if isinstance(e, Line) else Move("arc", e.b, feed, e.c, e.cw))
    start = Point(z_start, x_top + cr)
    if side == "inner":
        m = lambda q: None if q is None else Point(q.z, -q.x)
        seq = [Move(u.kind, m(u.end), u.feed, m(u.center), (not u.cw) if u.kind == "arc" else u.cw) for u in seq]
        start = m(start)
    return OpPath(start, seq, side, issues)
