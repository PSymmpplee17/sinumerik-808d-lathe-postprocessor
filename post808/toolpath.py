"""Facing and finishing toolpaths. Points are radii (z, x); `OpPath.start` is always in air."""
from __future__ import annotations

from dataclasses import dataclass
from math import ceil, hypot
from typing import List, Optional

from .geometry import (EPS, Element, GeometryError, Line, Point, intersect, right_normal,
                       tangent_end, tangent_start, translate)
from .issues import Issue
from .model import Blank, Facing, Finishing, SafeSettings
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
    x_from = blank.diameter / 2 + cr if op.x_from is None else op.x_from / 2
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


def _blocked(seg: Line, obstacle: List[Element], p: Point) -> bool:
    return any(hypot(q.z - p.z, q.x - p.x) > 1e-6 for e in obstacle for q in intersect(seg, e))


def _lead(path: List[Element], obstacle: List[Element], length: float, first: bool) -> Point:
    """Tangent lead-in (backward) or lead-out (forward); a normal into air if the tangent hits the profile."""
    p = path[0].a if first else path[-1].b
    t = tangent_start(path[0]) if first else tangent_end(path[-1])
    k = -length if first else length
    q = Point(p.z + k * t[0], p.x + k * t[1])
    if not _blocked(Line(p, q), obstacle, p):
        return q
    n = right_normal(t)
    return Point(p.z + length * n[0], p.x + length * n[1])


def _moves(path: List[Element], feed: float, controller: bool, a: Point, b: Point) -> List[Move]:
    out = [Move("line", path[0].a, feed, comp="G42" if controller else None)]
    for e in path:
        out.append(Move("line", e.b, feed) if isinstance(e, Line) else Move("arc", e.b, feed, e.c, e.cw))
    out.append(Move("line", b, feed, comp="G40" if controller else None))
    return out


def finishing_path(profile: List[Element], blank: Blank, tool: Tool, op: Finishing, safe: SafeSettings) -> OpPath:
    side = op.side
    prof = normalize(closed_profile(profile, blank, side), side)
    if op.range is not None:
        prof = prof[op.range[0]:op.range[1] + 1]
    nt = normalize_tool(tool, side)
    prof, changed = reachable_profile(prof, nt, True)
    issues: List[Issue] = []
    if changed:
        issues.append(Issue("warning" if op.allow_undercut else "error", "UNDERCUT",
                            "Профиль имеет поднутрение, недоступное инструменту T%d" % tool.t
                            + ("; обработка по достижимому профилю" if op.allow_undercut else "")))
        if not op.allow_undercut:
            return OpPath(Point(0.0, 0.0), [], side, issues)
    controller = op.comp == "controller"
    try:
        path = prof if controller else p_path(prof, nt)
    except GeometryError as ex:
        return OpPath(Point(0.0, 0.0), [], side,
                      issues + [Issue("error", "GOUGE", "Радиус пластины не позволяет обработать контур: %s" % ex)])
    obstacle = path
    if not controller and op.range is not None:
        try:  # neighbours outside the range still block a tangent lead
            obstacle = p_path(normalize(closed_profile(profile, blank, side), side), nt)
        except GeometryError:
            pass
    elif controller and op.range is not None:
        obstacle = normalize(closed_profile(profile, blank, side), side)
    length = max(safe.lead_len, tool.nose_radius + 0.1)
    a, b = _lead(path, obstacle, length, True), _lead(path, obstacle, length, False)
    seq = _moves(path, op.cut.feed, controller, a, b)
    for _ in range(op.passes - 1):
        xs = max(a.x, b.x)  # shortcut: rapid return over the part at the lead-out height, check on a real machine
        seq += [Move("rapid", Point(b.z, xs)), Move("rapid", Point(a.z, xs)), Move("rapid", a)]
        seq += _moves(path, op.cut.feed, controller, a, b)
    if side == "inner":
        m = lambda q: None if q is None else Point(q.z, -q.x)
        seq = [Move(v.kind, m(v.end), v.feed, m(v.center), (not v.cw) if v.kind == "arc" else v.cw,
                    "G41" if v.comp == "G42" else v.comp) for v in seq]
        a = m(a)
    return OpPath(a, seq, side, issues)
