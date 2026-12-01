"""Profile offset (equidistant) and the path of the tool-tip point P."""
from __future__ import annotations

from math import hypot
from typing import List

from .geometry import (EPS, Arc, Element, GeometryError, Line, Point, intersect, mirror_x,
                       radius, right_normal, sweep, tangent_end, tangent_start, translate)
from .tools import Tool, edge_offset, normalize_tool  # noqa: F401  (normalize_tool re-exported)


def normalize(profile: List[Element], side: str) -> List[Element]:
    return [mirror_x(e) for e in profile] if side == "inner" else list(profile)


denormalize = normalize  # mirroring is its own inverse


def _shift(e: Element, dist: float, left: bool) -> Element:
    if isinstance(e, Line):
        nz, nx = right_normal(tangent_start(e))
        k = -dist if left else dist
        return translate(e, nz * k, nx * k)
    r = radius(e)
    r2 = r - dist if e.cw != left else r + dist  # centre on the offset side -> shrinks
    if r2 <= EPS:
        raise GeometryError("радиус пластины больше вогнутого радиуса контура")
    f = r2 / r
    sc = lambda p: Point(e.c.z + (p.z - e.c.z) * f, e.c.x + (p.x - e.c.x) * f)
    return Arc(sc(e.a), sc(e.b), e.c, e.cw)


def _cut(e: Element, a: Point, b: Point) -> Element:
    return Line(a, b) if isinstance(e, Line) else Arc(a, b, e.c, e.cw)


def offset_profile(profile: List[Element], dist: float, left: bool) -> List[Element]:
    offs = [_shift(e, dist, left) for e in profile]
    starts = [e.a for e in offs]
    ends = [e.b for e in offs]
    joins = {}  # index of the left element -> arc inserted after it
    for i in range(len(profile) - 1):
        p1, p2 = ends[i], starts[i + 1]
        if hypot(p1.z - p2.z, p1.x - p2.x) <= EPS:
            continue
        t1, t2 = tangent_end(profile[i]), tangent_start(profile[i + 1])
        turn = t1[0] * t2[1] - t1[1] * t2[0]  # >0: left turn
        if (turn > 0) != left:  # offset side is outside the turn: gap
            joins[i] = Arc(p1, p2, profile[i].b, cw=left)
        else:  # overlap: trim both at the intersection
            hits = intersect(offs[i], offs[i + 1])
            if not hits:
                raise GeometryError("эквидистанта не стыкуется на вогнутом углу")
            q = min(hits, key=lambda p: hypot(p.z - p1.z, p.x - p1.x))
            ends[i], starts[i + 1] = q, q
    out: List[Element] = []
    for i, e in enumerate(offs):
        cut = _cut(e, starts[i], ends[i])
        if isinstance(e, Line):
            t = tangent_start(profile[i])
            inverted = (ends[i].z - starts[i].z) * t[0] + (ends[i].x - starts[i].x) * t[1] <= EPS
        else:  # a reversed trim wraps to a sweep larger than the original arc
            inverted = sweep(cut) > sweep(e) + EPS / radius(e)
        if inverted:
            raise GeometryError("пластина не помещается: элемент контура короче радиуса")
        out.append(cut)
        if i in joins:
            out.append(joins[i])
    for i in range(len(out)):
        for j in range(i + 2, len(out)):
            if intersect(out[i], out[j]):
                raise GeometryError("эквидистанта самопересекается")
    return out


def p_path(profile: List[Element], tool: Tool) -> List[Element]:
    r = tool.nose_radius
    dz, dx = edge_offset(tool.edge_pos, r)
    return [translate(e, dz, dx) for e in offset_profile(profile, r, left=False)]
