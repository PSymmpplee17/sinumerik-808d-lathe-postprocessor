"""Exact 2D geometry. Plane: Z right, X up (X is a radius). Arc.cw=True is G2 in this view."""
from __future__ import annotations

from dataclasses import dataclass
from math import atan2, cos, hypot, pi, sin, sqrt
from typing import List, NamedTuple, Tuple, Union

EPS = 1e-6
TAU = 2 * pi


class GeometryError(ValueError):
    pass


class Point(NamedTuple):
    z: float
    x: float


@dataclass(frozen=True)
class Line:
    a: Point
    b: Point


@dataclass(frozen=True)
class Arc:
    a: Point
    b: Point
    c: Point
    cw: bool


Element = Union[Line, Arc]


def _ang(c: Point, p: Point) -> float:
    return atan2(p.x - c.x, p.z - c.z)


def radius(arc: Arc) -> float:
    return hypot(arc.a.z - arc.c.z, arc.a.x - arc.c.x)


def _offset(arc: Arc, ang: float) -> float:
    """Angle travelled from arc.a to `ang` in the arc's direction, in [0, 2pi)."""
    d = (_ang(arc.c, arc.a) - ang) if arc.cw else (ang - _ang(arc.c, arc.a))
    return d % TAU


def sweep(arc: Arc) -> float:
    s = _offset(arc, _ang(arc.c, arc.b))
    if s < EPS / max(radius(arc), EPS) or TAU - s < EPS / max(radius(arc), EPS):
        raise GeometryError("Дуга вырождена: начало совпадает с концом")
    return s


def length(e: Element) -> float:
    if isinstance(e, Line):
        return hypot(e.b.z - e.a.z, e.b.x - e.a.x)
    return radius(e) * sweep(e)


def _on_arc(arc: Arc, p: Point) -> bool:
    off = _offset(arc, _ang(arc.c, p))
    tol = EPS / radius(arc)
    return off <= sweep(arc) + tol or off >= TAU - tol


def tangent_start(e: Element) -> Tuple[float, float]:
    return _tangent(e, e.a)


def tangent_end(e: Element) -> Tuple[float, float]:
    return _tangent(e, e.b)


def _tangent(e: Element, p: Point) -> Tuple[float, float]:
    if isinstance(e, Line):
        n = length(e)
        if n < EPS:
            raise GeometryError("Нулевой отрезок")
        return ((e.b.z - e.a.z) / n, (e.b.x - e.a.x) / n)
    r = radius(e)
    vz, vx = (p.z - e.c.z) / r, (p.x - e.c.x) / r
    return (vx, -vz) if e.cw else (-vx, vz)


def right_normal(t: Tuple[float, float]) -> Tuple[float, float]:
    return (t[1], -t[0])


def arc_from_radius(a: Point, b: Point, r: float, cw: bool, large: bool = False) -> Arc:
    d = hypot(b.z - a.z, b.x - a.x)
    if d < EPS:
        raise GeometryError("Начало и конец дуги совпадают")
    if d > 2 * r + EPS:
        raise GeometryError("Хорда длиннее диаметра дуги")
    h = sqrt(max(r * r - d * d / 4, 0.0))
    uz, ux = (b.z - a.z) / d, (b.x - a.x) / d
    side = 1 if (not cw) != large else -1  # +1: centre on the left of a->b
    return Arc(a, b, Point((a.z + b.z) / 2 - side * h * ux, (a.x + b.x) / 2 + side * h * uz), cw)


def _line_circle(l: Line, c: Point, r: float) -> List[Point]:
    dz, dx = l.b.z - l.a.z, l.b.x - l.a.x
    n = hypot(dz, dx)
    fz, fx = l.a.z - c.z, l.a.x - c.x
    dist = abs(fz * dx - fx * dz) / n  # centre-to-line distance
    if dist > r + EPS:
        return []
    t0 = -(fz * dz + fx * dx) / (n * n)  # foot of the perpendicular
    if abs(dist - r) <= EPS:
        ts = [t0]
    else:
        h = sqrt(max(r * r - dist * dist, 0.0)) / n
        ts = [t0 - h, t0 + h]
    return [Point(l.a.z + t * dz, l.a.x + t * dx) for t in ts if -EPS / n <= t <= 1 + EPS / n]


def _circles(c1: Point, r1: float, c2: Point, r2: float) -> List[Point]:
    d = hypot(c2.z - c1.z, c2.x - c1.x)
    if d < EPS or d > r1 + r2 + EPS or d < abs(r1 - r2) - EPS:
        return []
    a = (r1 * r1 - r2 * r2 + d * d) / (2 * d)
    h = sqrt(max(r1 * r1 - a * a, 0.0))
    uz, ux = (c2.z - c1.z) / d, (c2.x - c1.x) / d
    mz, mx = c1.z + a * uz, c1.x + a * ux
    pts = [Point(mz - h * ux, mx + h * uz)]
    if h > EPS:
        pts.append(Point(mz + h * ux, mx - h * uz))
    return pts


def intersect(e1: Element, e2: Element) -> List[Point]:
    if isinstance(e1, Arc) and isinstance(e2, Line):
        e1, e2 = e2, e1
    if isinstance(e1, Line) and isinstance(e2, Line):
        dz1, dx1 = e1.b.z - e1.a.z, e1.b.x - e1.a.x
        dz2, dx2 = e2.b.z - e2.a.z, e2.b.x - e2.a.x
        den = dz1 * dx2 - dx1 * dz2
        if abs(den) < 1e-12:
            return []
        wz, wx = e2.a.z - e1.a.z, e2.a.x - e1.a.x
        t = (wz * dx2 - wx * dz2) / den
        u = (wz * dx1 - wx * dz1) / den
        n1, n2 = hypot(dz1, dx1), hypot(dz2, dx2)
        if -EPS / n1 <= t <= 1 + EPS / n1 and -EPS / n2 <= u <= 1 + EPS / n2:
            return [Point(e1.a.z + t * dz1, e1.a.x + t * dx1)]
        return []
    if isinstance(e1, Line):
        return [p for p in _line_circle(e1, e2.c, radius(e2)) if _on_arc(e2, p)]
    pts = _circles(e1.c, radius(e1), e2.c, radius(e2))
    return [p for p in pts if _on_arc(e1, p) and _on_arc(e2, p)]


def x_hits(e: Element, x: float) -> List[float]:
    if isinstance(e, Line):
        dx = e.b.x - e.a.x
        if abs(dx) < EPS:
            return []
        t = (x - e.a.x) / dx
        n = length(e)
        return [e.a.z + t * (e.b.z - e.a.z)] if -EPS / n <= t <= 1 + EPS / n else []
    far = radius(e) * 2 + abs(e.c.z) + abs(e.a.z) + abs(e.b.z) + 1
    pts = intersect(Line(Point(-far, x), Point(far, x)), e)
    return [p.z for p in sorted(pts, key=lambda p: _offset(e, _ang(e.c, p)))]


def reverse(e: Element) -> Element:
    return Line(e.b, e.a) if isinstance(e, Line) else Arc(e.b, e.a, e.c, not e.cw)


def mirror_x(e: Element) -> Element:
    m = lambda p: Point(p.z, -p.x)
    return Line(m(e.a), m(e.b)) if isinstance(e, Line) else Arc(m(e.a), m(e.b), m(e.c), not e.cw)


def translate(e: Element, dz: float, dx: float) -> Element:
    m = lambda p: Point(p.z + dz, p.x + dx)
    return Line(m(e.a), m(e.b)) if isinstance(e, Line) else Arc(m(e.a), m(e.b), m(e.c), e.cw)


def point_at(e: Element, s: float) -> Point:
    if isinstance(e, Line):
        t = s / length(e)
        return Point(e.a.z + t * (e.b.z - e.a.z), e.a.x + t * (e.b.x - e.a.x))
    r = radius(e)
    th = _ang(e.c, e.a) + (-1 if e.cw else 1) * s / r
    return Point(e.c.z + r * cos(th), e.c.x + r * sin(th))
