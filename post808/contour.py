"""Contour editor model: absolute/incremental element input -> exact profile (X in radii)."""
from __future__ import annotations

from dataclasses import dataclass, field
from math import atan2, cos, degrees, hypot, isfinite, radians, sin, tan
from typing import Dict, List, Optional, Tuple, Union

from post808.geometry import (EPS, Arc, Element, GeometryError, Line, Point, arc_from_radius, length,
                              radius, right_normal, sweep)


@dataclass
class Coord:
    value: float
    inc: bool = False


@dataclass
class Transition:
    kind: str = "none"  # none | chamfer | round
    size: float = 0.0  # chamfer: leg (like CHR); round: radius


@dataclass
class LineEl:
    z: Optional[Coord] = None
    x: Optional[Coord] = None
    angle: Optional[float] = None  # Siemens ANG: from +Z, counter-clockwise positive
    length: Optional[float] = None
    after: Transition = field(default_factory=Transition)


@dataclass
class ArcEl:
    cw: bool
    z: Optional[Coord] = None
    x: Optional[Coord] = None
    radius: Optional[float] = None
    cz: Optional[Coord] = None
    cx: Optional[Coord] = None
    large: bool = False
    after: Transition = field(default_factory=Transition)


@dataclass
class Contour:
    start_z: float
    start_x: float
    elements: List[Union[LineEl, ArcEl]]
    x_mode: str = "diameter"


class ContourError(ValueError):
    def __init__(self, index: int, message: str):
        super().__init__("Элемент %d: %s" % (index + 1, message))
        self.index = index
        self.message = message


ANGLE_TOL = 0.01  # degrees
CENTER_TOL = 0.005  # mm


def _val(c: Optional[Coord], base: float, k: float, i: int) -> float:
    if c is None:
        return base
    if not isfinite(c.value):
        raise ContourError(i, "Недопустимое число")
    return base + c.value * k if c.inc else c.value * k


def _line_end(el: LineEl, cur: Point, k: float, i: int) -> Point:
    has_axis = el.z is not None or el.x is not None
    for v in (el.angle, el.length):
        if v is not None and not isfinite(v):
            raise ContourError(i, "Недопустимое число")
    if el.angle is None:
        if el.length is not None:
            raise ContourError(i, "Длина задаётся только вместе с углом")
        if not has_axis:
            raise ContourError(i, "Не хватает данных: задайте Z или X")
        return Point(_val(el.z, cur.z, 1.0, i), _val(el.x, cur.x, k, i))
    a = radians(el.angle)
    dz, dx = (0.0 if abs(v) < 1e-12 else v for v in (cos(a), sin(a)))
    if el.length is not None:
        if has_axis:
            raise ContourError(i, "Слишком много данных: длина и координаты вместе")
        if el.length <= 0:
            raise ContourError(i, "Длина должна быть больше нуля")
        return Point(cur.z + el.length * dz, cur.x + el.length * dx)
    if el.z is not None and el.x is not None:
        end = Point(_val(el.z, cur.z, 1.0, i), _val(el.x, cur.x, k, i))
        if hypot(end.z - cur.z, end.x - cur.x) >= EPS:
            diff = (degrees(atan2(end.x - cur.x, end.z - cur.z)) - el.angle + 180) % 360 - 180
            if abs(diff) > ANGLE_TOL:
                raise ContourError(i, "Угол не согласуется с координатами конца")
        return end
    if el.z is not None:
        z = _val(el.z, cur.z, 1.0, i)
        t = (z - cur.z) / dz if dz else None
        return Point(z, cur.x + t * dx) if t is not None and t >= 0 else _bad_ray(i)
    if el.x is not None:
        x = _val(el.x, cur.x, k, i)
        t = (x - cur.x) / dx if dx else None
        return Point(cur.z + t * dz, x) if t is not None and t >= 0 else _bad_ray(i)
    raise ContourError(i, "Не хватает данных: задайте длину или координату")


def _bad_ray(i: int):
    raise ContourError(i, "Заданная координата не достижима под этим углом")


def _arc(el: ArcEl, cur: Point, k: float, i: int) -> Arc:
    if el.z is None and el.x is None:
        raise ContourError(i, "Не хватает данных: задайте конец дуги")
    end = Point(_val(el.z, cur.z, 1.0, i), _val(el.x, cur.x, k, i))
    if hypot(end.z - cur.z, end.x - cur.x) < EPS:
        raise ContourError(i, "Нулевая длина дуги")
    if el.cz is not None or el.cx is not None:
        if el.radius is not None:
            raise ContourError(i, "Задайте либо радиус, либо центр")
        c = Point(_val(el.cz, cur.z, 1.0, i), _val(el.cx, cur.x, k, i))
        if abs(hypot(c.z - cur.z, c.x - cur.x) - hypot(c.z - end.z, c.x - end.x)) > CENTER_TOL:
            raise ContourError(i, "Центр не равноудалён от начала и конца дуги")
        # snap onto the perpendicular bisector (closest point) so start and end are exactly equidistant
        d = hypot(end.z - cur.z, end.x - cur.x)
        nz, nx = -(end.x - cur.x) / d, (end.z - cur.z) / d
        mz, mx = (cur.z + end.z) / 2, (cur.x + end.x) / 2
        t = (c.z - mz) * nz + (c.x - mx) * nx
        c = Point(mz + t * nz, mx + t * nx)
        arc = Arc(cur, end, c, el.cw)
    elif el.radius is not None:
        if not isfinite(el.radius) or el.radius <= 0:
            raise ContourError(i, "Радиус должен быть больше нуля")
        if hypot(end.z - cur.z, end.x - cur.x) > 2 * el.radius + EPS:
            raise ContourError(i, "Радиус слишком мал: хорда длиннее диаметра")
        arc = arc_from_radius(cur, end, el.radius, el.cw, el.large)
    else:
        raise ContourError(i, "Не хватает данных: задайте радиус или центр")
    sweep(arc)  # degenerate (full circle) check
    return arc


def _transition(raw: List[Element], i: int, t: Transition) -> Tuple[Point, Point, Optional[Element], float]:
    """Trim points on raw[i] / raw[i+1] and the inserted element; last item is the trim distance."""
    if i + 1 >= len(raw):
        raise ContourError(i, "Переход нельзя задать на последнем элементе")
    l1, l2 = raw[i], raw[i + 1]
    if not (isinstance(l1, Line) and isinstance(l2, Line)):
        raise ContourError(i, "Переход возможен только между двумя линиями")
    if not isfinite(t.size) or t.size <= 0:
        raise ContourError(i, "Размер перехода должен быть больше нуля")
    p = l1.b
    n1, n2 = length(l1), length(l2)
    u1 = ((l1.b.z - l1.a.z) / n1, (l1.b.x - l1.a.x) / n1)
    u2 = ((l2.b.z - l2.a.z) / n2, (l2.b.x - l2.a.x) / n2)
    cross = u1[0] * u2[1] - u1[1] * u2[0]
    if abs(cross) < 1e-9:
        raise ContourError(i, "Линии лежат на одной прямой: переход не нужен")
    if t.kind == "chamfer":
        d = t.size
    else:  # round: tangent distance r * tan(turn / 2)
        d = t.size * tan(atan2(abs(cross), u1[0] * u2[0] + u1[1] * u2[1]) / 2)
    p1 = Point(p.z - d * u1[0], p.x - d * u1[1])
    p2 = Point(p.z + d * u2[0], p.x + d * u2[1])
    if t.kind == "chamfer":
        return p1, p2, Line(p1, p2), d
    n = right_normal(u1)
    s = 1 if cross < 0 else -1  # right turn: centre on the right of travel
    c = Point(p1.z + s * t.size * n[0], p1.x + s * t.size * n[1])
    return p1, p2, Arc(p1, p2, c, cross < 0), d


def resolve(contour: Contour) -> List[Element]:
    if contour.x_mode not in ("diameter", "radius"):
        raise ContourError(-1, "Неизвестный режим X")
    k = 0.5 if contour.x_mode == "diameter" else 1.0
    if not (isfinite(contour.start_z) and isfinite(contour.start_x)):
        raise ContourError(-1, "Недопустимая начальная точка")
    cur = Point(contour.start_z, contour.start_x * k)
    raw: List[Element] = []
    try:
        for i, el in enumerate(contour.elements):
            if isinstance(el, LineEl):
                e: Element = Line(cur, _line_end(el, cur, k, i))
                if length(e) < EPS:
                    raise ContourError(i, "Нулевая длина линии")
            else:
                e = _arc(el, cur, k, i)
            raw.append(e)
            cur = e.b
        trans: Dict[int, Tuple[Point, Point, Optional[Element], float]] = {}
        for i, el in enumerate(contour.elements):
            if el.after.kind not in ("none", "chamfer", "round"):
                raise ContourError(i, "Неизвестный вид перехода")
            if el.after.kind != "none":
                trans[i] = _transition(raw, i, el.after)
        for i in trans:
            for j in (i, i + 1):
                used = trans[j - 1][3] if j - 1 in trans else 0.0
                used += trans[j][3] if j in trans else 0.0
                if used > length(raw[j]) - EPS:
                    raise ContourError(i, "Переход не помещается в соседние линии")
    except GeometryError as err:
        raise ContourError(i, str(err))
    out: List[Element] = []
    for j, e in enumerate(raw):
        if isinstance(e, Line):
            e = Line(trans[j - 1][1] if j - 1 in trans else e.a, trans[j][0] if j in trans else e.b)
        out.append(e)
        if j in trans:
            out.append(trans[j][2])
    return out
