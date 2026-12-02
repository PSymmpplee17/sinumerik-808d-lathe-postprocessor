"""Controller cycles: CYCLE95 call, contour section (labels after M30) and contour checks for the 808D."""
from __future__ import annotations

from math import pi
from typing import List, Union

from .geometry import EPS, TAU, Arc, Element, GeometryError, Line, Point, _on_arc, radius, sweep
from .issues import Issue
from .model import Finishing, Roughing
from .offset import normalize, normalize_tool
from .shadow import reachable_profile
from .tools import Tool

_HINT = "; используйте развёрнутый код"


def _fmt(v: float) -> str:
    from .post_siemens import fmt  # lazy: post_siemens imports this module

    return fmt(v)


def _cr_word(e: Arc) -> str:
    from .post_siemens import cr_word  # lazy: post_siemens imports this module

    return cr_word(e)


def _err(msg: str) -> Issue:
    return Issue("error", "CYCLE_CONTOUR", msg + _HINT)


def _arc_goes_back(e: Arc) -> bool:
    """True if z increases anywhere along the arc: end z rises, or a z-extremum lies strictly inside."""
    if e.b.z > e.a.z + EPS:
        return True
    r = radius(e)
    for dz in (r, -r):  # extremum points of z on the circle
        p = Point(e.c.z + dz, e.c.x)
        if _on_arc(e, p) and min(abs(p.z - e.a.z) + abs(p.x - e.a.x), abs(p.z - e.b.z) + abs(p.x - e.b.x)) > EPS:
            return True
    return False


def validate_cycle95_contour(profile: List[Element], side: str, tool: Tool) -> List[Issue]:
    """Rules of CYCLE95 (docs/808d-reference.md section 5); `profile` is already closed to the blank."""
    if len(profile) < 3:
        return [_err("Для цикла контур должен иметь не меньше 3 элементов")]
    errs: List[Issue] = []
    for k, e in enumerate(profile, 1):
        if isinstance(e, Arc):
            if sweep(e) > pi + EPS:
                errs.append(_err("Элемент %d: дуга больше 180° (авария 10931)" % k))
            if _arc_goes_back(e):
                errs.append(_err("Элемент %d: обратный ход по Z (свисающий участок)" % k))
        elif e.b.z > e.a.z + EPS:
            errs.append(_err("Элемент %d: обратный ход по Z (свисающий участок)" % k))
    if errs:
        return errs
    try:
        _, changed = reachable_profile(normalize(profile, side), normalize_tool(tool, side), True)
    except GeometryError as ex:
        return [_err("Контур не годится для цикла: %s" % ex)]
    if changed:
        errs.append(_err("Поднутрение недоступно инструменту T%d (авария 61604)" % tool.t))
    return errs


def cycle95_call(npp: str, op: Union[Roughing, Finishing]) -> str:
    inner = op.side == "inner"
    if op.kind == "roughing":
        f = op.cut.feed
        a = [op.depth, op.allow_z, op.allow_x, op.allow_contour, f, op.feed_plunge or f / 2, f / 2,
             3 if inner else 1, op.dt, op.dam, op.retract]
    else:
        f = op.cut.feed
        a = [1, 0, 0, 0, f, f, f, 7 if inner else 5, 0, 0, 1]
    return 'CYCLE95("%s:%s_E", %s)' % (npp, npp, ", ".join("" if v == 0 and k in (8, 9) else _fmt(v) for k, v in enumerate(a)))


def contour_section(label: str, profile: List[Element]) -> List[str]:
    p = profile[0].a
    out = [label + ":", "G0 Z%s X%s" % (_fmt(p.z), _fmt(2 * p.x))]
    g, z, x = "G0", _fmt(p.z), _fmt(2 * p.x)
    for e in profile:
        ng = "G1" if isinstance(e, Line) else ("G2" if e.cw else "G3")
        nz, nx = _fmt(e.b.z), _fmt(2 * e.b.x)
        words = [ng] if ng != g else []
        words += ["Z" + nz] if nz != z else []
        words += ["X" + nx] if nx != x else []
        if isinstance(e, Arc):
            words.append(_cr_word(e))
        g, z, x = ng, nz, nx
        out.append(" ".join(words))
    return out + [label + "_E:"]
