"""Reachable profile: what a turning tool can cut without its trailing edge gouging the part.

Normalized frame: travel from the face to the chuck (z decreasing), material below (x = radius).
"""
from __future__ import annotations

from math import acos, atan2, ceil, hypot, pi, radians, tan
from typing import List, Tuple

from .geometry import Arc, Element, GeometryError, Line, Point, point_at, radius, sweep, tangent_end, tangent_start
from .tools import Tool, descend_limit_deg

TAU = 2 * pi
TOL = 1e-7
CHORD = 0.001  # max chordal error when arcs become a polyline, mm


def _clear(profile: List[Element], lim: float) -> bool:
    """True if no element runs +z or descends steeper than `lim` (rad). Direction angle u=atan2(dx,dz) must stay in [pi/2, pi+lim]."""
    lo, hi = pi / 2 - TOL, pi + lim + TOL
    u = lambda t: atan2(t[1], t[0]) % TAU
    for e in profile:
        u0 = u(tangent_start(e))
        if not lo <= u0 <= hi:
            return False
        if isinstance(e, Arc):
            if (u0 - sweep(e) < lo) if e.cw else (u0 + sweep(e) > hi):
                return False
    return True


def _polyline(profile: List[Element]) -> List[Point]:
    pts = [profile[0].a]
    for e in profile:
        if isinstance(e, Arc):
            r, sw = radius(e), sweep(e)
            step = 2 * acos(max(-1.0, 1 - CHORD / r)) if r > CHORD else pi
            n = max(1, ceil(sw / step))
            pts += [point_at(e, r * sw * i / n) for i in range(1, n)]
        pts.append(e.b)
    return pts


def _envelope(pts: List[Point], tn: float) -> List[Point]:
    z0, zn = pts[0].z, pts[-1].z
    if z0 - zn < TOL:
        raise GeometryError("Профиль должен идти от торца к патрону")
    zs: List[float] = []
    for z in sorted(p.z for p in pts if zn - 1e-9 <= p.z <= z0 + 1e-9):
        if not zs or z - zs[-1] > 1e-9:
            zs.append(z)
    segs = [(a, b) for a, b in zip(pts, pts[1:]) if abs(b.z - a.z) > 1e-9]
    out = [Point(z0, pts[0].x)]
    vl = pts[0].x
    for i in range(len(zs) - 1, 0, -1):
        zh, zl = zs[i], zs[i - 1]
        zm = (zh + zl) / 2
        best = (float("-inf"), 0.0)  # (x at zm, slope) of the top profile piece over the interval
        for a, b in segs:
            if min(a.z, b.z) <= zl + 1e-9 and max(a.z, b.z) >= zh - 1e-9:
                s = (b.x - a.x) / (b.z - a.z)
                best = max(best, (a.x + (zm - a.z) * s, s))
        c = max(q.x - q.z * tn for q in pts if q.z >= zh - 1e-9)  # shadow rays share one slope
        fh = lambda z: best[0] + best[1] * (z - zm)
        fr = lambda z: c + z * tn
        dh, dl = fh(zh) - fr(zh), fh(zl) - fr(zl)
        out.append(Point(zh, max(fh(zh), fr(zh))))
        if dh * dl < 0:
            zc = zh + (zl - zh) * dh / (dh - dl)
            out.append(Point(zc, fh(zc)))
        vl = max(fh(zl), fr(zl))
        out.append(Point(zl, vl))
    out.append(Point(zn, max([vl] + [q.x for q in pts if abs(q.z - zn) < 1e-9])))
    return out


def _no_descent(pts: List[Point]) -> List[Point]:
    out, m, prev = [pts[0]], pts[0].x, pts[0]
    for p in pts[1:]:
        if p.x >= m:
            if prev.x < m:
                out.append(Point(prev.z + (m - prev.x) / (p.x - prev.x) * (p.z - prev.z), m))
            out.append(p)
            m = p.x
        else:
            out.append(Point(p.z, m))
        prev = p
    return out


def _merge(pts: List[Point]) -> List[Point]:
    out: List[Point] = []
    for p in pts:
        if out and hypot(p.z - out[-1].z, p.x - out[-1].x) < 1e-9:
            continue
        while len(out) >= 2:
            a, b = out[-2], out[-1]
            abz, abx, bcz, bcx = b.z - a.z, b.x - a.x, p.z - b.z, p.x - b.x
            if abs(abz * bcx - abx * bcz) <= 1e-7 * hypot(abz, abx) * hypot(bcz, bcx) and abz * bcz + abx * bcx > 0:
                out.pop()
            else:
                break
        out.append(p)
    return out


def reachable_profile(profile: List[Element], tool: Tool, allow_pockets: bool) -> Tuple[List[Element], bool]:
    lim = radians(descend_limit_deg(tool))
    if _clear(profile, lim if allow_pockets else 0.0):
        return profile, False
    pts = _envelope(_polyline(profile), tan(lim))
    if not allow_pockets:
        pts = _no_descent(pts)
    pts = _merge(pts)
    return [Line(a, b) for a, b in zip(pts, pts[1:])], True
