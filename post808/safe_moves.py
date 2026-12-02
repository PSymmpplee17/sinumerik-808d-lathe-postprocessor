"""Safe approach and retract moves between the tool-change point and an operation. Points are radii (z, x)."""
from __future__ import annotations

from typing import List

from .geometry import EPS, Point
from .model import Blank, SafeOverride, SafeSettings
from .toolpath import Move


def change_point(safe: SafeSettings) -> Point:
    return Point(safe.change_z, safe.change_x / 2)


def _clear(safe: SafeSettings, ov: SafeOverride):
    return (safe.clear_radial if ov.clear_radial is None else ov.clear_radial,
            safe.clear_axial if ov.clear_axial is None else ov.clear_axial)


def _chain(start: Point, steps) -> List[Move]:
    """Moves for (kind, end, feed) steps, skipping zero-length ones."""
    out: List[Move] = []
    pos = start
    for kind, end, feed, *pos_flag in steps:
        if abs(end.z - pos.z) > EPS or abs(end.x - pos.x) > EPS:
            out.append(Move(kind, end, feed, pos=bool(pos_flag)))
            pos = end
    return out


def approach_moves(current: Point, target: Point, side: str, blank: Blank, safe: SafeSettings,
                   ov: SafeOverride, feed: float) -> List[Move]:
    if not ov.enabled:
        return [Move("rapid", target)]
    cr, ca = _clear(safe, ov)
    z_safe = blank.face_allowance + ca
    if side == "outer":
        free = target.z > blank.face_allowance + EPS or abs(target.x) > blank.diameter / 2 + EPS
        x_clear = blank.diameter / 2 + cr
    else:
        free = abs(target.x) < blank.bore_diameter / 2 - EPS
        x_clear = blank.bore_diameter / 2 - cr
    if free:
        return _chain(current, [("rapid", Point(z_safe, current.x), None), ("rapid", Point(z_safe, target.x), None),
                                ("rapid", target, None)])
    # not free: go along Z only at the clear radius, then feed radially, never along Z through the part
    return _chain(current, [("rapid", Point(z_safe, current.x), None), ("rapid", Point(z_safe, x_clear), None),
                            ("rapid", Point(target.z, x_clear), None), ("line", target, feed, True)])


def retract_moves(current: Point, side: str, blank: Blank, safe: SafeSettings, ov: SafeOverride) -> List[Move]:
    chg = change_point(safe)
    if not ov.enabled:
        return [Move("rapid", chg)]
    cr, ca = _clear(safe, ov)
    if side == "outer":
        x_up = max(current.x, blank.diameter / 2 + cr)
        return _chain(current, [("rapid", Point(current.z, x_up), None), ("rapid", Point(chg.z, x_up), None),
                                ("rapid", chg, None)])
    z_safe = blank.face_allowance + ca
    x_in = max(current.x - cr, 0.0)
    # feed=None: the single short relief move keeps the modal F; the Siemens formatter (Task 9) must not demand one
    return _chain(current, [("line", Point(current.z, x_in), None, True), ("rapid", Point(z_safe, x_in), None),
                            ("rapid", Point(z_safe, chg.x), None), ("rapid", chg, None)])
