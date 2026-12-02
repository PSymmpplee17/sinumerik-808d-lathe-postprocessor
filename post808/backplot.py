"""Strict reader of the program text: understands only what the generator writes (plan decision 1)."""
from __future__ import annotations

import re
from math import hypot, pi
from dataclasses import dataclass
from typing import List, Optional

from .geometry import Arc, GeometryError, Point, arc_from_radius, sweep


@dataclass
class ParsedMove:
    kind: str  # rapid | line | arc | cycle | comp
    end: Optional[Point] = None
    center: Optional[Point] = None
    cw: bool = False
    name: str = ""
    line: int = 0


class BackplotError(ValueError):
    def __init__(self, line: int, word: str, why: str = "не поддерживается"):
        super().__init__("Строка %d: «%s» %s" % (line, word, why))
        self.line, self.word = line, word


_G_OK = {0, 1, 2, 3, 18, 40, 41, 42, 54, 55, 56, 57, 58, 59, 71, 90, 95, 96, 97, 500}
_WORD = re.compile(r"(?:G\d+|M\d+|[TDSF]\d+(?:\.\d+)?|[XZ]-?\d+(?:\.\d+)?|CR=-?\d+(?:\.\d+)?|LIMS=\d+|DIAMON)")
_NUM = re.compile(r"-?\d+(?:\.\d+)?$")


def parse_program(text: str) -> List[ParsedMove]:
    out: List[ParsedMove] = []
    g: Optional[int] = None
    pos: Optional[Point] = None
    for no, raw in enumerate(text.splitlines(), 1):
        code = raw.split(";")[0].strip()
        code = re.sub(r"^N\d+\s*", "", code)
        if not code or re.fullmatch(r"\w+:", code):
            continue
        cyc = re.match(r"CYCLE\d+(?=\()", code)
        if cyc:
            out.append(ParsedMove("cycle", name=cyc.group(0), line=no))
            # CYCLE95 returns to its start point, which is the position before the call: pos stays
            continue
        ax = {}
        done = False
        for w in code.split():
            if not _WORD.fullmatch(w):
                raise BackplotError(no, w)
            if w[0] == "G" and int(w[1:]) not in _G_OK:
                raise BackplotError(no, w)
            if w == "M30":
                done = True
            if w[0] == "G":
                n = int(w[1:])
                if n in (0, 1, 2, 3):
                    g = n
                elif n in (40, 41, 42):
                    out.append(ParsedMove("comp", name=w, line=no))
            elif w[0] in "XZ" or w.startswith("CR="):
                ax[w[0] if w[0] in "XZ" else "CR"] = float(_NUM.search(w).group(0))
        if ax.keys() & {"X", "Z"}:
            if g is None or pos is None and not ({"X", "Z"} <= ax.keys()):
                raise BackplotError(no, code, "движение без известного режима или положения")
            end = Point(ax.get("Z", pos.z if pos else 0.0), ax["X"] / 2 if "X" in ax else pos.x)
            if g in (0, 1):
                out.append(ParsedMove("rapid" if g == 0 else "line", end, line=no))
            else:
                if "CR" not in ax or pos is None:
                    raise BackplotError(no, code, "дуга без CR= или начальной точки")
                r = abs(ax["CR"])
                d = hypot(end.z - pos.z, end.x - pos.x)
                if 2 * r < d <= 2 * r + 0.002:  # printed values are rounded: accept up to 2 um of chord excess
                    r = d / 2
                try:
                    arc = arc_from_radius(pos, end, r, g == 2, ax["CR"] < 0)
                except GeometryError as e:
                    raise BackplotError(no, code, str(e))
                out.append(ParsedMove("arc", end, arc.c, g == 2, line=no))
            pos = end
        if done:
            break
    return out


def compare_moves(parsed: List[ParsedMove], moves, tol: float = 0.002) -> Optional[str]:
    """None if the parsed motion equals the generator's moves (end, direction, arc radius), else a Russian message."""
    got = [m for m in parsed if m.kind in ("rapid", "line", "arc")]
    if len(got) != len(moves):
        return "в тексте %d перемещений, в расчёте %d" % (len(got), len(moves))
    for k, (p, m) in enumerate(zip(got, moves), 1):
        if p.kind != m.kind or hypot(p.end.z - m.end.z, p.end.x - m.end.x) > tol:
            return "перемещение %d (строка %d) отличается от расчёта" % (k, p.line)
        if m.kind == "arc":
            rp = hypot(p.end.z - p.center.z, p.end.x - p.center.x)
            rm = hypot(m.end.z - m.center.z, m.end.x - m.center.x)
            if p.cw != m.cw or abs(rp - rm) > tol:
                return "дуга %d (строка %d) отличается от расчёта" % (k, p.line)
            if k > 1 and abs(sweep(Arc(moves[k - 2].end, m.end, m.center, m.cw)) - pi) > 0.05:
                # minor/major swap: the parsed centre must be nearer to the expected one than to its mirror image
                alt = Point(moves[k - 2].end.z + m.end.z - m.center.z, moves[k - 2].end.x + m.end.x - m.center.x)
                if hypot(p.center.z - alt.z, p.center.x - alt.x) < hypot(p.center.z - m.center.z, p.center.x - m.center.x):
                    return "дуга %d (строка %d): центр дуги не совпадает с расчётом (малая/большая дуга перепутаны)" % (k, p.line)
    return None
