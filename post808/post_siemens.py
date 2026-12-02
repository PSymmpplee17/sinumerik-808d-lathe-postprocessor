"""Siemens 808D program text for expanded operations. Geometry is in radii, the program is in diameters (DIAMON)."""
from __future__ import annotations

from dataclasses import dataclass, field, replace
from datetime import date
from typing import List, Optional

from .contour import ContourError, resolve
from .geometry import EPS, Arc, Point, TAU, radius, sweep
from .issues import Issue
from .model import Facing, Project, find_tool
from .safe_moves import approach_moves, change_point, retract_moves
from .toolpath import Move, OpPath, facing_path, finishing_path, roughing_path

_RU = {"а": "a", "б": "b", "в": "v", "г": "g", "д": "d", "е": "e", "ё": "e", "ж": "zh", "з": "z", "и": "i",
       "й": "j", "к": "k", "л": "l", "м": "m", "н": "n", "о": "o", "п": "p", "р": "r", "с": "s", "т": "t",
       "у": "u", "ф": "f", "х": "kh", "ц": "c", "ч": "ch", "ш": "sh", "щ": "shh", "ъ": "", "ы": "y", "ь": "",
       "э": "e", "ю": "yu", "я": "ya"}


def _oneline(s: str) -> str:
    return s.replace(chr(13), " ").replace(chr(10), " ")


def fmt(v: float) -> str:
    s = ("%.3f" % round(v, 3)).rstrip("0").rstrip(".")
    return "0" if s in ("-0", "") else s


def ascii_comment(s: str) -> str:
    out = []
    for ch in s.replace("\r", " ").replace("\n", " "):
        low = _RU.get(ch.lower())
        if low is not None:
            out.append(low.capitalize() if ch != ch.lower() else low)
        else:
            out.append(ch if ord(ch) < 128 else "?")
    return "".join(out)


@dataclass
class Preview:
    op_index: int
    path: OpPath
    approximate: bool


@dataclass
class BuildResult:
    text: str
    issues: List[Issue]
    previews: List[Preview]
    moves: List[Move] = field(default_factory=list)

    @property
    def ok(self) -> bool:
        return not any(i.level == "error" for i in self.issues)


class _Writer:
    """Collects blocks and tracks modal state so only changes are written."""

    def __init__(self, start: Point):
        self.lines: List[str] = []
        self.moves: List[Move] = []
        self.pos = start
        self.g: Optional[str] = None
        self.f: Optional[str] = None
        self.x: Optional[str] = None
        self.z: Optional[str] = None
        self.comp: Optional[str] = None
        self.fresh = True  # both axes on the next motion

    def block(self, words: str) -> None:
        self.lines.append(words)

    def move(self, mv: Move) -> None:
        g = {"rapid": "G0", "line": "G1"}.get(mv.kind) or ("G2" if mv.cw else "G3")
        both = self.fresh or mv.comp is not None
        words = []
        if g != self.g or mv.comp is not None:
            words.append(g)
            self.g = g
        if mv.comp is not None:
            words.append(mv.comp)
            self.comp = None if mv.comp == "G40" else mv.comp
        x, z = fmt(2 * mv.end.x), fmt(mv.end.z)
        if both or x != self.x:
            words.append("X" + x)
        if both or z != self.z:
            words.append("Z" + z)
        self.x, self.z, self.fresh = x, z, False
        if mv.kind == "arc":
            arc = Arc(self.pos, mv.end, mv.center, mv.cw)
            cr = radius(arc)
            words.append("CR=" + fmt(-cr if sweep(arc) > TAU / 2 + EPS else cr))
        if mv.kind != "rapid" and mv.feed is not None and fmt(mv.feed) != self.f:
            self.f = fmt(mv.feed)
            words.append("F" + self.f)
        self.pos = mv.end
        self.moves.append(mv)
        self.block(" ".join(words))


def _op_path(project: Project, op, profile, tool) -> OpPath:
    if isinstance(op, Facing):
        return facing_path(project.blank, tool, op, project.settings.safe)
    fn = roughing_path if op.kind == "roughing" else finishing_path
    return fn(profile, project.blank, tool, op, project.settings.safe)


def render_program(project: Project, today: Optional[date] = None) -> BuildResult:
    st, out = project.settings, project.settings.output
    txt = ascii_comment if out.ascii_comments else _oneline
    chg = change_point(st.safe)
    w = _Writer(chg)
    issues: List[Issue] = []
    previews: List[Preview] = []
    warnings: List[Issue] = []
    w.block("G18 G90 G40 G71 G95 DIAMON")
    w.block(out.work_offset)
    w.block("G0 X%s Z%s" % (fmt(2 * chg.x), fmt(chg.z)))
    w.moves.append(Move("rapid", chg))
    w.fresh = False  # the initial G0 wrote both axes
    profile = None
    try:
        profile = resolve(project.contour)
    except ContourError as e:
        issues.append(Issue("error", "CONTOUR", "Контур: %s" % e))
    for n, op in enumerate(project.operations, 1):
        label = "; --- OP %d: %s" % (n, op.kind)
        if getattr(op, "output", "expanded") == "cycle":
            issues.append(Issue("error", "NOT_IMPLEMENTED", "Операция %d: вывод циклом пока не поддерживается" % n))
            continue
        if profile is None:
            continue
        try:
            tool = find_tool(project, op.tool_t, op.tool_d)
        except KeyError as e:
            issues.append(Issue("error", "NO_TOOL", "Операция %d: %s" % (n, e.args[0])))
            continue
        lim = min(st.machine.max_rpm, st.machine.chuck_max_rpm, tool.max_rpm)
        if op.cut.vc is not None:
            spindle = "G96 S%s LIMS=%d %s" % (fmt(op.cut.vc), lim, op.cut.spindle_dir)
        elif op.cut.rpm is not None and op.cut.rpm <= lim:
            spindle = "G97 S%d %s" % (op.cut.rpm, op.cut.spindle_dir)
        else:
            issues.append(Issue("error", "SPEED", "Операция %d: задайте Vc или обороты не выше %d об/мин" % (n, lim)))
            continue
        path = _op_path(project, op, profile, tool)
        for i in path.issues:
            (issues if i.level == "error" else warnings).append(i)
        if any(i.level == "error" for i in path.issues) or not path.moves:
            continue
        previews.append(Preview(n - 1, path, False))
        w.lines.append(label)
        w.block("T%d D%d" % (op.tool_t, op.tool_d))
        if out.m6:
            w.block("M6")
        w.block(spindle)
        if op.cut.coolant:
            w.block("M8")
        w.fresh = True
        for mv in approach_moves(w.pos, path.start, path.side, project.blank, st.safe, op.safe, op.cut.feed):
            w.move(mv)
        for mv in path.moves:
            w.move(mv)
        for k, mv in enumerate(retract_moves(w.pos, path.side, project.blank, st.safe, op.safe)):
            w.move(replace(mv, comp="G40") if k == 0 and w.comp else mv)
    w.block("M5 M9")
    w.block("M30")
    head = ["; PROGRAM %s" % txt(project.name), "; PART %s" % txt(project.part), "; DATE %s" % (today or date.today()),
            "; BLANK D%s L%s FACE %s" % (fmt(project.blank.diameter), fmt(project.blank.length), fmt(project.blank.face_allowance))]
    for t in project.tools:
        head.append(("; T%d D%d %s R%s POS%d %s" % (t.t, t.d, t.kind.upper(), fmt(t.nose_radius), t.edge_pos,
                                                     txt(t.comment))).rstrip())
    head += [ascii_comment("; WARNING %s: %s" % (i.code, i.message)) for i in warnings]
    body, k = [], 0
    for l in w.lines:
        if l.startswith(";"):
            body.append(l)
        else:
            k += 1
            body.append(("N%d " % (k * out.block_step) if out.block_numbers else "") + l)
    text = out.eol.join(head + body) + out.eol
    return BuildResult(text, issues + warnings, previews, w.moves)
