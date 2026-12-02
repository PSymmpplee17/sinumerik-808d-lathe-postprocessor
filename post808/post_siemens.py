"""Siemens 808D program text for expanded operations. Geometry is in radii, the program is in diameters (DIAMON)."""
from __future__ import annotations

from dataclasses import dataclass, field, replace
from datetime import date
from math import ceil, hypot
from typing import Dict, List, Optional, Tuple

from .contour import ContourError, resolve
from .cycles import contour_section, cycle95_call, validate_cycle95_contour
from .geometry import EPS, Arc, Element, Point, TAU, radius, sweep
from .issues import Issue
from .model import Facing, Project, find_tool, nonfinite_fields
from .safe_moves import _clear, approach_moves, change_point, retract_moves
from .tools import EDGE_OFFSETS
from .toolpath import Move, OpPath, closed_profile, facing_path, finishing_path, roughing_path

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
    owners: List[int] = field(default_factory=list)  # operation index per move, -1 for the start

    @property
    def ok(self) -> bool:
        return not any(i.level == "error" for i in self.issues)


def cr_word(arc: Arc) -> str:
    """CR= word. R21: the controller sees the ROUNDED start/end, so CR must cover their chord; round CR up, never down."""
    w = lambda p: Point(float(fmt(p.z)), float(fmt(2 * p.x)) / 2)  # noqa: E731
    a, b = w(arc.a), w(arc.b)
    cr = ceil(max(radius(arc), hypot(b.z - a.z, b.x - a.x) / 2) * 1000 - 1e-7) / 1000
    return "CR=" + fmt(-cr if sweep(arc) > TAU / 2 + EPS else cr)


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
        self.owners: List[int] = []
        self.op = -1
        self.written: Optional[Tuple[str, str]] = (fmt(2 * start.x), fmt(start.z))  # last written (X, Z); None: unknown
        self.errors: List[str] = []

    def block(self, words: str) -> None:
        self.lines.append(words)

    def move(self, mv: Move) -> None:
        g = {"rapid": "G0", "line": "G1"}.get(mv.kind) or ("G2" if mv.cw else "G3")
        end = (fmt(2 * mv.end.x), fmt(mv.end.z))
        if end == self.written and not self.fresh and mv.comp is None:  # rounds to the position already written
            if mv.kind != "arc":
                return
            arc = Arc(self.pos, mv.end, mv.center, mv.cw)
            if radius(arc) * sweep(arc) >= 0.002:
                self.errors.append("дуга R%s начинается и заканчивается в одной точке после округления до 0.001: "
                                   "измените контур или радиус" % fmt(radius(arc)))
            return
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
        self.x, self.z, self.fresh, self.written = x, z, False, end
        if mv.kind == "arc":
            words.append(cr_word(Arc(self.pos, mv.end, mv.center, mv.cw)))
        if mv.kind != "rapid" and mv.feed is not None and fmt(mv.feed) != self.f:
            self.f = fmt(mv.feed)
            words.append("F" + self.f)
        self.pos = mv.end
        self.moves.append(mv)
        self.owners.append(self.op)
        self.block(" ".join(words))


def _op_path(project: Project, op, profile, tool) -> OpPath:
    if isinstance(op, Facing):
        return facing_path(project.blank, tool, op, project.settings.safe)
    fn = roughing_path if op.kind == "roughing" else finishing_path
    return fn(profile, project.blank, tool, op, project.settings.safe)


def _cycle_op(project, op, n, profile, tool, spindle, w, issues, warnings, previews, sections, label) -> None:
    """Controller-cycle output: approach, CYCLE95 call, retract; the contour goes after M30 (labels shared by profile)."""
    st, blank = project.settings, project.blank
    if op.side == "inner" and blank.bore_diameter <= 0:
        issues.append(Issue("error", "NO_BORE", "Операция %d: для внутренней обработки задайте диаметр отверстия" % n))
        return
    if op.kind == "finishing" and (op.range is not None or op.passes > 1):
        issues.append(Issue("error", "BAD_PARAM", "Операция %d: в режиме цикла стойки участок контура и повторные "
                            "проходы не поддерживаются — выберите развёрнутый код" % n))
        return
    closed = closed_profile(profile, blank, op.side) if profile else []
    errs = validate_cycle95_contour(closed, op.side, tool)
    if errs:
        issues.extend(Issue(e.level, e.code, "Операция %d: %s" % (n, e.message)) for e in errs)
        return
    cr, ca = _clear(st.safe, op.safe)
    x = blank.diameter / 2 + cr if op.side == "outer" else blank.bore_diameter / 2 - cr
    start = Point(blank.face_allowance + ca, x)
    # preview only: the controller computes the passes itself; a failing path is just not drawn
    pv = replace(op, comp="computed") if op.kind == "finishing" else op
    path = _op_path(project, pv, profile, tool)
    if any(i.code == "GOUGE" for i in path.issues):  # the controller would gouge too: do not lose this check
        if op.kind == "finishing":
            issues.append(Issue("error", "GOUGE", "Операция %d: Радиус пластины не позволяет обработать контур" % n))
            return
        warnings.append(Issue("warning", "GOUGE", "Операция %d: Радиус пластины не позволяет обойти контур" % n))
    elif not any(i.level == "error" for i in path.issues) and path.moves:
        previews.append(Preview(n - 1, path, True))
    known = next((k for k, (c, _) in sections.items() if c == closed), None)
    if known is None:
        known = "CON%d" % (len(sections) + 1)
        sections[known] = (closed, contour_section(known, closed))
    w.lines.append(label)
    w.block("T%d D%d" % (op.tool_t, op.tool_d))
    if st.output.m6:
        w.block("M6")
    w.block(spindle)
    if op.cut.coolant:
        w.block("M8")
    w.fresh = True
    for mv in approach_moves(w.pos, start, op.side, blank, st.safe, op.safe, op.cut.feed):
        w.move(mv)
    w.block(cycle95_call(known, op))
    w.f, w.written = None, None  # the cycle sets its own feeds: the next feed move must write F again
    # the cycle ends at its own start point, so the tool position is unknown: write explicit words (R19)
    w.g, w.x = None, None
    mvs = retract_moves(w.pos, op.side, blank, st.safe, op.safe)
    if op.side == "outer":
        if op.safe.enabled:  # explicit X-up first (zero-length for the writer's tracked position)
            mvs = [Move("rapid", Point(w.pos.z, max(w.pos.x, start.x)))] + mvs
    else:
        w.z = None
    for mv in mvs:
        w.move(replace(mv, feed=op.cut.feed) if mv.kind == "line" else mv)  # F may not be set yet in cycle mode


def render_program(project: Project, today: Optional[date] = None) -> BuildResult:
    bad = nonfinite_fields(project)  # NaN/inf make every comparison False and reach the program text
    if bad:
        return BuildResult("", [Issue("error", "BAD_PARAM", "Поле %s: число должно быть конечным (не NaN и не inf)" % f)
                                for f in bad], [])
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
    w.owners.append(-1)
    w.fresh = False  # the initial G0 wrote both axes
    sections: Dict[str, Tuple[List[Element], List[str]]] = {}  # label -> (closed profile, lines)
    profile = None
    try:
        profile = resolve(project.contour)
    except ContourError as e:
        issues.append(Issue("error", "CONTOUR", "Контур: %s" % e))
    for n, op in enumerate(project.operations, 1):
        label = "; --- OP %d: %s" % (n, op.kind)
        w.op = n - 1
        if profile is None:
            continue
        try:
            tool = find_tool(project, op.tool_t, op.tool_d)
        except KeyError as e:
            issues.append(Issue("error", "NO_TOOL", "Операция %d: %s" % (n, e.args[0])))
            continue
        if tool.edge_pos not in EDGE_OFFSETS:
            continue  # BAD_PARAM is reported by check_project
        lim = min(st.machine.max_rpm, st.machine.chuck_max_rpm, tool.max_rpm)
        if op.cut.vc is not None:
            spindle = "G96 S%s LIMS=%d %s" % (fmt(op.cut.vc), lim, op.cut.spindle_dir)
        elif op.cut.rpm is not None and op.cut.rpm <= lim:
            spindle = "G97 S%d %s" % (op.cut.rpm, op.cut.spindle_dir)
        else:
            issues.append(Issue("error", "SPEED", "Операция %d: задайте Vc или обороты не выше %d об/мин" % (n, lim)))
            continue
        if getattr(op, "output", "expanded") == "cycle":
            _cycle_op(project, op, n, profile, tool, spindle, w, issues, warnings, previews, sections, label)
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
    tail = [l for _, lines in sections.values() for l in lines]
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
    text = out.eol.join(head + body + tail) + out.eol
    from .backplot import BackplotError, compare_moves, parse_program
    from .checks import check_program_text, check_project  # lazy: checks imports this module

    # post-render findings go to issues only; the header (WARNING lines) was already written
    found = check_program_text(text) + check_project(project, previews, w.moves, w.owners)
    try:  # R22: what the controller will read must equal what the preview shows
        bad = compare_moves(parse_program(text), w.moves)
    except BackplotError as e:
        bad = str(e)
    if bad:
        found.append(Issue("error", "SELF_CHECK", "Самопроверка программы не прошла: %s" % bad))
    found += [Issue("error", "SELF_CHECK", "Запись программы: %s" % m) for m in w.errors]
    return BuildResult(text, issues + warnings + found, previews, w.moves, w.owners)
