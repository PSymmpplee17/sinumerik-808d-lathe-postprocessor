"""Project model (operations, settings) and JSON load/save."""
from __future__ import annotations

import json
from dataclasses import asdict, dataclass, field, fields, is_dataclass
from math import isfinite
from typing import Any, Dict, List, Optional, Tuple, Union, get_type_hints

from post808.contour import ArcEl, Contour, Coord, LineEl, Transition
from post808.tools import Tool


@dataclass
class Blank:
    diameter: float
    length: float
    face_allowance: float = 1.0
    bore_diameter: float = 0.0


@dataclass
class CutData:
    feed: float = 0.2
    vc: Optional[float] = None
    rpm: Optional[int] = None
    coolant: bool = True
    spindle_dir: str = "M3"


@dataclass
class SafeOverride:
    clear_radial: Optional[float] = None
    clear_axial: Optional[float] = None
    enabled: bool = True


@dataclass
class Facing:
    tool_t: int
    cut: CutData
    tool_d: int = 1
    depth: float = 1.0
    x_from: Optional[float] = None
    x_to: Optional[float] = None
    z_final: float = 0.0
    safe: SafeOverride = field(default_factory=SafeOverride)
    kind: str = "facing"


@dataclass
class Roughing:
    tool_t: int
    cut: CutData
    tool_d: int = 1
    side: str = "outer"
    depth: float = 2.0
    allow_x: float = 0.3
    allow_z: float = 0.1
    allow_contour: float = 0.0
    feed_plunge: Optional[float] = None
    dt: float = 0.0
    dam: float = 0.0
    retract: float = 1.0
    output: str = "cycle"
    safe: SafeOverride = field(default_factory=SafeOverride)
    kind: str = "roughing"


@dataclass
class Finishing:
    tool_t: int
    cut: CutData
    tool_d: int = 1
    side: str = "outer"
    range: Optional[Tuple[int, int]] = None
    passes: int = 1
    output: str = "cycle"
    comp: str = "controller"
    allow_undercut: bool = False
    safe: SafeOverride = field(default_factory=SafeOverride)
    kind: str = "finishing"


Operation = Union[Facing, Roughing, Finishing]
_OPS = {"facing": Facing, "roughing": Roughing, "finishing": Finishing}


@dataclass
class MachineSettings:
    max_rpm: int = 4000
    chuck_max_rpm: int = 4000
    max_turn_dia: float = 380.0
    max_turn_len: float = 520.0
    soft_limits: Optional[Tuple[float, float, float, float]] = None  # xmin_dia, xmax_dia, zmin, zmax


@dataclass
class SafeSettings:
    change_x: float = 200.0  # diameter
    change_z: float = 100.0
    clear_radial: float = 2.0
    clear_axial: float = 2.0
    lead_len: float = 2.0


@dataclass
class OutputSettings:
    block_numbers: bool = True
    block_step: int = 10
    eol: str = "\n"
    m6: bool = False
    ascii_comments: bool = True
    work_offset: str = "G54"


@dataclass
class Settings:
    machine: MachineSettings = field(default_factory=MachineSettings)
    safe: SafeSettings = field(default_factory=SafeSettings)
    output: OutputSettings = field(default_factory=OutputSettings)


@dataclass
class Project:
    name: str
    part: str
    blank: Blank
    contour: Contour
    tools: List[Tool]
    operations: List[Operation]
    settings: Settings


def find_tool(project: Project, t: int, d: int) -> Tool:
    for tool in project.tools:
        if tool.t == t and tool.d == d:
            return tool
    raise KeyError("Инструмент T%d D%d не найден в проекте" % (t, d))


def save_project(project: Project, path) -> None:
    data = asdict(project)
    for el, raw in zip(project.contour.elements, data["contour"]["elements"]):
        raw["type"] = "line" if isinstance(el, LineEl) else "arc"
    with open(path, "w", encoding="utf-8") as f:
        json.dump(data, f, ensure_ascii=False, indent=2)


def _coord(d: Optional[Dict[str, Any]]) -> Optional[Coord]:
    return None if d is None else Coord(**d)


def _element(d: Dict[str, Any]) -> Union[LineEl, ArcEl]:
    d = dict(d)
    kind = d.pop("type", None)
    if kind not in ("line", "arc"):
        raise ValueError("неизвестный тип элемента контура: %s" % kind)
    d["after"] = Transition(**d["after"])
    for k in ("z", "x", "cz", "cx"):
        if k in d:
            d[k] = _coord(d[k])
    return LineEl(**d) if kind == "line" else ArcEl(**d)


def _operation(d: Dict[str, Any]) -> Operation:
    d = dict(d)
    cls = _OPS.get(d.get("kind"))
    if cls is None:
        raise ValueError("неизвестный тип операции: %s" % d.get("kind"))
    d["cut"] = CutData(**d["cut"])
    d["safe"] = SafeOverride(**d["safe"])
    if d.get("range") is not None:
        d["range"] = tuple(d["range"])
    return cls(**d)


def nonfinite_fields(obj: Any, path: str = "") -> List[str]:
    """Paths of every NaN/inf number inside the dataclass tree (comparisons with NaN are always False)."""
    if isinstance(obj, float):
        return [] if isfinite(obj) else [path]
    if isinstance(obj, (list, tuple)):
        return [p for i, v in enumerate(obj) for p in nonfinite_fields(v, "%s[%d]" % (path, i))]
    if is_dataclass(obj):
        return [p for f in fields(obj) for p in nonfinite_fields(getattr(obj, f.name), (path + "." if path else "") + f.name)]
    return []


_ENUMS = {"side": ("outer", "inner"), "output": ("cycle", "expanded"), "comp": ("controller", "computed"),
          "spindle_dir": ("M3", "M4"), "x_mode": ("diameter", "radius")}
_KINDS = {"Tool": ("outer", "boring", "groove", "thread", "drill", "partoff"), "Transition": ("none", "chamfer", "round")}


def _bad(path: str, what: str, v: Any):
    raise ValueError("Поле %s: ожидалось %s, получено %r" % (path, what, v))


def _check(v: Any, hint: Any, path: str) -> None:
    """Strict JSON types: bool is not a number, an int field takes only ints, enums take only listed values."""
    origin, args = getattr(hint, "__origin__", None), getattr(hint, "__args__", ())
    if origin is Union:
        if v is None and type(None) in args:
            return
        rest = [a for a in args if a is not type(None)]
        if len(rest) == 1:
            return _check(v, rest[0], path)
        if not is_dataclass(v):
            _bad(path, "объект", v)
        return _check(v, type(v), path)
    if origin in (list, List):
        if not isinstance(v, list):
            _bad(path, "список", v)
        for i, x in enumerate(v):
            _check(x, args[0], "%s[%d]" % (path, i))
    elif origin in (tuple, Tuple):
        if not isinstance(v, tuple) or len(v) != len(args):
            _bad(path, "набор из %d чисел" % len(args), v)
        for i, x in enumerate(v):
            _check(x, args[i], "%s[%d]" % (path, i))
    elif hint is bool:
        if not isinstance(v, bool):
            _bad(path, "true/false", v)
    elif hint is int:
        if not isinstance(v, int) or isinstance(v, bool):
            _bad(path, "целое число", v)
    elif hint is float:
        if not isinstance(v, (int, float)) or isinstance(v, bool):
            _bad(path, "число", v)
    elif hint is str:
        if not isinstance(v, str):
            _bad(path, "строка", v)
    elif is_dataclass(hint):
        if not isinstance(v, hint):
            _bad(path, "объект", v)
        hints = get_type_hints(hint)
        for f in fields(hint):
            _check(getattr(v, f.name), hints[f.name], (path + "." if path else "") + f.name)
            allowed = _KINDS.get(hint.__name__) if f.name == "kind" else _ENUMS.get(f.name)
            if allowed and isinstance(getattr(v, f.name), str) and getattr(v, f.name) not in allowed:
                _bad((path + "." if path else "") + f.name, "одно из %s" % ", ".join(allowed), getattr(v, f.name))


def load_project(path) -> Project:
    project = _load(path)
    _check(project, Project, "")
    return project


def _load(path) -> Project:
    with open(path, encoding="utf-8") as f:
        d = json.load(f)
    c = d["contour"]
    s = d["settings"]
    m = dict(s["machine"])
    if m.get("soft_limits") is not None:
        m["soft_limits"] = tuple(m["soft_limits"])
    return Project(
        d["name"], d["part"], Blank(**d["blank"]),
        Contour(c["start_z"], c["start_x"], [_element(e) for e in c["elements"]], c["x_mode"]),
        [Tool(**t) for t in d["tools"]], [_operation(o) for o in d["operations"]],
        Settings(MachineSettings(**m), SafeSettings(**s["safe"]), OutputSettings(**s["output"])))
