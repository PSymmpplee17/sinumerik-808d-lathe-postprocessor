"""Project model (operations, settings) and JSON load/save."""
from __future__ import annotations

import json
from dataclasses import asdict, dataclass, field
from typing import Any, Dict, List, Optional, Tuple, Union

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


def load_project(path) -> Project:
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
