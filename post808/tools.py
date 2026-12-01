"""Tool model and cutting-edge position codes (SINUMERIK ch2 p.85)."""
from __future__ import annotations

import json
from dataclasses import asdict, dataclass, replace
from typing import Dict, List, Tuple


@dataclass
class Tool:
    t: int
    d: int
    kind: str  # outer|boring|groove|thread|drill|partoff
    nose_radius: float
    edge_pos: int
    insert_angle: float = 80.0
    approach_angle: float = 95.0
    width: float = 0.0
    max_rpm: int = 4000
    comment: str = ""


# P relative to nose centre S, in nose radii, as (dz, dx)
EDGE_OFFSETS: Dict[int, Tuple[int, int]] = {
    1: (1, 1), 2: (-1, 1), 3: (-1, -1), 4: (1, -1),
    5: (1, 0), 6: (0, 1), 7: (-1, 0), 8: (0, -1), 9: (0, 0),
}
_MIRROR = {1: 4, 4: 1, 2: 3, 3: 2, 6: 8, 8: 6}


def edge_offset(edge_pos: int, r: float) -> Tuple[float, float]:
    dz, dx = EDGE_OFFSETS[edge_pos]
    return (dz * r, dx * r)


def mirror_edge_pos(e: int) -> int:
    return _MIRROR.get(e, e)


def descend_limit_deg(tool: Tool) -> float:
    return max(0.0, 180 - tool.approach_angle - tool.insert_angle - 2)


def load_tools(path) -> List[Tool]:
    with open(path, encoding="utf-8") as f:
        return [Tool(**d) for d in json.load(f)]


def save_tools(path, tools: List[Tool]) -> None:
    with open(path, "w", encoding="utf-8") as f:
        json.dump([asdict(t) for t in tools], f, ensure_ascii=False, indent=2)


def normalize_tool(tool: Tool, side: str) -> Tool:
    return replace(tool, edge_pos=mirror_edge_pos(tool.edge_pos)) if side == "inner" else tool
