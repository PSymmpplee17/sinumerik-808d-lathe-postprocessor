from math import radians, tan

from post808.geometry import Line, Point
from post808.tools import Tool

T3 = Tool(1, 1, "outer", 0.8, 3)
CNMG = Tool(1, 1, "outer", 0.8, 3, 80, 95)  # descent limit 3 deg
VBMT = Tool(2, 1, "outer", 0.4, 3, 35, 93)  # descent limit 50 deg

# Normalized: z from face to chuck, x is radius. Dia 20 L20, then dia 30 L15.
STEPPED = [
    Line(Point(0, 10), Point(-20, 10)),
    Line(Point(-20, 10), Point(-20, 15)),
    Line(Point(-20, 15), Point(-35, 15)),
]

# On dia 20: groove depth 2 with 30 deg walls.
_W = 2 / tan(radians(30))
VGROOVE = [
    Line(Point(0, 10), Point(-10, 10)),
    Line(Point(-10, 10), Point(-10 - _W, 8)),
    Line(Point(-10 - _W, 8), Point(-10 - 2 * _W, 10)),
    Line(Point(-10 - 2 * _W, 10), Point(-25, 10)),
]

from post808.model import CutData  # noqa: E402

CUT = CutData(0.1, vc=200)
T_BORE = Tool(4, 1, "boring", 0.4, 2)
# True coordinates (x = radius), hole dia 20 in blank dia 60: chamfer on dia 30, dia 30 to z=-15, step to dia 24 to z=-25.
BORE_PROFILE = [
    Line(Point(0, 16), Point(-1, 15)),
    Line(Point(-1, 15), Point(-15, 15)),
    Line(Point(-15, 15), Point(-15, 12)),
    Line(Point(-15, 12), Point(-25, 12)),
]
