from post808.contour import Contour, Coord, LineEl
from post808.model import Blank, CutData, Facing, Finishing, Project, Roughing, Settings
from post808.tools import Tool


def sample_project() -> Project:
    """Small shared project; import: from tests.conftest import sample_project."""
    c = lambda v: Coord(v)  # noqa: E731
    contour = Contour(0.0, 0.0, [LineEl(x=c(20)), LineEl(z=c(-20)), LineEl(x=c(30)), LineEl(z=c(-35))])
    tools = [Tool(1, 1, "outer", 0.8, 3), Tool(2, 1, "outer", 0.4, 3, comment="finish")]
    ops = [Facing(1, CutData(0.15, vc=180)), Roughing(1, CutData(0.25, vc=200)),
           Finishing(2, CutData(0.1, vc=220))]
    return Project("TEST", "PART1", Blank(32, 60), contour, tools, ops, Settings())


def expanded_project() -> Project:
    """sample_project with every Roughing/Finishing in expanded output and computed compensation."""
    p = sample_project()
    for op in p.operations:
        if op.kind in ("roughing", "finishing"):
            op.output = "expanded"
        if op.kind == "finishing":
            op.comp = "computed"
    return p
