"""Regenerate examples/*.json and examples/out/*.MPF (fixed date, byte-exact). Run from the repo root: python -m examples.make_examples"""
from datetime import date
from pathlib import Path

from post808.contour import Contour, Coord, LineEl, Transition
from post808.model import Blank, CutData, Facing, Finishing, Project, Roughing, Settings, save_project
from post808.post_siemens import render_program
from post808.tools import Tool

HERE = Path(__file__).resolve().parent


def make(name, rough_out, fin_out, comp="controller", work_offset="G54"):
    c = lambda v: Coord(v)  # noqa: E731
    contour = Contour(0.0, 0.0, [
        LineEl(x=c(30), after=Transition("chamfer", 1)),
        LineEl(z=c(-20), after=Transition("round", 2)),
        LineEl(x=c(36)), LineEl(z=c(-35))])
    tools = [Tool(1, 1, "outer", 0.8, 3, 80, 95, comment="CNMG R0.8"),
             Tool(2, 1, "outer", 0.4, 3, 35, 93, comment="VBMT R0.4")]
    ops = [Facing(1, CutData(0.15, vc=180), depth=1.0),
           Roughing(1, CutData(0.25, vc=180), depth=2.0, allow_x=0.3, allow_z=0.1, output=rough_out),
           Finishing(2, CutData(0.1, vc=220), output=fin_out, comp=comp)]
    s = Settings()
    s.output.work_offset = work_offset
    return Project(name, "TEST", Blank(40, 80, 1.0), contour, tools, ops, s)


PROJECTS = {
    "test1_air": make("TEST1_AIR", "cycle", "cycle", work_offset="G55"),
    "test2_rough_finish_cycle": make("TEST2_CYCLE", "cycle", "cycle"),
    "test2_rough_finish_expanded": make("TEST2_EXPANDED", "expanded", "expanded", comp="computed"),
    "test3_comp_controller": make("TEST3_CONTROLLER", "cycle", "expanded", comp="controller"),
    "test3_comp_computed": make("TEST3_COMPUTED", "cycle", "expanded", comp="computed"),
}

if __name__ == "__main__":
    (HERE / "out").mkdir(exist_ok=True)
    for fn, p in PROJECTS.items():
        save_project(p, HERE / (fn + ".json"))
        res = render_program(p, today=date(2026, 12, 2))
        assert res.ok, (fn, res.issues)
        with open(HERE / "out" / (p.name + ".MPF"), "w", encoding="ascii", newline="") as f:
            f.write(res.text)
