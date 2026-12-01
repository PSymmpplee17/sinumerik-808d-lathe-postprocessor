import json

import pytest

from post808.contour import Coord, Transition
from post808.model import (CutData, Facing, Finishing, Roughing, find_tool, load_project, save_project)
from tests.conftest import sample_project


def test_project_json_roundtrip(tmp_path):
    p = sample_project()
    p.operations[2].range = (1, 3)
    p.settings.machine.soft_limits = (0.0, 100.0, -50.0, 5.0)
    p.contour.elements[0].after = Transition("chamfer", 1.0)
    p.contour.elements[1].x = Coord(5, True)
    save_project(p, tmp_path / "p.json")
    assert load_project(tmp_path / "p.json") == p
    data = json.loads((tmp_path / "p.json").read_text(encoding="utf-8"))
    assert data["operations"][0]["kind"] == "facing" and data["contour"]["elements"][0]["type"] == "line"


def test_roundtrip_arc_and_none(tmp_path):
    from post808.contour import ArcEl
    p = sample_project()
    p.contour.elements.append(ArcEl(True, z=Coord(-40), x=Coord(30), radius=5))
    save_project(p, tmp_path / "p.json")
    q = load_project(tmp_path / "p.json")
    assert q == p and q.operations[2].range is None and q.settings.machine.soft_limits is None


def test_defaults():
    assert Roughing(1, CutData(), depth=2.0).allow_x == 0.3
    assert Finishing(1, CutData(0.1, vc=200), comp="computed").comp == "computed"
    assert Facing(1, CutData(0.15, vc=180), depth=0.5).kind == "facing"


@pytest.mark.parametrize("edit,text", [
    (lambda d: d["operations"][0].update(kind="x"), "неизвестный тип операции"),
    (lambda d: d["contour"]["elements"][0].update(type="x"), "неизвестный тип элемента контура"),
])
def test_load_rejects_unknown(tmp_path, edit, text):
    f = tmp_path / "p.json"
    save_project(sample_project(), f)
    d = json.loads(f.read_text(encoding="utf-8"))
    edit(d)
    f.write_text(json.dumps(d), encoding="utf-8")
    with pytest.raises(ValueError, match=text):
        load_project(f)


def test_find_tool():
    p = sample_project()
    assert find_tool(p, 2, 1).comment == "finish"
    with pytest.raises(KeyError, match="Инструмент"):
        find_tool(p, 9, 1)
