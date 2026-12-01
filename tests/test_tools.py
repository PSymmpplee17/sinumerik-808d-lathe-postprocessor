from pytest import approx

from post808.tools import (Tool, descend_limit_deg, edge_offset, load_tools, mirror_edge_pos,
                           normalize_tool, save_tools)


def test_edge_table_matches_ch2_p85():
    assert edge_offset(3, 0.8) == (-0.8, -0.8) and edge_offset(2, 1) == (-1, 1) and edge_offset(9, 1) == (0, 0)


def test_mirror_edge_pos():
    assert [mirror_edge_pos(i) for i in range(1, 10)] == [4, 3, 2, 1, 5, 8, 7, 6, 9]


def test_descend_limit_cnmg():
    assert descend_limit_deg(Tool(1, 1, "outer", 0.8, 3, 80, 95)) == 3.0


def test_descend_limit_never_negative():
    assert descend_limit_deg(Tool(1, 1, "outer", 0.8, 3, 90, 95)) == 0.0


def test_normalize_tool_inner_mirrors_edge():
    t = Tool(1, 1, "boring", 0.4, 2)
    assert normalize_tool(t, "inner").edge_pos == 3 and t.edge_pos == 2
    assert normalize_tool(t, "outer") is t


def test_tools_json_roundtrip(tmp_path):
    tools = [Tool(1, 1, "outer", 0.8, 3, comment="CNMG"), Tool(2, 2, "groove", 0.2, 8, width=3.0, max_rpm=3000)]
    p = tmp_path / "tools.json"
    save_tools(p, tools)
    assert load_tools(p) == tools
