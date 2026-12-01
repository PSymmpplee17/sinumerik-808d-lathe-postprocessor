from post808.geometry import Arc, Line, Point
from post808.shadow import reachable_profile
from tests.fixtures import CNMG, STEPPED, VBMT, VGROOVE


def _zs_descend(prof):
    return all(e.b.z <= e.a.z + 1e-9 for e in prof)


def test_monotone_profile_unchanged():
    prof, ch = reachable_profile(STEPPED, CNMG, False)
    assert not ch and prof == STEPPED


def test_convex_arc_unchanged():
    arc = Arc(Point(-10, 10), Point(-12, 12), Point(-10, 12), True)
    prof, ch = reachable_profile([Line(Point(0, 10), Point(-10, 10)), arc], CNMG, False)
    assert not ch and prof[1] is arc


def test_v_groove_shadowed_for_cnmg():
    prof, ch = reachable_profile(VGROOVE, CNMG, True)
    assert ch and min(e.a.x for e in prof) > 9.5
    assert prof[0].a.z == 0 and abs(prof[-1].b.z + 25) < 1e-9 and _zs_descend(prof)


def test_v_groove_reachable_for_vbmt_with_pockets():
    prof, ch = reachable_profile(VGROOVE, VBMT, True)
    assert not ch and prof == VGROOVE


def test_pocket_bridged_without_pockets():
    prof, ch = reachable_profile(VGROOVE, VBMT, False)
    assert ch and all(e.b.x >= e.a.x - 1e-9 for e in prof)
    assert min(e.a.x for e in prof) == 10


def test_overhang_bridged_vertically():
    p = [Line(Point(0, 10), Point(-10, 10)), Line(Point(-10, 10), Point(-5, 12)),
         Line(Point(-5, 12), Point(-20, 12))]
    prof, ch = reachable_profile(p, CNMG, True)
    assert ch and prof == [Line(Point(0, 10), Point(-5, 10)), Line(Point(-5, 10), Point(-5, 12)),
                           Line(Point(-5, 12), Point(-20, 12))]


def test_overhang_arc_changed_and_monotone_z():
    arc = Arc(Point(-10, 10), Point(-10, 14), Point(-10, 12), True)  # bulges to -12, ends moving +z
    prof, ch = reachable_profile([Line(Point(0, 10), Point(-10, 10)), arc], CNMG, True)
    assert ch and _zs_descend(prof) and abs(prof[-1].b.z + 10) < 1e-9
