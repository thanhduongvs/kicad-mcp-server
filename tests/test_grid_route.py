"""Tests for the built-in router: small boards made of shapes, without KiCad."""

import random
import sys
from pathlib import Path
from types import SimpleNamespace

import pytest

sys.path.insert(0, str(Path(__file__).parent.parent / "python"))

from commands.grid_route import (  # noqa: E402
    BLOCK,
    PAD,
    TRACK,
    GridRouteCommands,
    Shape,
    _as_shapes,
    _groups,
    _to_centers,
    _violations,
    natural_width,
    select_nets,
)
from utils.native_tool import native_tool  # noqa: E402
from utils.project_rules import ProjectRules  # noqa: E402
from utils.track_simplify import dist  # noqa: E402

pytestmark = pytest.mark.unit
PROGRAM, WHY = native_tool("grid_router")
needs_compiler = pytest.mark.skipif(PROGRAM is None, reason=WHY)
FRONT, BACK, BOTH = 1, 2, 3


class Bench(GridRouteCommands):
    """The router on a bare rectangle instead of a board file."""

    def __init__(self, width, height, layers=2):
        super().__init__(None)
        self.size, self.count = (width, height), layers

    def _layers(self):
        return list(range(self.count))

    def _rings(self):
        w, h = self.size
        return [[(0.0, 0.0), (w, 0.0), (w, h), (0.0, h)]]


RULES = SimpleNamespace(
    clearance=lambda net: 0.2, value=lambda net, key: 0.25, hole_to_hole=0.25, min_clearance=0.2
)


def pad(net, x, y, layers=FRONT, w=0.6, h=0.6):
    corners = (
        (x - w / 2, y - h / 2),
        (x + w / 2, y - h / 2),
        (x + w / 2, y + h / 2),
        (x - w / 2, y + h / 2),
    )
    return Shape(net, layers, 0.001, 0.2, PAD, 0.0, corners)


def solve(bench, shapes, widths=None, planes=None, first=(), seconds=10):
    options = {
        "rules": RULES,
        "neck": 0.2,
        "via": 0.6,
        "drill": 0.3,
        "clearance": 0.2,
        "widths": widths or {},
        "grid": 0.1,
        "program": PROGRAM,
        "quiet": [],
        "first": set(first),
    }
    nets = sorted({s.net for s in shapes if s.net})
    found = bench._solve(list(shapes), nets, options, planes or {}, seconds, 1)
    every = (1 << bench.count) - 1
    return found, list(shapes) + _as_shapes(found, options, RULES, every)


def joined(shapes, net):
    return len(_groups([s for s in shapes if s.net == net])[1]) == 1


@needs_compiler
def test_crossing_nets():
    """Four nets whose straight lines all cross: some have to change layers."""
    shapes = [pad("A", 2, 2), pad("A", 18, 18), pad("B", 18, 2), pad("B", 2, 18)]
    shapes += [pad("C", 10, 1), pad("C", 10, 19), pad("D", 1, 10), pad("D", 19, 10)]
    found, after = solve(Bench(20, 20), shapes)
    assert found.open == {} and all(joined(after, n) for n in "ABCD")
    assert _violations(after, RULES, 0.2) == []
    for _net, _layer, _width, points in found.tracks:
        for (x0, y0), (x1, y1) in zip(points, points[1:]):
            dx, dy = abs(x1 - x0), abs(y1 - y0)
            assert min(dx, dy, abs(dx - dy)) < 1e-6  # multiples of 45 degrees only


@needs_compiler
def test_a_dense_board_is_complete_and_clean():
    rng = random.Random(3)
    places = [(1.5 + 1.5 * i, 1.5 + 1.5 * j) for i in range(16) for j in range(11)]
    rng.shuffle(places)
    shapes = [pad(f"N{i // 3}", *places[i], rng.choice((FRONT, BACK))) for i in range(66)]
    found, after = solve(Bench(27, 19.5), shapes, seconds=60)
    assert found.open == {}, found.log
    assert all(joined(after, f"N{i}") for i in range(22))
    assert _violations(after, RULES, 0.2) == []


@needs_compiler
def test_a_wide_net_narrows_at_a_small_gap():
    """1 mm of width between pads that leave 0.7 mm."""
    shapes = [pad("P", 2, 5), pad("P", 18, 5)]
    wall = [pad("", 10, y, FRONT, 1, 1.3) for y in (0.75, 2.75, 4.75, 6.75, 8.75)]
    found, after = solve(Bench(20, 10, 1), shapes + wall, widths={"P": 1.0})
    widths = {w for _n, _l, w, _p in found.tracks}
    assert found.open == {} and widths == {1.0, 0.2}
    assert _violations(after, RULES, 0.2) == []


@needs_compiler
def test_a_keep_out_is_gone_around():
    block = Shape("", FRONT, 0.0, 0.0, BLOCK, 0.0, ((8, 0), (12, 0), (12, 15), (8, 15)))
    found, _after = solve(Bench(20, 20, 1), [pad("A", 2, 5), pad("A", 18, 5), block])
    assert found.open == {}
    assert max(y for *_x, points in found.tracks for _px, y in points) > 15


@needs_compiler
def test_a_walled_in_pad_stays_open():
    """Better a gap than a short: and the rest of the net is still routed."""
    block = Shape("", BOTH, 0.0, 0.2, BLOCK, 0.0, ((4, 4), (6, 4), (6, 6), (4, 6)))
    shapes = [pad("A", 5, 5), pad("A", 10, 5), pad("A", 15, 15), block]
    found, after = solve(Bench(20, 20), shapes)
    assert found.open == {"A": 1}
    groups = _groups([s for s in after if s.net == "A"])[1]
    assert len(groups) == 2
    assert _violations([s for s in after if s.kind != BLOCK], RULES, 0.2) == []


@needs_compiler
def test_a_plane_is_reached_by_vias():
    shapes = [pad("GND", x, y) for x in (3, 17) for y in (3, 17)]
    found, _after = solve(Bench(20, 20, 4), shapes, planes={1: "GND"})
    assert found.open == {} and len(found.vias) == 4
    assert all(layer != 1 for _n, layer, _w, _p in found.tracks)


@needs_compiler
def test_tracks_that_are_there_are_used():
    old = Shape("A", FRONT, 0.125, 0.2, TRACK, 0.0, ((2.0, 2.0), (17.0, 2.0)))
    found, after = solve(Bench(20, 10), [pad("A", 2, 2), pad("A", 17, 3), old])
    assert joined(after, "A")
    assert sum(len(p) for *_x, p in found.tracks) <= 4  # a short stub, not a second track


@needs_compiler
def test_tracks_end_at_the_exact_centre_of_a_pad():
    """Also when the centre lies between the points of the router's grid."""
    places = {"A": ((2.03, 2.04), (17.57, 9.02)), "B": ((2.03, 8.96), (17.55, 2.07))}
    shapes = [pad(n, x, y, w=1.6, h=0.5) for n, ends in places.items() for x, y in ends]
    shapes = [s._replace(center=c) for s, c in zip(shapes, places["A"] + places["B"])]
    found, after = solve(Bench(20, 12), shapes)
    found = _to_centers(found, shapes, after[len(shapes) :], RULES, 0.2, 0.2)
    options = {"clearance": 0.2, "via": 0.6, "drill": 0.3}
    after = shapes + _as_shapes(found, options, RULES, BOTH)
    for net, ends in places.items():
        points = [p for n, _l, _w, pts in found.tracks if n == net for p in pts]
        assert all(min(dist(p, c) for p in points) < 1e-6 for c in ends)
        assert joined(after, net)
    assert _violations(after, RULES, 0.2) == []


def test_the_check_after_routing_finds_a_short():
    near = [
        Shape("A", FRONT, 0.1, 0.2, TRACK, 0.0, ((0.0, 0.0), (5.0, 0.0))),
        Shape("B", FRONT, 0.1, 0.2, TRACK, 0.0, ((0.0, 0.39), (5.0, 0.39))),
    ]
    assert _violations(near, RULES, 0.2)
    apart = [near[0], near[1]._replace(pts=((0.0, 0.41), (5.0, 0.41)))]
    assert _violations(apart, RULES, 0.2) == []


def test_groups_join_what_touches():
    shapes = [
        pad("A", 0, 0),
        pad("A", 5, 0),
        pad("A", 5, 9),
        Shape("A", FRONT, 0.1, 0.2, TRACK, 0.0, ((0.0, 0.0), (5.0, 0.0))),
        Shape("A", BACK, 0.1, 0.2, TRACK, 0.0, ((5.0, 9.0), (9.0, 9.0))),
    ]
    _shapes, sizes, group = _groups(shapes)
    assert len(sizes) == 2 and group[0] == group[1] == group[3] != group[2]
    assert group[4] == -1  # on the other side: loose copper that reaches no pad


def test_net_names_and_widths():
    nets = ["/MCU/SDA", "SCL", "P3V3", "P3V3A"]
    assert select_nets(None, nets) == (nets, [])
    assert select_nets(["SDA", "P3V3*", "X"], nets) == (["/MCU/SDA", "P3V3", "P3V3A"], ["X"])
    rules = SimpleNamespace(value=lambda net, key: 0.15)
    widths = {"P3V3*": 0.4, "P3V3A": 0.3}
    assert [natural_width(rules, n, widths, 0.1) for n in nets] == [0.15, 0.15, 0.4, 0.3]
    assert natural_width(rules, "SCL", {}, 0.2) == 0.2  # never below the board minimum


def test_rules_come_from_the_project_file(tmp_path):
    """pcbnew answers 0.2 mm for a board it loaded without its project."""
    (tmp_path / "b.kicad_pro").write_text(
        """{"board": {"design_settings": {"rules": {"min_clearance": 0.1, "min_track_width": 0.12}}},
        "net_settings": {"classes": [
          {"name": "Default", "clearance": 0.15, "track_width": 0.2, "priority": 2147483647},
          {"name": "Power", "clearance": 0.25, "track_width": 0.5, "priority": 0}],
          "netclass_patterns": [{"netclass": "Power", "pattern": "P3V3*"}],
          "netclass_assignments": null}}""",
        encoding="utf-8",
    )
    rules = ProjectRules(SimpleNamespace(GetFileName=lambda: str(tmp_path / "b.kicad_pcb")))
    assert rules.found and rules.min_track == 0.12
    assert rules.clearance("SDA") == 0.15 and rules.clearance("P3V3_LCD") == 0.25
    assert rules.value("P3V3_LCD", "track_width") == 0.5


def test_no_compiler_is_said_plainly(tmp_path, monkeypatch):
    from utils import native_tool as module

    monkeypatch.setenv("KICAD_MCP_CACHE", str(tmp_path))
    monkeypatch.setattr(module.shutil, "which", lambda name: None)
    path, why = module.native_tool("grid_router")
    assert path is None and "sudo apt install gcc" in why
