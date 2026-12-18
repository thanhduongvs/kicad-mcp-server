"""Tests for the placement rules: spacing, round coordinates, and sides."""

import math
import sys
from pathlib import Path
from unittest.mock import MagicMock

import pytest

sys.path.insert(0, str(Path(__file__).parent.parent / "python"))

from utils.place_spread import Keepout, Part, Spreader, gap, is_ground, turn  # noqa: E402
from utils.placement_rules import default_grid, default_spacing, snap_position  # noqa: E402

pytestmark = pytest.mark.unit

BOARD = [[(0, 0), (40, 0), (40, 30), (0, 30)]]


def chip(ref, x, y, nets=("SIG", "GND"), side="B", movable=True, angle=0.0):
    """An 0603: 2.4 x 1.0 mm courtyard."""
    return Part(
        ref,
        side,
        x,
        y,
        angle,
        (-1.2, -0.5, 1.2, 0.5),
        [(nets[0], -0.7, 0.0), (nets[1], 0.7, 0.0)],
        movable,
    )


def ic(ref, x, y, nets, side="F", half=3.0):
    """Pins along the top edge, 1 mm apart."""
    pads = [(n, i - (len(nets) - 1) / 2, -half) for i, n in enumerate(nets)]
    return Part(ref, side, x, y, 0.0, (-half, -half, half, half), pads)


def spread(parts, outline=BOARD, keepouts=(), **options):
    options.setdefault("rounds", 40)
    work = Spreader(parts, outline, keepouts, **options)
    return work, work.run()


def on_grid(v, grid=0.1):
    return abs(v / grid - round(v / grid)) < 1e-6


def crowd(n=12):
    rail = ["VCC", "GND"]
    return [chip(f"C{i}", 10.03 + 2.45 * (i % 4), 10.07 + 1.1 * (i // 4), rail) for i in range(n)]


def test_crowded_parts_get_their_spacing_on_the_grid():
    work, result = spread(crowd())
    assert result["before"]["pairsUnderSpacing"] > 0
    assert result["after"]["pairsUnderSpacing"] == 0
    assert result["after"]["minGapMm"] >= 1.0
    assert result["tight"] == []
    assert all(on_grid(x) and on_grid(y) for x, y, _a in result["poses"].values())


def test_spacing_and_grid_can_be_chosen():
    _, result = spread(crowd(), spacing=0.5, grid=0.25)
    assert result["after"]["minGapMm"] >= 0.5
    assert all(on_grid(x, 0.25) and on_grid(y, 0.25) for x, y, _a in result["poses"].values())


def test_fixed_parts_stay():
    parts = crowd(8) + [chip("R9", 12, 11, movable=False)]
    work, result = spread(parts)
    assert "R9" not in result["poses"]
    assert work.pose["R9"] == (12, 11, 0.0)
    assert result["after"]["pairsUnderSpacing"] == 0


def test_a_capacitor_stays_at_its_pin():
    # U1 pin 1 is at (17.5, 12); C1 starts close to it among other parts
    u1 = ic("U1", 20, 15, ["VCC", "A", "B", "C", "D", "GND"])
    parts = [u1, chip("C1", 17.6, 11.0, ("VCC", "GND"))]
    parts += [chip(f"R{i}", 17.6 + 0.3 * i, 11.2 + 0.4 * i, (f"N{i}", f"M{i}")) for i in range(6)]
    work, result = spread(parts)
    assert work.tethers["C1"] == [(0, "U1", 0)]
    pin, pad = work.pad_at("U1", 0), work.pad_at("C1", 0)
    assert math.dist(pin, pad) < 2.5
    assert result["after"]["pairsUnderSpacing"] == 0


def test_a_part_may_lie_under_one_on_the_other_side():
    _, result = spread([ic("U1", 20, 15, ["A", "B", "C"]), chip("C1", 20, 15, ("X", "Y"))])
    assert result["poses"]["C1"][:2] == (20, 15)


def test_drilled_pads_block_both_sides():
    j1 = Part("J1", "F", 20, 15, 0.0, (-2, -2, 2, 2), [], False, [(-1, -1, 1, 1)])
    work, _ = spread([j1, chip("C1", 20, 15, ("X", "Y"))])
    assert gap(work.box_at("C1"), (19, 14, 21, 16)) >= Spreader.HOLE_GAP - 1e-6


def test_keepouts_and_the_outline_are_respected():
    cut = [[(5, 0), (40, 0), (40, 30), (0, 30), (0, 5)]]  # a cut corner at the top left
    area = Keepout("B", [(10, 10), (30, 20)], 0.1)
    parts = [chip("C1", 1.5, 1.0, ("X", "Y")), chip("C2", 20, 15, ("Z", "W"))]
    work, _ = spread(parts, outline=cut, keepouts=[area])
    x0, y0, x1, y1 = work.box_at("C1")
    assert x0 + y0 >= 5 + 0.5 * math.sqrt(2) - 1e-6
    assert gap(work.box_at("C2"), (10, 10, 30, 20)) >= 0.1 - 1e-6


def test_a_board_that_is_spread_already_stays_as_it_is():
    """A second run moved nearly every part of a board that needed nothing."""
    parts = [chip(f"R{i}", 5 + 4 * (i % 6), 5 + 4 * (i // 6)) for i in range(18)]
    assert spread(parts)[1]["poses"] == {p.ref: (p.x, p.y, p.angle) for p in parts}
    late = chip("C9", 9.3, 5.2)  # put down on top of R1
    poses = spread(parts + [late])[1]["poses"]
    moved = {p.ref for p in parts + [late] if poses[p.ref] != (p.x, p.y, p.angle)}
    assert moved and moved <= {"C9", "R1"}


def test_no_room_is_reported_not_hidden():
    _, result = spread(crowd(6), outline=[[(9, 9), (17, 9), (17, 13), (9, 13)]], edge=0.1)
    assert result["tight"]
    assert all(g < 1.0 for _a, _b, g in result["tight"])


def test_the_same_board_gives_the_same_answer():
    assert spread(crowd())[1]["poses"] == spread(crowd())[1]["poses"]


def test_ground_names():
    assert all(map(is_ground, ["GND", "AGND", "/Audio/DGND", "VSS", "GND_PWR"]))
    assert not any(map(is_ground, ["VCC", "SIGNAL", "LEGEND", "P3V3"]))


def test_turn_is_kicads():
    assert turn(1, 0, 90) == pytest.approx((0, -1))


# --- rounding of single positions ------------------------------------------


def test_positions_in_mm_are_rounded(monkeypatch):
    monkeypatch.delenv("KICAD_PLACEMENT_GRID_MM", raising=False)
    position, asked = snap_position({"x": 40.93, "y": 7.5, "unit": "mm"})
    assert position == {"x": 40.9, "y": 7.5, "unit": "mm"}
    assert asked["x"] == 40.93
    assert snap_position({"x": 40.9, "y": 60.0, "unit": "mm"})[1] is None


def test_positions_are_kept_on_request_and_in_mil():
    exact = {"x": 159.642, "y": 73.801, "unit": "mm"}
    assert snap_position(exact, 0) == (exact, None)
    mil = {"x": 1005, "y": 333, "unit": "mil"}
    assert snap_position(mil) == (mil, None)


def test_rules_come_from_the_environment(monkeypatch):
    monkeypatch.setenv("KICAD_PLACEMENT_GRID_MM", "0.25")
    monkeypatch.setenv("KICAD_PLACEMENT_SPACING_MM", "not a number")
    assert (default_grid(), default_spacing()) == (0.25, 1.0)


# --- commands ----------------------------------------------------------------


def commands(boxes):
    """ComponentCommands on a fake board: {ref: (box, side)}."""
    from commands.component import ComponentCommands

    cmd = ComponentCommands.__new__(ComponentCommands)
    fps = {}
    for ref, (box, side) in boxes.items():
        fp = MagicMock()
        fp.GetReference.return_value = ref
        fp.side, fp.box = side, box
        fps[ref] = fp
    cmd.board = MagicMock()
    cmd.board.GetFootprints.return_value = list(fps.values())
    cmd.board.FindFootprintByReference.side_effect = fps.get
    cmd._footprint_courtyard_bbox = lambda fp, _pos: fp.box
    cmd._footprint_courtyard_outline_boxes = lambda fp, _pos: None
    cmd._courtyard_sides = lambda fp: fp.side
    cmd._resolve_outline_bbox = lambda _o: None
    return cmd


def test_opposite_sides_do_not_overlap():
    cmd = commands(
        {"U1": ((0, 0, 8, 8), "F"), "C1": ((3, 3, 5, 4), "B"), "C2": ((7, 3, 9, 4), "F")}
    )
    found = cmd.check_courtyard_overlaps({"include_boundary": False})
    assert [(o["a"], o["b"]) for o in found["overlaps"]] == [("C2", "U1")]


def test_move_component_rounds_and_names_close_neighbours(monkeypatch):
    import pcbnew

    monkeypatch.setattr(pcbnew, "VECTOR2I", lambda x, y: (x, y))
    cmd = commands(
        {"C1": ((0, 0, 2, 1), "F"), "C2": ((2.4, 0, 4, 1), "F"), "C3": ((0, 0, 1, 1), "B")}
    )
    reply = cmd.move_component({"reference": "C1", "position": {"x": 8.2, "y": 7.53, "unit": "mm"}})
    assert reply["success"] is True
    cmd.board.FindFootprintByReference("C1").SetPosition.assert_called_once_with((8200000, 7500000))
    assert reply["component"]["position"]["y"] == 7.5
    assert reply["snappedFrom"] == {"x": 8.2, "y": 7.53}
    assert reply["closerThanSpacing"] == [{"a": "C1", "b": "C2", "gapMm": 0.4}]


def test_align_components_reads_the_names_its_schemas_use(monkeypatch):
    cmd = commands({"C1": ((0, 0, 2, 1), "F"), "C2": ((5, 5, 7, 6), "F")})
    seen = {}
    monkeypatch.setattr(
        cmd,
        "_align_components_vertically",
        lambda parts, how, pitch: seen.update(n=len(parts), how=how, pitch=pitch),
        raising=False,
    )
    cmd.align_components(
        {"references": ["C1", "C2"], "alignmentType": "vertical", "spacing": 2.5, "grid": 0}
    )
    assert seen == {"n": 2, "how": "spacing", "pitch": 2.5}


def test_ipc_move_component_rounds():
    from kicad_interface import KiCADInterface

    iface = KiCADInterface.__new__(KiCADInterface)
    iface.ipc_board_api = MagicMock()
    iface.ipc_board_api.move_component.return_value = True
    reply = iface._ipc_move_component({"reference": "R1", "position": {"x": 40.93, "y": 7.5}})
    _, sent = iface.ipc_board_api.move_component.call_args
    assert (sent["x"], sent["y"]) == (40.9, 7.5)
    assert reply["snappedFrom"] == {"x": 40.93, "y": 7.5}
