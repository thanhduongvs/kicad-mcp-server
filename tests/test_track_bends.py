"""Tests for 45 degree turns: utils.track_bends and the path chooser."""

import math
import sys
from pathlib import Path
from unittest.mock import MagicMock, patch

import pytest

sys.path.insert(0, str(Path(__file__).parent.parent / "python"))

from commands import track_path  # noqa: E402
from utils.track_bends import SHAPES, beside, bends, shape_error  # noqa: E402
from utils.track_simplify import Item, Seg, Simplifier, pt_seg  # noqa: E402

pytestmark = pytest.mark.unit

F = ("F.Cu",)


def angles(path):
    return [math.degrees(math.atan2(q[1] - p[1], q[0] - p[0])) for p, q in zip(path, path[1:])]


def turns(path):
    a = angles(path)
    return [abs((v - u + 180) % 360 - 180) for u, v in zip(a, a[1:])]


@pytest.mark.parametrize("end", [(10, 4), (10, -4), (-10, 4), (-4, -10), (4, 10)])
def test_every_bend_turns_by_45_degrees(end):
    shapes = dict(bends((0, 0), end))
    assert list(shapes) == ["straight_first", "diagonal_first", "both_ends", "direct"]
    for name, path in shapes.items():
        assert (path[0], path[-1]) == ((0, 0), end)
        assert turns(path) == pytest.approx([45] * (len(path) - 2))
        if name != "direct":
            assert all(a % 45 == pytest.approx(0, abs=1e-6) for a in angles(path))


@pytest.mark.parametrize("end", [(10, 0), (0, -3), (5, 5), (-5, 5), (10, 0.1), (5, 4.9)])
def test_points_in_line_give_one_segment(end):
    # the last two would need a segment under 0.3 mm
    assert bends((0, 0), end) == [("direct", [(0, 0), end])]


def test_a_named_shape_is_the_only_one_offered():
    assert [n for n, _ in bends((0, 0), (10, 4), "diagonal_first")] == ["diagonal_first"]
    assert bends((0, 0), (10, 4), "direct") == [("direct", [(0, 0), (10, 4)])]
    # no room for both ends to be straight
    assert [n for n, _ in bends((0, 0), (4.5, 4), "both_ends")] == ["straight_first"]


def test_shape_error():
    assert all(shape_error(s) is None for s in SHAPES)
    assert "diagonal" in shape_error("diagonal")["errorDetails"]


@pytest.mark.parametrize("offset", [0.2, -0.2])
def test_a_pair_keeps_its_gap_through_the_bend(offset):
    path = bends((0, 0), (10, 4))[0][1]
    side = beside(path, offset)
    assert side[0] == (0, offset)  # right of the path, with y down
    for p in side:
        assert min(pt_seg(p, a, b) for a, b in zip(path, path[1:])) >= abs(offset) - 1e-6
    assert turns(side) == pytest.approx([45])


def choose(segs, items, start=(0, 0), end=(10, 4), shape="auto", tracks=(("A", 0.0),)):
    work = Simplifier(segs, items, lambda net: 0.15)
    with patch.object(track_path, "TrackCleanupCommands") as commands:
        commands.return_value.around.return_value = work
        return track_path.choose_path(MagicMock(), start, end, "F.Cu", 0.2, list(tracks), shape)


def block(x, y, net="B"):
    pts = ((x - 0.3, y - 0.3), (x + 0.3, y - 0.3), (x + 0.3, y + 0.3), (x - 0.3, y + 0.3))
    return Item(net, F, pts, 0.0, 0.15, "pad", (x, y))


def test_the_shape_that_clears_other_copper_is_chosen():
    assert choose([], [])["shape"] == "straight_first"
    assert choose([], [block(5, 0)])["shape"] == "diagonal_first"
    assert choose([], [block(5.8, 0), block(4.2, 4)])["shape"] == "both_ends"
    found = choose([], [block(5.8, 0), block(4.2, 4), block(5, 2.8)])
    assert found["shape"] == "direct"
    assert found["warnings"] == []


def test_copper_in_the_way_is_named():
    found = choose([], [block(5, 0)], shape="straight_first")
    assert found["shape"] == "straight_first"
    assert found["warnings"] == ["Too close to other copper: B"]
    assert choose([], [block(5, 0, net="A")], shape="straight_first")["warnings"] == []


def test_the_next_trace_does_not_leave_at_a_square_corner():
    before = [Seg("s", "A", "F.Cu", (0, -5), (0, 0), 0.2)]
    found = choose(before, [])
    assert found["shape"] == "diagonal_first"
    assert found["warnings"] == []
    # dead ahead at 90 degrees there is no choice, so the reply says so
    assert "square corner at (0.000, 0.000)" in choose(before, [], end=(10, 0))["warnings"][0]
    # with no way to avoid a corner, a square one beats a sharper one
    back = [Seg("s", "A", "F.Cu", (-3, -3), (0, 0), 0.2)]
    assert choose(back, [], end=(2, -2.5))["shape"] == "diagonal_first"
    # a pad under the corner hides it
    assert choose(before, [block(0, 0, net="A")])["shape"] == "straight_first"


def test_an_unreadable_board_still_gives_a_path():
    with patch.object(track_path, "TrackCleanupCommands", side_effect=RuntimeError("no board")):
        found = track_path.choose_path(None, (0, 0), (10, 4), "F.Cu", 0.2, [("A", 0.0)])
    assert found["shape"] == "straight_first"
    assert len(found["paths"][0]) == 3
    assert "Not checked" in found["warnings"][0]


def test_ipc_route_trace_draws_the_bend():
    from kicad_interface import KiCADInterface

    iface = KiCADInterface.__new__(KiCADInterface)
    iface.ipc_board_api = MagicMock()
    iface.ipc_board_api.add_track.return_value = True
    request = {"start": {"x": 0, "y": 0}, "end": {"x": 10, "y": 4}, "net": "A"}

    result = iface._ipc_route_trace(request)
    drawn = [
        ((c["start_x"], c["start_y"]), (c["end_x"], c["end_y"]))
        for _, c in iface.ipc_board_api.add_track.call_args_list
    ]
    assert drawn == [((0, 0), (6, 0)), ((6, 0), (10, 4))]
    assert result["trace"]["shape"] == "straight_first"

    iface.ipc_board_api.add_track.reset_mock()
    iface._ipc_route_trace({**request, "shape": "direct"})
    assert iface.ipc_board_api.add_track.call_count == 1
    assert iface._ipc_route_trace({**request, "shape": "round"})["success"] is False
