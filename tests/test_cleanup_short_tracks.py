"""Tests for utils.track_simplify, the geometry behind cleanup_short_tracks."""

import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).parent.parent / "python"))

from utils.track_simplify import Item, Seg, Simplifier, dist, seg_shape  # noqa: E402

CLEAR = 0.15
F = ("F.Cu",)


def pad(net, x, y, w=0.6, h=1.0):
    a, b = w / 2, h / 2
    pts = ((x - a, y - b), (x + a, y - b), (x + a, y + b), (x - a, y + b))
    return Item(net, F, pts, 0.0, CLEAR, "pad", (x, y))


def via(net, x, y, key="v", movable=True):
    return Item(net, ("F.Cu", "B.Cu"), ((x, y),), 0.3, CLEAR, "via", id=key, movable=movable)


def track(net, pts, width=0.2, layer="F.Cu", fixed=False):
    return [
        Seg(f"{net}{layer}{i}{pts[0]}", net, layer, a, b, width, fixed)
        for i, (a, b) in enumerate(zip(pts, pts[1:]))
    ]


def solve(segs, items, **options):
    work = Simplifier(segs, items, lambda net: CLEAR, **options)
    return work, work.run()


def copper(work, net):
    return [s for s in work.segs[net]]


JOGGED = [(3, 5), (5, 5), (5.05, 5.05), (5.1, 5.05), (5.15, 5.1), (8, 5.1), (11.9, 9), (20, 9)]


@pytest.mark.unit
class TestSimplify:
    def test_jogs_become_long_segments(self):
        work, result = solve(track("A", JOGGED), [pad("A", 3, 5), pad("A", 20, 9)])
        assert result["summary"]["shortBefore"] == 3
        assert result["summary"]["shortAfter"] == 0
        assert len(copper(work, "A")) <= 3

    def test_pads_stay_connected(self):
        pads = [pad("A", 3, 5), pad("A", 20, 9)]
        work, _ = solve(track("A", JOGGED), pads)
        for p in pads:
            assert any(seg_shape(s.a, s.b, p.pts) <= 1e-6 for s in copper(work, "A"))

    def test_needed_jog_around_a_fixed_obstacle_keeps_clearance(self):
        # the pad of B leaves no straight way through
        path = [(0, 0), (4.9, 0), (5, 0.1), (6, 0.1), (6.1, 0), (11, 0)]
        wall = pad("B", 5.5, -0.65, 0.6, 1.0)
        work, _ = solve(track("A", path), [pad("A", 0, 0), pad("A", 11, 0), wall])
        for s in copper(work, "A"):
            assert seg_shape(s.a, s.b, wall.pts) >= 0.1 + CLEAR - 1e-5

    def test_branch_point_is_kept(self):
        branch = track("A", [(8, 5.1), (8, 8)], layer="F.Cu")
        pads = [pad("A", 3, 5), pad("A", 20, 9), pad("A", 8, 8)]
        work, result = solve(track("A", JOGGED) + branch, pads)
        assert work._pieces("A", work.segs["A"]) == 1
        assert result["restored"] == []

    def test_square_corner_is_cut(self):
        path = [(0, 0), (6, 0), (6, 5)]
        pads = [pad("A", 0, 0), pad("A", 6, 5)]
        work, result = solve(track("A", path), pads)
        assert result["summary"]["squareCornersBefore"] == 1
        assert result["summary"]["squareCornersAfter"] == 0
        assert work._pieces("A", work.segs["A"]) == 1
        _, kept = solve(track("A", path), pads, corners=False)
        assert kept["nets"] == {}

    def test_square_corner_is_cut_small_when_room_is_tight(self):
        # only a cut under about 1 mm misses the pad inside the corner
        inside = pad("B", 4.7, 1.3, 0.6, 0.6)
        path = [(0, 0), (6, 0), (6, 5)]
        work, result = solve(track("A", path), [pad("A", 0, 0), pad("A", 6, 5), inside])
        assert result["summary"]["squareCornersAfter"] == 0
        for s in copper(work, "A"):
            assert seg_shape(s.a, s.b, inside.pts) >= 0.1 + CLEAR - 1e-5

    def test_square_corner_on_a_pad_is_left(self):
        path = [(0, 0), (6, 0), (6, 5)]
        pads = [pad("A", 0, 0), pad("A", 6, 0), pad("A", 6, 5)]
        _, result = solve(track("A", path), pads)
        assert result["summary"]["squareCornersBefore"] == 0

    def test_locked_tracks_do_not_move(self):
        segs = track("A", JOGGED, fixed=True)
        work, result = solve(segs, [pad("A", 3, 5), pad("A", 20, 9)])
        assert result["nets"] == {}
        assert set(work.segs["A"]) == set(segs)

    def test_keepout_is_respected(self):
        zone = Item(None, F, ((6, 5.25), (7.5, 5.25), (7.5, 8), (6, 8)), 0.0, 0.0, "keepout")
        work, _ = solve(track("A", JOGGED), [pad("A", 3, 5), pad("A", 20, 9), zone])
        for s in copper(work, "A"):
            assert seg_shape(s.a, s.b, zone.pts) >= 0.1 - 1e-5 or dist(s.a, s.b) == 0

    def test_only_named_nets_change(self):
        segs = track("A", JOGGED) + track("B", [(x, y + 8) for x, y in JOGGED])
        pads = [pad(n, x, y + d) for n, d in (("A", 0), ("B", 8)) for x, y in ((3, 5), (20, 9))]
        _work, result = solve(segs, pads, nets=["B"])
        assert set(result["nets"]) == {"B"}

    def test_short_wide_stub_takes_the_narrow_width(self):
        segs = track("A", [(0, 0), (5, 0)], 0.2) + track("A", [(5, 0), (5.3, 0)], 0.4)
        work, _ = solve(segs, [pad("A", 0, 0), via("A", 5.3, 0)])
        assert {s.width for s in copper(work, "A")} == {0.2}


def reaches(work, net, at):
    return any(seg_shape(s.a, s.b, (at,)) <= 1e-6 for s in copper(work, net))


@pytest.mark.unit
class TestPadCentres:
    def test_ends_off_the_centre_are_led_to_it(self):
        pads = [pad("A", 0, 0), pad("A", 10, 3)]
        path = [(0.2, 0.35), (7.4, 0.35), (9.85, 2.8)]
        work, result = solve(track("A", path), pads)
        assert reaches(work, "A", (0, 0)) and reaches(work, "A", (10, 3))
        assert result["summary"]["padsOffCenterBefore"] == 2
        assert result["summary"]["padsOffCenterAfter"] == 0

    def test_centred_ends_stay(self):
        path = [(0, 0), (0.1, 0.1), (5, 0.1), (5.1, 0), (10, 0)]
        work, _ = solve(track("A", path), [pad("A", 0, 0), pad("A", 10, 0)])
        assert reaches(work, "A", (0, 0)) and reaches(work, "A", (10, 0))

    def test_tracks_that_meet_off_centre_all_move(self):
        meet = (0.2, 0.3)
        segs = track("A", [meet, (5, 0.3)]) + track("A", [meet, (0.2, 5)])
        pads = [pad("A", 0, 0), pad("A", 5, 0.3), pad("A", 0.2, 5)]
        work, _ = solve(segs, pads)
        assert all(reaches(work, "A", p.center) for p in pads)
        assert work._pieces("A", work.segs["A"]) == 1

    def test_a_track_across_a_pad_passes_its_centre(self):
        pads = [pad("A", 0, 0.3), pad("A", 5, 0), pad("A", 10, 0.3)]
        work, _ = solve(track("A", [(0, 0.3), (10, 0.3)]), pads)
        assert all(reaches(work, "A", p.center) for p in pads)

    def test_no_room_leaves_the_track_and_says_so(self):
        # something without a net lies on the centre of the pad
        block = Item(None, F, ((-0.1, -0.1), (0.1, -0.1), (0.1, 0.1), (-0.1, 0.1)), 0, 0, "copper")
        segs = track("A", [(0, 0.45), (5, 0.45)])
        work, result = solve(segs, [pad("A", 0, 0), pad("A", 5, 0.45), block])
        assert [at for _n, _l, at in result["offCenter"]] == [(0, 0)]
        assert work._pieces("A", work.segs["A"]) == 1

    def test_can_be_turned_off(self):
        segs = track("A", [(0, 0.3), (10, 0.3)])
        _, result = solve(segs, [pad("A", 0, 0), pad("A", 10, 0)], centers=False)
        assert result["nets"] == {} and "offCenter" not in result


@pytest.mark.unit
class TestPush:
    # The via of B stands 0.04 mm too close for A to run straight.
    PATH = [(0, 0), (4.8, 0), (4.85, -0.05), (5.15, -0.05), (5.2, 0), (10, 0)]

    def board(self):
        segs = track("A", self.PATH) + track("B", [(5, 0.51), (5, 4)])
        items = [pad("A", 0, 0), pad("A", 10, 0), pad("B", 5, 4), via("B", 5, 0.51)]
        return segs, items

    def test_via_shifts_to_let_a_track_run_straight(self):
        segs, items = self.board()
        work, result = solve(segs, items, max_angle=0.0)
        assert result["summary"]["shortAfter"] == 0
        assert len(result["vias"]) == 1
        _key, old, new = result["vias"][0]
        assert 0 < dist(old, new) <= 0.2
        assert work._pieces("B", work.segs["B"]) == 1
        for s in copper(work, "A"):
            assert seg_shape(s.a, s.b, (new,)) >= 0.1 + 0.3 + CLEAR - 1e-5

    def test_vias_stay_when_told_to(self):
        segs, items = self.board()
        _work, result = solve(segs, items, max_angle=0.0, max_via_shift=0.0)
        assert result["vias"] == []

    def test_locked_via_stays(self):
        segs, items = self.board()
        items[-1] = via("B", 5, 0.51, movable=False)
        _work, result = solve(segs, items, max_angle=0.0)
        assert result["vias"] == []
