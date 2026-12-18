"""Tests for utils.impedance against formulas, and utils.net_path."""

import math
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).parent.parent / "python"))

from utils.impedance import Section, impedance, width_for  # noqa: E402
from utils.net_path import Line, NetPath, Pad, Via, ends_of, find_pairs, gaps  # noqa: E402


def elliptic(k):
    a, b = 1.0, math.sqrt(1 - k * k)
    for _ in range(40):
        a, b = (a + b) / 2, math.sqrt(a * b)
    return math.pi / 2 / a


def hammerstad(w, h, er):
    """Hammerstad and Jensen 1980, microstrip without thickness, within 0.2 %."""
    u = w / h
    a = 1 + math.log((u**4 + (u / 52) ** 2) / (u**4 + 0.432)) / 49
    a += math.log(1 + (u / 18.1) ** 3) / 18.7
    b = 0.564 * ((er - 0.9) / (er + 3)) ** 0.053
    eff = (er + 1) / 2 + (er - 1) / 2 * (1 + 10 / u) ** (-a * b)
    f = 6 + (2 * math.pi - 6) * math.exp(-((30.666 / u) ** 0.7528))
    return 59.96 / math.sqrt(eff) * math.log(f / u + math.sqrt(1 + 4 / u / u)), eff


@pytest.mark.parametrize("w, h, er", [(3, 1.6, 4.5), (0.5, 1.6, 4.5), (0.2, 0.1, 4.2), (1, 1, 1)])
def test_microstrip(w, h, er):
    found = impedance(Section(w, 0, h, er))
    ohm, eff = hammerstad(w, h, er)
    assert found.ohm == pytest.approx(ohm, rel=0.004)
    assert found.er_eff == pytest.approx(eff, rel=0.004)


@pytest.mark.parametrize("w, b", [(0.3, 1.0), (1.0, 1.0), (0.1, 0.5)])
def test_stripline(w, b):
    """The exact solution of a thin strip midway between two planes."""
    k = 1 / math.cosh(math.pi * w / 2 / b)
    exact = 30 * math.pi / math.sqrt(4.2) * elliptic(k) / elliptic(math.sqrt(1 - k * k))
    assert impedance(Section(w, 0, b / 2, 4.2, above=b / 2)).ohm == pytest.approx(exact, rel=0.002)


@pytest.mark.parametrize("w, g, h, er", [(0.5, 0.2, 1.6, 4.5), (1.5, 0.3, 1.6, 4.5)])
def test_ground_beside_the_track(w, g, h, er):
    """Conformal mapping (Ghione and Naldi) for a coplanar line over a plane."""
    k = w / (w + 2 * g)
    k1 = math.tanh(math.pi * w / 4 / h) / math.tanh(math.pi * (w + 2 * g) / 4 / h)
    air = elliptic(k) / elliptic(math.sqrt(1 - k * k))
    under = elliptic(k1) / elliptic(math.sqrt(1 - k1 * k1))
    eff = (air + er * under) / (air + under)
    exact = 60 * math.pi / math.sqrt(eff) / (air + under)
    assert impedance(Section(w, 0, h, er, coplanar=g)).ohm == pytest.approx(exact, rel=0.005)


def test_the_trends_are_right():
    base = Section(0.3, 0.035, 0.2, 4.4)
    ohm = impedance(base).ohm
    assert impedance(base._replace(width=0.4)).ohm < ohm
    assert impedance(base._replace(height=0.3)).ohm > ohm
    assert impedance(base._replace(thickness=0.07)).ohm < ohm
    assert impedance(base._replace(coplanar=0.15)).ohm < ohm
    far, near = (impedance(base._replace(gap=g)) for g in (3.0, 0.15))
    assert far.ohm == pytest.approx(2 * ohm, rel=0.01)  # two tracks that do not see each other
    assert near.ohm < far.ohm and near.common_ohm > far.common_ohm


def test_width_for_a_target():
    section = Section(1, 0.035, 1.53, 4.5)
    width = width_for(50, section)
    assert impedance(section._replace(width=width)).ohm == pytest.approx(50, rel=0.005)
    assert width_for(500, section) is None and width_for(1, section) is None


def test_bad_sections_are_refused():
    for bad in (Section(0, 0, 1, 4), Section(1, -1, 1, 4), Section(1, 0, 1, 4, gap=0)):
        with pytest.raises(ValueError):
            impedance(bad)


def square(x, y, r=0.3):
    return ((x - r, y - r), (x + r, y - r), (x + r, y + r), (x - r, y + r))


def test_a_way_crosses_vias_and_ignores_stubs():
    lines = [
        Line(0, (0, 0), (10, 0), 0.2),
        Line(0, (4, 0), (4, 5), 0.2),  # a branch that leads nowhere
        Line(31, (10, 0), (10, 8), 0.2),
    ]
    pads = [Pad("U1", "1", (0,), (square(0, 0),)), Pad("J1", "2", (31,), (square(10, 8),))]
    graph = NetPath(lines, [Via((10, 0), 0.3)], pads, (0, 31))
    way = graph.way([0], [1])
    assert way.length == pytest.approx(18) and way.vias == 1
    assert NetPath(lines, [], pads, (0, 31)).way([0], [1]) is None  # no via, no way


def test_a_branch_from_the_middle_of_a_track_counts():
    lines = [Line(0, (0, 0), (10, 0), 0.2), Line(0, (6, 0.05), (6, 3), 0.2)]
    pads = [Pad("U1", "1", (0,), (square(0, 0),)), Pad("R1", "1", (0,), (square(6, 3),))]
    way = NetPath(lines, [], pads, (0,)).way([0], [1])
    assert way.length == pytest.approx(6 + 2.95, abs=0.06)


def test_gap_between_two_tracks():
    lines = [Line(0, (0, 0), (10, 0), 0.2)]
    pads = [Pad("A", "1", (0,), (square(0, 0),)), Pad("B", "1", (0,), (square(10, 0),))]
    way = NetPath(lines, [], pads, (0,)).way([0], [1])
    found = gaps(way, [Line(0, (0, 0.4), (10, 0.4), 0.2)])
    assert all(g == pytest.approx(0.2) for _s, _p, g in found)
    assert gaps(way, [Line(31, (0, 0.4), (10, 0.4), 0.2)])[0][2] is None
    assert ends_of(pads, pads[:1]) == ["A"]


def test_pairs_by_name():
    nets = ["USB_P", "USB_N", "/A/D+", "/A/D-", "USB_DP", "USB_DM", "SDP", "VBUS_P", "CLK", "TX1_P",
            "TX1_N", "LAMP", "LAMN"]  # fmt: skip
    assert find_pairs(nets) == [
        ("/A/D+", "/A/D-"),
        ("TX1_P", "TX1_N"),
        ("USB_DP", "USB_DM"),
        ("USB_P", "USB_N"),
    ]
