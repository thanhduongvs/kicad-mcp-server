"""Tests for the per-project layout rules file and what it does to commands."""

import json
import sys
from pathlib import Path
from types import SimpleNamespace

import pytest

sys.path.insert(0, str(Path(__file__).parent.parent / "python"))

from commands.layout_rules import (  # noqa: E402
    get_layout_rules,
    is_kept,
    refuse_by_rules,
    set_layout_rules,
)
from utils.layout_rules import (  # noqa: E402
    LayoutRules,
    RulesError,
    merge,
    net_matches,
    problems,
    rules_path,
)

RULES = {
    "placement": {"fixed": ["J1", "ANT1"], "spacing": 1.0, "grid": 0.1},
    "routing": {
        "widths": {"VBAT": 0.5, "P3V3*": 0.3, "P3V3A": 0.25},
        "viaDiameter": 0.5,
        "viaDrill": 0.3,
        "first": ["USB_P"],
        "keep": ["RF*", "/MCU/CLK"],
    },
    "pairs": [{"positive": "USB_P", "negative": "USB_N", "width": 0.2, "gap": 0.15}],
}


@pytest.mark.parametrize(
    "pattern, net, hit",
    [
        ("SDA", "/MCU/SDA", True),
        ("/MCU/SDA", "/MCU/SDA", True),
        ("/MCU/SDA", "/PWR/SDA", False),
        ("SD", "SDA", False),
        ("SD*", "/MCU/SDA", True),
        ("Net-(U1-LX)", "Net-(U1-LX)", True),
        ("Net-(U1*", "Net-(U1-LX)", True),
    ],
)
def test_net_matches(pattern, net, hit):
    assert net_matches(pattern, net) is hit


def test_valid_rules_have_no_problems():
    assert problems(RULES) == []
    assert problems({"review": {"ignore": ["crystal_load:Y1"]}, "notes": "any text"}) == []


@pytest.mark.parametrize(
    "rules, words",
    [
        ([], "one JSON object"),
        ({"plcement": {}}, "plcement"),
        ({"routing": {"width": {}}}, "routing.width"),
        ({"routing": {"widths": {"VBAT": "0.5"}}}, "routing.widths.VBAT"),
        ({"routing": {"widths": {"VBAT": True}}}, "routing.widths.VBAT"),
        ({"placement": {"fixed": "J1"}}, "placement.fixed"),
        ({"placement": {"grid": 0}}, "placement.grid"),
        ({"routing": {"viaDiameter": 0.3, "viaDrill": 0.3}}, "viaDrill"),
        ({"pairs": [{"positive": "A"}]}, "pairs[0].negative"),
        ({"version": 2}, "version"),
    ],
)
def test_mistakes_are_named(rules, words):
    assert any(words in p for p in problems(rules))


def test_merge_keeps_removes_and_replaces():
    out = merge(RULES, {"placement": {"spacing": 2, "grid": None}, "routing": {"keep": ["A"]}})
    assert out["placement"] == {"fixed": ["J1", "ANT1"], "spacing": 2}
    assert out["routing"]["keep"] == ["A"]
    assert out["routing"]["widths"] == RULES["routing"]["widths"]
    assert RULES["placement"]["spacing"] == 1.0  # the old rules are not touched


def test_width_prefers_the_exact_name():
    rules = LayoutRules(RULES)
    assert rules.width("P3V3A") == 0.25
    assert rules.width("P3V3_LCD") == 0.3
    assert rules.width("/PWR/VBAT") == 0.5
    assert rules.width("SDA") is None


def test_the_caller_wins_over_the_file():
    rules = LayoutRules(RULES)
    params, used = rules.apply("route_trace", {"net": "VBAT", "width": 1.0})
    assert params["width"] == 1.0 and used == {}
    params, used = rules.apply("route_trace", {"net": "VBAT"})
    assert params["width"] == 0.5 and used == {"width": 0.5}


def test_defaults_reach_the_commands():
    rules = LayoutRules(RULES)
    spread = rules.apply("spread_components", {"grid": 0.5}).params
    assert spread["spacing"] == 1.0 and spread["grid"] == 0.5
    assert spread["fixedByRules"] == ["J1", "ANT1"]
    board = rules.apply("route_board", {"widths": {"VBAT": 0.8}}).params
    assert board["widths"] == {"VBAT": 0.8, "P3V3*": 0.3, "P3V3A": 0.25}
    assert board["keepNets"] == ["RF*", "/MCU/CLK"] and board["first"] == ["USB_P"]
    pair = rules.apply("route_differential_pair", {"positiveNet": "USB_P", "negativeNet": "USB_N"})
    assert (pair.params["width"], pair.params["gap"]) == (0.2, 0.15)
    via = rules.apply("add_via", {"net": "GND"}).params
    assert (via["size"], via["drill"]) == (0.5, 0.3)
    assert "drill" not in rules.apply("add_via", {"net": "GND", "size": 1.0}).params


def test_commands_without_rules_are_left_alone():
    params = {"net": "GND"}
    assert LayoutRules(RULES).apply("get_board_info", params).params is params
    assert LayoutRules().apply("route_trace", params).params is params


@pytest.mark.parametrize(
    "command, params",
    [
        ("move_component", {"reference": "J1"}),
        ("rotate_component", {"reference": "ANT1"}),
        ("delete_component", {"reference": "J1"}),
        ("align_components", {"references": ["R1", "J1"]}),
        ("batch_move_components", {"moves": {"R1": {}, "ANT1": {}}}),
        ("delete_trace", {"net": "RF_IN"}),
    ],
)
def test_fixed_parts_and_kept_nets_are_refused(command, params):
    refusal = refuse_by_rules(command, params, LayoutRules(RULES, "x.layout-rules.json"))
    assert refusal and refusal["success"] is False


def test_other_parts_and_nets_are_not_refused():
    rules = LayoutRules(RULES)
    assert refuse_by_rules("move_component", {"reference": "R1"}, rules) is None
    assert refuse_by_rules("delete_trace", {"net": "SDA"}, rules) is None
    assert refuse_by_rules("delete_trace", {"net": "*"}, rules) is None  # the handler skips them


def test_a_live_track_is_found_by_id_and_place():
    tracks = [
        {"id": "a", "net": "RF_IN", "start": {"x": 0, "y": 0}, "end": {"x": 10, "y": 0}},
        {"id": "b", "net": "SDA", "start": {"x": 0, "y": 5}, "end": {"x": 10, "y": 5}},
    ]
    rules = LayoutRules(RULES)

    def ask(**params):
        return refuse_by_rules("delete_trace", params, rules, lambda: tracks)

    assert ask(traceUuid="a") and not ask(traceUuid="b")
    assert ask(position={"x": 5, "y": 0.3, "unit": "mm"})
    assert not ask(position={"x": 5, "y": 4.8, "unit": "mm"})
    assert not ask(position={"x": 5, "y": 2.5, "unit": "mm"})  # nothing within 1 mm


def test_is_kept_reads_what_the_rules_added():
    track = SimpleNamespace(GetNetname=lambda: "RF_IN")
    assert is_kept(track, {"keepNets": ["RF*"]})
    assert not is_kept(track, {"keepNets": ["SDA"]}) and not is_kept(track, {})


class Nets:
    def __init__(self, names):
        self.names = names

    def NetsByName(self):
        return dict.fromkeys(self.names)


def board(refs, nets):
    return SimpleNamespace(
        GetFootprints=lambda: [SimpleNamespace(GetReference=lambda r=r: r) for r in refs],
        GetNetInfo=lambda: Nets(nets),
    )


def test_set_and_get(tmp_path):
    path = str(tmp_path / "b.kicad_pcb")
    this = board(["J1"], ["VBAT", "USB_P", "USB_N", "RF_IN"])
    reply = set_layout_rules(this, path, {"rules": RULES})
    assert reply["success"], reply
    assert any("ANT1" in w for w in reply["warnings"])  # not on the board
    assert any("/MCU/CLK" in w for w in reply["warnings"])
    stored = json.loads(Path(rules_path(path)).read_text(encoding="utf-8"))
    assert stored["version"] == 1 and stored["placement"] == RULES["placement"]
    reply = set_layout_rules(this, path, {"rules": {"placement": {"fixed": ["J1"]}}})
    assert reply["rules"]["placement"] == {"fixed": ["J1"], "spacing": 1.0, "grid": 0.1}
    assert get_layout_rules(this, path)["rules"]["placement"]["fixed"] == ["J1"]
    assert set_layout_rules(this, path, {"rules": {"notes": "x"}, "replace": True})["rules"] == {
        "notes": "x"
    }


def test_dry_run_and_mistakes_write_nothing(tmp_path):
    path = str(tmp_path / "b.kicad_pcb")
    assert set_layout_rules(None, path, {"rules": RULES, "dryRun": True})["success"]
    assert not set_layout_rules(None, path, {"rules": {"placement": {"grid": -1}}})["success"]
    assert list(tmp_path.iterdir()) == []
    assert get_layout_rules(None, path)["exists"] is False
    assert get_layout_rules(None, None)["success"] is False


def test_a_broken_file_is_an_error_not_ignored(tmp_path):
    path = str(tmp_path / "b.kicad_pcb")
    Path(rules_path(path)).write_text('{"placement": {"fixd": []}}', encoding="utf-8")
    with pytest.raises(RulesError, match="fixd"):
        LayoutRules.load(path)
    assert get_layout_rules(None, path)["success"] is False
    assert not set_layout_rules(None, path, {"rules": RULES})["success"]
    assert set_layout_rules(None, path, {"rules": RULES, "replace": True})["success"]


def test_the_dispatcher_applies_the_rules(tmp_path):
    """The whole way through handle_command, with a board path and no board."""
    from unittest.mock import patch

    with patch("kicad_interface.USE_IPC_BACKEND", False):
        from kicad_interface import KiCADInterface

        interface = KiCADInterface()
    path = str(tmp_path / "b.kicad_pcb")
    LayoutRules(dict(RULES)).save(path)
    seen = {}

    def handler(params):
        seen.update(params)
        return {"success": True, "dryRun": True}

    interface.command_routes["cleanup_short_tracks"] = handler
    with patch.object(interface, "_authoritative_board_path", return_value=path):
        reply = interface.handle_command("cleanup_short_tracks", {"dryRun": True})
        refused = interface.handle_command("move_component", {"reference": "J1"})
    assert seen["keepNets"] == ["RF*", "/MCU/CLK"]
    assert reply["layoutRules"] == {"keepNets": ["RF*", "/MCU/CLK"]}
    assert refused["success"] is False and "J1" in refused["message"]
