"""Tests for finish_layout: the order of the steps, what stops them, and the report."""

import json
import sys
from pathlib import Path
from types import SimpleNamespace

import pytest

sys.path.insert(0, str(Path(__file__).parent.parent / "python"))

from commands.finish_layout import finish_layout  # noqa: E402

pytestmark = pytest.mark.unit


class Board:
    """As much of a board as the chain looks at."""

    def __init__(self, path, zones=2):
        self.path = path
        self.tracks = 0
        layers = [0, 31][:zones]
        self.zones = [
            SimpleNamespace(
                GetIsRuleArea=lambda: False,
                GetNetname=lambda: "GND",
                GetLayerSet=lambda n=n: SimpleNamespace(CuStack=lambda: [n]),
            )
            for n in layers
        ]

    def GetFileName(self):
        return self.path

    def GetTracks(self):
        return [
            SimpleNamespace(GetClass=lambda: "PCB_TRACK", GetLength=lambda: 2_000_000)
        ] * self.tracks

    def Zones(self):
        return self.zones


class Server:
    """Answers the steps and remembers them."""

    def __init__(self, board, **replies):
        self.board = board
        self.replies = replies
        self.calls = []
        self.checks = [
            {"unconnected_items": 9, "silk_overlap": 3},
            {"silk_overlap": 3, "starved_thermal": 1},
        ]

    def __call__(self, command, params):
        self.calls.append((command, params))
        if command in self.replies:
            return self.replies[command]
        if command == "run_drc":
            types = self.checks.pop(0)
            return {
                "success": True,
                "message": "",
                "summary": {"by_type": types, "by_severity": {"error": sum(types.values())}},
            }
        if command in ("route_board", "autoroute") and not params.get("dryRun"):
            self.board.tracks = 5
        return {"success": True, "message": command}

    def names(self):
        return [c for c, _p in self.calls]


@pytest.fixture
def board(tmp_path):
    path = tmp_path / "b.kicad_pcb"
    path.write_text("(kicad_pcb)", encoding="utf-8")
    return Board(str(path))


def finish(server, **params):
    return finish_layout(server, lambda: server.board, params)


def test_the_whole_chain(board):
    server = Server(board)
    reply = finish(server, timeLimit=60, removeTracks=True)
    assert reply["success"], reply
    assert server.names() == [
        "run_drc",
        "route_board",
        "cleanup_short_tracks",
        "refill_zones",
        "add_gnd_stitching_vias",
        "refill_zones",
        "run_drc",
    ]
    assert server.calls[1][1] == {"removeTracks": True, "timeLimit": 60, "dryRun": False}
    assert reply["before"]["drc"]["unconnected"] == 9 and reply["after"]["drc"]["unconnected"] == 0
    assert reply["after"]["copper"] == {"tracks": 5, "trackMm": 10.0, "vias": 0}
    assert reply["newViolations"] == {"starved_thermal": {"before": 0, "after": 1}}
    assert Path(reply["backup"]).read_text(encoding="utf-8") == "(kicad_pcb)"


def test_the_report_can_be_read_again(board):
    assert not finish(Server(board), lastReport=True)["success"]
    first = finish(Server(board))
    again = finish(Server(board), lastReport=True)
    assert again["message"] == first["message"] and again["written"]
    assert json.loads(Path(first["reportFile"]).read_text(encoding="utf-8"))["steps"]


def test_a_failed_step_stops_the_chain(board):
    server = Server(
        board, cleanup_short_tracks={"success": False, "message": "no", "errorDetails": "why"}
    )
    reply = finish(server)
    assert not reply["success"] and reply["message"] == "Stopped at cleanup: no"
    assert server.names()[-1] == "run_drc" and "refill_zones" not in server.names()


def test_an_edit_that_was_not_saved_stops_the_chain(board):
    """The file changed on disk: going on would check the old board."""
    server = Server(
        board,
        route_board={"success": True, "autoSave": {"saved": False, "warning": "changed on disk"}},
    )
    reply = finish(server)
    assert not reply["success"] and reply["steps"][1]["errorDetails"] == "changed on disk"


def test_stitching_may_fail(board):
    server = Server(board, add_gnd_stitching_vias={"success": False, "message": "no GND"})
    reply = finish(server)
    assert reply["success"] and any("left out" in n for n in reply["notes"])


@pytest.mark.parametrize("zones, stitched, poured", [(0, 0, 0), (1, 0, 1), (2, 1, 2)])
def test_zones_decide_about_stitching(board, zones, stitched, poured):
    server = Server(Board(board.path, zones))
    assert finish(server)["success"]
    assert server.names().count("add_gnd_stitching_vias") == stitched
    assert server.names().count("refill_zones") == poured


def test_freerouting_when_there_is_no_compiler(board):
    missing = {"success": False, "message": "The built-in router is not available"}
    server = Server(board, route_board=missing)
    assert finish(server)["success"] and "autoroute" in server.names()
    server = Server(board, route_board=missing)
    assert not finish(server, router="builtin")["success"]
    assert "autoroute" not in server.names()
    server = Server(board, route_board={"success": False, "message": "broke a clearance"})
    assert not finish(server)["success"] and "autoroute" not in server.names()


def test_a_preview_changes_nothing(board):
    server = Server(board)
    reply = finish(server, dryRun=True)
    assert reply["success"] and reply["backup"] is None and reply["after"] is None
    assert all(p.get("dryRun") for c, p in server.calls if c != "run_drc")
    assert "refill_zones" not in server.names()
    assert [p.name for p in Path(board.path).parent.iterdir()] == ["b.kicad_pcb"]


def test_skip_and_wrong_options(board):
    server = Server(board)
    assert finish(server, skip=["route", "drc", "stitching"])["success"]
    assert server.names() == ["refill_zones"]  # no tracks, so nothing to clean up
    assert not finish(server, skip=["pour"])["success"]
    assert not finish(server, router="magic")["success"]


def test_open_nets_are_named(board):
    server = Server(
        board, route_board={"success": True, "message": "", "openNets": [{"net": "SDA"}]}
    )
    assert any("SDA" in n for n in finish(server)["notes"])


def test_a_board_without_a_file(tmp_path):
    server = Server(Board(str(tmp_path / "gone.kicad_pcb")))
    assert not finish(server)["success"] and server.calls == []
    assert not finish_layout(server, lambda: None, {})["success"]
