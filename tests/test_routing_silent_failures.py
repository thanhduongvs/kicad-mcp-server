"""Routing calls that answered success and left the board wrong.

- two pads on the back were joined on the front,
- a wrong net name gave copper without a net,
- a differential pair was drawn in memory and never saved,
- KiCad counted as running because the repository lies in a folder named kicad.
"""

import subprocess
import sys
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import MagicMock

import pytest

sys.path.insert(0, str(Path(__file__).parent.parent / "python"))

import pcbnew  # noqa: E402
from commands.routing import RoutingCommands, match_net  # noqa: E402
from kicad_interface import KiCADInterface  # noqa: E402
from utils.kicad_process import KiCADProcessManager  # noqa: E402

pytestmark = pytest.mark.unit

NAMES = ["", "GND", "/EN", "/Power In/I2C0_SDA", "/Codec/MIC", "/LCD/MIC", "SPI_MOSI"]


# --- nets --------------------------------------------------------------------


@pytest.mark.parametrize(
    "asked, full",
    [("GND", "GND"), ("EN", "/EN"), ("I2C0_SDA", "/Power In/I2C0_SDA"), ("/LCD/MIC", "/LCD/MIC")],
)
def test_a_net_is_found_by_its_bare_name(asked, full):
    assert match_net(asked, NAMES) == (full, None)


@pytest.mark.parametrize("asked, hint", [("MIC", "/Codec/MIC"), ("SPI_MOSl", "SPI_MOSI")])
def test_an_unclear_net_is_an_error_with_a_hint(asked, hint):
    full, error = match_net(asked, NAMES)
    assert full is None
    assert error["success"] is False
    assert hint in error["errorDetails"]


class _Nets(dict):
    has_key = dict.__contains__


def test_route_trace_refuses_an_unknown_net():
    board = MagicMock()
    board.GetLayerID.return_value = 0
    board.GetNetInfo.return_value.NetsByName.return_value = _Nets({n: n for n in NAMES})
    reply = RoutingCommands(board).route_trace(
        {"start": {"x": 0, "y": 0}, "end": {"x": 5, "y": 0}, "net": "VBUS", "width": 0.2}
    )
    assert reply["message"] == "Net not found"
    board.Add.assert_not_called()


def test_ipc_route_trace_refuses_an_unknown_net_and_completes_a_bare_one():
    iface = KiCADInterface.__new__(KiCADInterface)
    iface.ipc_board_api = MagicMock()
    iface.ipc_board_api.get_nets.return_value = [{"name": n} for n in NAMES]
    call = {"start": {"x": 0, "y": 0}, "end": {"x": 5, "y": 0}}
    assert iface._ipc_route_trace({**call, "net": "VBUS"})["success"] is False
    iface.ipc_board_api.add_track.assert_not_called()
    iface._ipc_route_trace({**call, "net": "I2C0_SDA"})
    assert iface.ipc_board_api.add_track.call_args.kwargs["net_name"] == "/Power In/I2C0_SDA"


# --- sides -------------------------------------------------------------------


def _pads(monkeypatch, sides, drilled=(False, False)):
    """RoutingCommands on a board with R1.1 and R2.1; route_trace records its calls."""
    monkeypatch.setattr(pcbnew, "F_Cu", 0)
    monkeypatch.setattr(pcbnew, "B_Cu", 2)
    ids = {"F.Cu": 0, "B.Cu": 2}
    fps = []
    for i, (side, hole) in enumerate(zip(sides, drilled)):
        pad = MagicMock()
        pad.GetNumber.return_value = "1"
        pad.GetNetname.return_value = "N"
        pad.GetPosition.return_value = SimpleNamespace(x=i * 5_000_000, y=0)
        pad.GetDrillSize.return_value = SimpleNamespace(x=int(hole), y=int(hole))
        fp = MagicMock()
        fp.GetReference.return_value = f"R{i + 1}"
        fp.Pads.return_value = [pad]
        fp.GetLayer.return_value = ids[side]
        fps.append(fp)
    board = MagicMock()
    board.GetFootprints.return_value = fps
    board.GetLayerName.side_effect = {v: k for k, v in ids.items()}.get
    board.GetLayerID.side_effect = lambda n: ids.get(n, -1)
    cmd = RoutingCommands(board)
    calls = []
    monkeypatch.setattr(cmd, "route_trace", lambda p: calls.append(p) or {"success": True})
    monkeypatch.setattr(cmd, "add_via", lambda p: calls.append("via") or {"success": True})
    return cmd, calls


CALL = {"fromRef": "R1", "fromPad": "1", "toRef": "R2", "toPad": "1"}


def test_pads_on_the_back_are_joined_on_the_back(monkeypatch):
    cmd, calls = _pads(monkeypatch, ("B.Cu", "B.Cu"))
    assert cmd.route_pad_to_pad(CALL)["success"] is True
    assert [c["layer"] for c in calls] == ["B.Cu"]


def test_a_layer_the_pads_are_not_on_is_refused(monkeypatch):
    cmd, calls = _pads(monkeypatch, ("B.Cu", "B.Cu"))
    reply = cmd.route_pad_to_pad({**CALL, "layer": "F.Cu"})
    assert reply["success"] is False
    assert "B.Cu" in reply["errorDetails"]
    assert calls == []


def test_a_drilled_pad_needs_no_via(monkeypatch):
    cmd, calls = _pads(monkeypatch, ("F.Cu", "B.Cu"), drilled=(True, False))
    assert cmd.route_pad_to_pad(CALL)["success"] is True
    assert [c["layer"] for c in calls] == ["B.Cu"]


def test_pads_on_both_sides_still_get_a_via(monkeypatch):
    cmd, calls = _pads(monkeypatch, ("F.Cu", "B.Cu"))
    cmd.route_pad_to_pad(CALL)
    assert "via" in calls


# --- saving ------------------------------------------------------------------


@pytest.mark.parametrize(
    "command",
    [
        "add_gnd_stitching_vias",
        "align_components",
        "copy_routing_pattern",
        "duplicate_component",
        "place_component_array",
        "route_differential_pair",
        "suggest_placement",
    ],
)
def test_board_edits_are_saved(command):
    assert command in KiCADInterface._BOARD_MUTATING_COMMANDS


# --- is KiCad running? --------------------------------------------------------

SERVER = "node /home/me/working/kicad/plugin/KiCAD-MCP-Server/dist/index.js"


@pytest.mark.parametrize(
    "line, running",
    [
        (SERVER, False),
        ("/home/me/kicad/.venv/bin/python /home/me/kicad/python/kicad_interface.py", False),
        ("grep kicad", False),
        ("/usr/bin/kicad", True),
        ("pcbnew /home/me/board.kicad_pcb", True),
        ("/tmp/.mount_x/KiCad-10.0-x86_64.AppImage", True),
    ],
)
def test_only_kicad_itself_counts_as_running(monkeypatch, line, running):
    monkeypatch.setattr("platform.system", lambda: "Linux")
    monkeypatch.setattr(
        subprocess, "run", lambda *a, **k: SimpleNamespace(returncode=0, stdout=line + "\n")
    )
    assert KiCADProcessManager.is_running() is running
