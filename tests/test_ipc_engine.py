"""The board API without pcbnew: engine choice, the session reader, and the IPC engine.

The last part needs KiCad 11: KICAD_USE_REAL_PCBNEW=1 KICAD_TEST_ENGINE=ipc and
KICAD_CLI set to its kicad-cli. The same settings run the real-pcbnew tests on it.
"""

import json
import os
import re
from pathlib import Path

import pytest

PYTHON = Path(__file__).resolve().parents[1] / "python"
needs_kicad_11 = pytest.mark.skipif(
    os.environ.get("KICAD_TEST_ENGINE") != "ipc", reason="needs KICAD_TEST_ENGINE=ipc"
)


def test_only_the_legacy_file_loads_pcbnew() -> None:
    loads = re.compile(r"^\s*(import pcbnew|from pcbnew import)|import_module\(.pcbnew", re.M)
    found = {
        p.relative_to(PYTHON).as_posix()
        for p in PYTHON.rglob("*.py")
        if loads.search(p.read_text(encoding="utf-8"))
    }
    assert found == {"kicad_api/pcb_legacy.py"}


@pytest.mark.parametrize(
    "setting, cli, expected",
    [
        ("auto", "/k/kicad-cli", "ipc"),
        ("auto", None, "legacy"),
        ("ipc", None, "ipc"),
        ("swig", "/k/kicad-cli", "legacy"),
    ],
)
def test_engine_choice(setting, cli, expected, monkeypatch) -> None:
    pytest.importorskip("kipy")
    from kicad_api import pcb, pcb_server

    monkeypatch.setenv("KICAD_BACKEND", setting)
    monkeypatch.setattr(pcb_server, "headless_cli", lambda: cli)
    assert pcb.default_engine() == expected


def test_live_board_never_connects_without_a_socket_path() -> None:
    """kipy's default socket is whatever KiCad the user has open."""
    pytest.importorskip("kipy")
    from types import SimpleNamespace

    from kicad_api import pcb_ipc

    with pytest.raises(pcb_ipc.PcbError, match="socket path"):
        pcb_ipc.live_board(SimpleNamespace(_client=SimpleNamespace(_socket_path=None)), "x")


SESSION = """(session "a.ses" (base_design "a.dsn")
  (routes (resolution um 10) (parser (string_quote ") (host_cad "KiCad"))
    (library_out (padstack "Via[0-1]_800:400_um"
      (shape (circle F.Cu 8000 0 0)) (shape (circle B.Cu 8000 0 0)) (attach off)))
    (network_out
      (net "Net-(R1-Pad1)"
        (wire (path F.Cu 2500 10000 -20000 30000 -20000 30000 -50000))
        (via "Via[0-1]_800:400_um" 30000 -50000))
      (net GND (wire (path B.Cu 3000 0 0 0 0))))))
"""


def test_session_reader() -> None:
    from kicad_api.ses_import import read_session

    wires, vias = read_session(SESSION)
    assert [(w.net, w.layer, w.width, w.start, w.end) for w in wires] == [
        ("Net-(R1-Pad1)", "F.Cu", 250000, (1000000, 2000000), (3000000, 2000000)),
        ("Net-(R1-Pad1)", "F.Cu", 250000, (3000000, 2000000), (3000000, 5000000)),
    ]
    assert vias == [("Net-(R1-Pad1)", (3000000, 5000000), 800000, 400000, "F.Cu", "B.Cu")]


@pytest.mark.parametrize("text", ["", "(session a (routes", "(pcb a)", "(session a)"])
def test_session_reader_refuses_a_broken_file(text) -> None:
    """A cut-off session must not replace the routing of a board."""
    from kicad_api.ses_import import read_session

    with pytest.raises(ValueError):
        read_session(text)


def _board(tmp_path: Path, nets=("GND", "SIG")):
    from kicad_api import pcb_ipc as pcb

    path = tmp_path / "b.kicad_pcb"
    board = pcb.NewBoard(str(path))
    for y, net in enumerate(nets):
        track = pcb.PCB_TRACK(board)
        track.SetStart(pcb.VECTOR2I(0, y * 1000000))
        track.SetEnd(pcb.VECTOR2I(9000000, y * 1000000))
        track.SetWidth(250000)
        track.SetLayer(pcb.F_Cu)
        track.SetNet(pcb.NETINFO_ITEM(board, net))
        board.Add(track)
    pcb.SaveBoard(str(path), board)
    return pcb, path, board


@needs_kicad_11
def test_save_writes_the_board_and_leaves_nothing_else(tmp_path) -> None:
    pcb, path, board = _board(tmp_path)
    assert sorted(p.name for p in tmp_path.iterdir()) == ["b.kicad_pcb", "b.kicad_pro"]
    project = path.with_suffix(".kicad_pro")
    project.write_text(json.dumps({"mine": 1}), encoding="utf-8")
    board.GetTracks()[0].SetWidth(300000)
    pcb.SaveBoard(str(path), board)
    assert json.loads(project.read_text(encoding="utf-8")) == {"mine": 1}
    again = pcb.LoadBoard(str(path))
    assert sorted(t.GetWidth() for t in again.GetTracks()) == [250000, 300000]


@needs_kicad_11
def test_session_import_replaces_unlocked_tracks_only(tmp_path) -> None:
    pcb, path, board = _board(tmp_path)
    next(t for t in board.GetTracks() if t.GetNetname() == "GND").SetLocked(True)
    session = tmp_path / "a.ses"
    session.write_text(SESSION, encoding="utf-8")
    assert pcb.ImportSpecctraSES(board, str(session)) is True
    pcb.SaveBoard(str(path), board)
    tracks = pcb.LoadBoard(str(path)).GetTracks()
    assert sorted((t.GetClass(), t.GetNetname()) for t in tracks) == [
        ("PCB_TRACK", "GND"),
        ("PCB_TRACK", "Net-(R1-Pad1)"),
        ("PCB_TRACK", "Net-(R1-Pad1)"),
        ("PCB_VIA", "Net-(R1-Pad1)"),
    ]


@needs_kicad_11
def test_net_class_pattern_matches_only_its_own_net(tmp_path) -> None:
    """KiCad 11 reads a recorded assignment as test_netclass_patterns_real_pcbnew asks."""
    import runpy

    from commands.routing import persist_net_assignment_to_project
    from utils.kicad_project import new_project_settings

    other_test = Path(__file__).with_name("test_netclass_patterns_real_pcbnew.py")
    CASES = runpy.run_path(str(other_test))["CASES"]
    # KiCad gives the class of nets that are on the board, so all of them are.
    pcb, path, _ = _board(tmp_path, [n for net, _, others in CASES for n in (net, *others)])
    project = path.with_suffix(".kicad_pro")
    data = new_project_settings("b")
    default = data["net_settings"]["classes"][0]
    data["net_settings"]["classes"] += [
        {**default, "name": name, "priority": i} for i, (_, name, _) in enumerate(CASES)
    ]
    project.write_text(json.dumps(data), encoding="utf-8")
    for net, name, _others in CASES:
        assert persist_net_assignment_to_project(str(project), net, name)["persisted"]
    board = pcb.LoadBoard(str(path))
    settings = board.GetDesignSettings().m_NetSettings
    for net, name, others in CASES:
        assert settings.GetEffectiveNetClass(net).GetName() == name
        for other in others:
            assert settings.GetEffectiveNetClass(other).GetName() == "Default", (net, other)
