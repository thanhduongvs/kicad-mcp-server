"""The board API the commands use: ``from kicad_api import pcb``.

It offers pcbnew's names (``pcb.LoadBoard``, ``pcb.PCB_TRACK``, ``pcb.F_Cu`` ...) and
passes each to the engine in use:

* ``pcb_ipc``: KiCad's IPC API. Used for the board open in the editor, and for every
  other board with KiCad 11 or later, which can serve the API without a window.
* ``pcb_legacy``: pcbnew, for boards not open in the editor with KiCad 9 and 10.

``KICAD_BACKEND`` (``auto``, ``ipc`` or ``swig``) can force one. Objects of the two
engines do not mix, so the dispatcher calls ``use(board)`` before each command.
"""

from __future__ import annotations

import importlib
import os
import sys
from types import ModuleType
from typing import Any, Optional

_chosen: Optional[str] = None  # "ipc" while an IPC board is in use


def _ipc() -> ModuleType:
    return importlib.import_module("kicad_api.pcb_ipc")


def default_engine() -> str:
    """The engine that opens a board file: ``ipc`` or ``legacy``."""
    wanted = os.environ.get("KICAD_BACKEND", "auto").strip().lower()
    if wanted == "swig":
        return "legacy"
    if wanted == "ipc":
        return "ipc"
    try:
        from kicad_api.pcb_server import headless_cli

        return "ipc" if headless_cli() else "legacy"
    except ImportError:  # kicad-python is not installed
        return "legacy"


def engine() -> ModuleType:
    """The module behind the names. Raises ImportError when it is not installed."""
    return _ipc() if _chosen == "ipc" else file_engine()


def file_engine() -> ModuleType:
    """The engine that opens board and library files, whatever board is in use."""
    if default_engine() == "ipc":
        return _ipc()
    from kicad_api import pcb_legacy

    return pcb_legacy.module()


def is_ipc(board: Any) -> bool:
    """True for a board of the IPC engine, headless or live."""
    module = sys.modules.get("kicad_api.pcb_ipc")
    return module is not None and isinstance(board, module.BOARD)


def is_live(board: Any) -> bool:
    """True for a board that is open in the KiCad editor."""
    return is_ipc(board) and board.live


def use(board: Any = None) -> None:
    """Work with the engine of ``board``; without a board, with the default one."""
    global _chosen
    _chosen = "ipc" if is_ipc(board) else None


def live_board(kicad: Any, path: str) -> Any:
    """The board open in the editor that ``kicad`` (a kipy client) is connected to."""
    return _ipc().live_board(kicad, path)


def __getattr__(name: str) -> Any:
    """Every other name comes from the engine."""
    if name.startswith("__"):
        raise AttributeError(name)
    return getattr(engine(), name)
