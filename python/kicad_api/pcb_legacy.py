"""KiCad 9/10's ``pcbnew`` module: the one file that loads it.

KiCad 11 has no ``pcbnew``. Until KiCad 10 is no longer supported it is still needed
there for boards that are not open in the editor, because KiCad 10 has no headless API
server. To drop KiCad 10, delete this file and the two places in ``kicad_api/pcb.py``
that name it.
"""

from __future__ import annotations

import importlib
import sys
from types import ModuleType

# Runs in a process of its own: pcbnew's zone filler can crash and would take the server
# with it.
FILL_SCRIPT = """\
import pcbnew, sys
board = pcbnew.LoadBoard(sys.argv[1])
pcbnew.ZONE_FILLER(board).Fill(board.Zones())
board.Save(sys.argv[1])
"""


def module() -> ModuleType:
    """The loaded pcbnew. Looked up at each call, so a stand-in in ``sys.modules`` counts."""
    found = sys.modules.get("pcbnew")
    return found if found is not None else importlib.import_module("pcbnew")


def loaded() -> bool:
    return sys.modules.get("pcbnew") is not None
