"""Print OK when this Python can open board files: the Node server's start-up check.

That takes KiCad 11 with kicad-python, or the pcbnew module of KiCad 9/10.
"""

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from kicad_api import pcb  # noqa: E402

pcb.file_engine()
print("OK", pcb.default_engine())
