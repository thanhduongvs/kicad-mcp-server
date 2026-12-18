"""review_schematic: common design mistakes, found from the netlist."""

import logging
import os
from pathlib import Path
from typing import Any, Dict, List, Optional, Set, Tuple

from commands.analysis_geom import iter_board_items
from utils.kicad_cli import kicad_cli_not_found_message, resolve_kicad_cli
from utils.kicad_netlist import export_netlist
from utils.layout_rules import LayoutRules, RulesError
from utils.schematic_review import ORDER, as_dict, ignored, review

logger = logging.getLogger("kicad_interface")


def _root_schematic(path: str) -> Tuple[str, str]:
    """The project's top sheet for a sheet of it, and a note when they differ."""
    given = Path(path)
    if given.with_suffix(".kicad_pro").exists():
        return path, ""
    tops = [p.with_suffix(".kicad_sch") for p in given.parent.glob("*.kicad_pro")]
    tops = [p for p in tops if p.exists()]
    if len(tops) == 1:
        return str(tops[0]), f"{given.name} is a sheet of {tops[0].name}, which was reviewed whole"
    return path, ""


def _pads(board: Any, schematic: str) -> Dict[str, Set[str]]:
    """Pad numbers by part, when the loaded board belongs to this schematic."""
    try:
        name = str(board.GetFileName())
        if Path(name).stem != Path(schematic).stem:
            return {}
        return {
            str(f.GetReference()): {str(p.GetNumber()) for p in f.Pads()}
            for f in iter_board_items(board, "GetFootprints")
        }
    except (AttributeError, TypeError):
        return {}


def review_schematic(
    board: Any, board_path: Optional[str], params: Dict[str, Any]
) -> Dict[str, Any]:
    """Review a schematic; ``schematicPath`` defaults to the one next to the loaded board.

    ``ignore`` (and review.ignore in the layout rules file) holds finding ids,
    rule names, or patterns that were looked at and accepted.
    """
    path = params.get("schematicPath")
    if not path and board_path:
        path = os.path.splitext(board_path)[0] + ".kicad_sch"
    if not path or not os.path.isfile(str(path)):
        return {
            "success": False,
            "message": "Schematic not found",
            "errorDetails": f"No such file: {path}" if path else "Pass schematicPath",
        }
    path, note = _root_schematic(str(path))
    least = str(params.get("severity") or "info")
    if least not in ORDER:
        return {
            "success": False,
            "message": "Invalid options",
            "errorDetails": f"severity must be one of {', '.join(ORDER)}",
        }
    cli = resolve_kicad_cli()
    if not cli:
        return {"success": False, "message": kicad_cli_not_found_message()}
    try:
        accepted = list(LayoutRules.load(path).get("review", "ignore") or [])
    except RulesError as exc:
        return {
            "success": False,
            "message": "The layout rules file has mistakes",
            "errorDetails": str(exc),
        }
    accepted += [str(p) for p in params.get("ignore") or []]
    netlist = export_netlist(cli, path, timeout=180)
    if netlist is None:
        return {
            "success": False,
            "message": "KiCad could not export the netlist",
            "errorDetails": "See the server log; a schematic saved by a newer KiCad cannot be read",
        }
    found = review(netlist, _pads(board, path) if board else None)
    skipped = [f for f in found if ignored(f, accepted)]
    shown = [f for f in found if f not in skipped and ORDER[f.severity] <= ORDER[least]]
    counts = {s: sum(1 for f in shown if f.severity == s) for s in ORDER}
    notes: List[str] = [
        "These checks read names and values, so they can be wrong both ways: confirm against the "
        "datasheets, and run run_erc as well.",
    ]
    if note:
        notes.insert(0, note)
    if skipped:
        notes.append(f"{len(skipped)} accepted findings are not shown")
    return {
        "success": True,
        "message": f"{counts['error']} errors, {counts['warning']} warnings, "
        f"{counts['info']} remarks in {len(netlist.components)} parts and "
        f"{len(netlist.net_names)} nets",
        "schematicPath": path,
        "summary": counts,
        "findings": [as_dict(f) for f in shown],
        "notes": notes,
    }


__all__ = ["review_schematic"]
