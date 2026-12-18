"""get_layout_rules and set_layout_rules: the per-project file every layout command obeys."""

import logging
import os
from typing import Any, Dict, List, Mapping, Optional, Tuple

from utils.layout_rules import (
    LayoutRules,
    RulesError,
    merge,
    moved_parts,
    net_matches,
    problems,
    rules_path,
)

logger = logging.getLogger("kicad_interface")


def _board_names(board: Any) -> Optional[Tuple[List[str], List[str]]]:
    """References and net names on the board, or None when it cannot be read."""
    try:
        refs = [str(f.GetReference()) for f in board.GetFootprints()]
        nets = [str(n) for n in board.GetNetInfo().NetsByName().keys()]
    except (AttributeError, TypeError):
        return None
    return refs, [n for n in nets if n]


def _check(rules: LayoutRules, board: Any) -> List[str]:
    names = _board_names(board) if board else None
    return rules.unknown(*names) if names else []


def get_layout_rules(board: Any, board_path: Optional[str]) -> Dict[str, Any]:
    if not board_path:
        return _no_path()
    path = rules_path(board_path)
    try:
        rules = LayoutRules.load(board_path)
    except RulesError as exc:
        return {
            "success": False,
            "message": "The layout rules file has mistakes",
            "errorDetails": f"{exc}. Correct the file, or replace it with set_layout_rules "
            "(replace=true).",
            "path": path,
        }
    reply: Dict[str, Any] = {
        "success": True,
        "message": (
            f"Layout rules of {os.path.basename(board_path)}"
            if rules.data
            else "This board has no layout rules file; commands use their own defaults"
        ),
        "path": path,
        "exists": bool(rules.data),
        "rules": rules.data,
    }
    missing = _check(rules, board)
    if missing:
        reply["warnings"] = missing
    return reply


def set_layout_rules(
    board: Any, board_path: Optional[str], params: Mapping[str, Any]
) -> Dict[str, Any]:
    """Merge ``rules`` into the file (null removes a key), or replace it with ``replace``."""
    if not board_path:
        return _no_path()
    patch = params.get("rules")
    if not isinstance(patch, dict):
        return _wrong(["rules: must be an object"])
    old: Dict[str, Any] = {}
    if not params.get("replace", False):
        try:
            old = LayoutRules.load(board_path).data
        except RulesError as exc:
            return _wrong([f"{exc}. Pass replace=true to write a new file"])
    data = merge(old, patch)
    wrong = problems(data)
    if wrong:
        return _wrong(wrong)
    rules = LayoutRules(data)
    dry = bool(params.get("dryRun", False))
    if not dry:
        try:
            rules.save(board_path)
        except OSError as exc:
            return {
                "success": False,
                "message": "The layout rules file could not be written",
                "errorDetails": str(exc),
            }
    reply: Dict[str, Any] = {
        "success": True,
        "message": "Layout rules are valid; nothing written" if dry else "Layout rules saved",
        "path": rules_path(board_path),
        "dryRun": dry,
        "rules": data,
    }
    missing = _check(rules, board)
    if missing:
        reply["warnings"] = missing
    return reply


def refuse_by_rules(
    command: str, params: Mapping[str, Any], rules: LayoutRules, ipc_tracks: Any = None
) -> Optional[Dict[str, Any]]:
    """A refusal when a command would move a fixed part or change a kept net."""
    held = [r for r in moved_parts(command, params) if r in rules.fixed]
    if held:
        return {
            "success": False,
            "message": f"Fixed by the layout rules: {', '.join(held)}",
            "errorDetails": f"{os.path.basename(rules.path)} lists these parts in "
            "placement.fixed. Leave them out, or take them off the list with set_layout_rules.",
            "layoutRulesFile": rules.path,
        }
    if command in ("delete_trace", "modify_trace") and rules.keep:
        net = params.get("net") if command == "delete_trace" else None
        if not net and ipc_tracks is not None:
            net = _net_of(ipc_tracks(), params)
        if net and net != "*" and rules.is_kept(net):
            return kept_refusal([net])
    return None


def kept_refusal(nets: List[str]) -> Dict[str, Any]:
    return {
        "success": False,
        "message": f"Kept by the layout rules: {', '.join(sorted(nets))}",
        "errorDetails": "routing.keep in the layout rules file says the tracks of this net stay "
        "as they are. Take the net off the list with set_layout_rules to change them.",
    }


def _net_of(tracks: List[Dict[str, Any]], params: Mapping[str, Any]) -> str:
    """Net of the live track a command names by uuid or position."""
    uuid = params.get("traceUuid") or params.get("uuid")
    if uuid:
        return next((str(t.get("net")) for t in tracks if t.get("id") == uuid), "")
    at = params.get("position")
    if not isinstance(at, dict) or not tracks:
        return ""
    unit = {"inch": 25.4, "mil": 0.0254}.get(str(at.get("unit", "mm")), 1.0)
    x, y = float(at["x"]) * unit, float(at["y"]) * unit

    def away(track: Dict[str, Any]) -> float:
        a, b = track["start"], track["end"]
        dx, dy = b["x"] - a["x"], b["y"] - a["y"]
        long = dx * dx + dy * dy
        t = 0.0 if not long else max(0.0, min(1.0, ((x - a["x"]) * dx + (y - a["y"]) * dy) / long))
        return ((a["x"] + t * dx - x) ** 2 + (a["y"] + t * dy - y) ** 2) ** 0.5

    nearest = min(tracks, key=away)
    return str(nearest.get("net")) if away(nearest) <= 1.0 else ""


def is_kept(item: Any, params: Mapping[str, Any]) -> bool:
    """Whether a track belongs to a net in ``keepNets``, which the rules file fills in."""
    keep = params.get("keepNets")
    return bool(keep) and any(net_matches(k, str(item.GetNetname())) for k in keep)


def _no_path() -> Dict[str, Any]:
    return {
        "success": False,
        "message": "No board is loaded",
        "errorDetails": "The layout rules file lies next to the board: open or save one first",
    }


def _wrong(reasons: List[str]) -> Dict[str, Any]:
    return {
        "success": False,
        "message": "The layout rules were not saved",
        "errorDetails": "; ".join(reasons),
    }


__all__ = [
    "get_layout_rules",
    "is_kept",
    "kept_refusal",
    "refuse_by_rules",
    "set_layout_rules",
]
