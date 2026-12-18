"""Board Setup rules and net classes as the project file states them.

``pcbnew.LoadBoard`` does not always bring the ``.kicad_pro`` along, so a board
opened without the GUI may answer with KiCad's stock 0.2 mm clearance whatever
the project says. Everything here is in millimetres, read from the project
file next to the board, with the board's own answers as the fallback.
"""

import fnmatch
import json
import logging
import os
import re
from typing import Any, Dict, List, Optional

from utils.project_netclasses import load_project_net_classes

logger = logging.getLogger("kicad_interface")

_MM = 1_000_000


def _number(value: Any) -> Optional[float]:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        return None
    return float(value)


def _matches(pattern: str, net: str) -> bool:
    """KiCad takes a net class pattern as a regular expression and as a wildcard."""
    if fnmatch.fnmatchcase(net, pattern):
        return True
    try:
        return re.fullmatch(pattern, net) is not None
    except re.error:
        return False


class ProjectRules:
    """What a track must keep to on this board."""

    def __init__(self, board: Any) -> None:
        self.path = ""
        self.classes: Dict[str, Dict[str, Any]] = {}
        self._patterns: List[Any] = []
        self._assignments: Dict[str, List[str]] = {}
        self._rules: Dict[str, Any] = {}
        self._cache: Dict[str, Dict[str, Any]] = {}
        self._board = board
        try:
            name = board.GetFileName()
        except AttributeError:
            name = ""
        if isinstance(name, str) and name.endswith(".kicad_pcb"):
            self._load(name[: -len(".kicad_pcb")] + ".kicad_pro")

    def _load(self, path: str) -> None:
        try:
            settings = load_project_net_classes(path)
            if settings is None:
                return
            with open(path, encoding="utf-8") as handle:
                design = (json.load(handle).get("board") or {}).get("design_settings") or {}
        except (OSError, ValueError, AttributeError) as exc:
            logger.warning(f"Project rules not read from {os.path.basename(path)}: {exc}")
            return
        self.path = path
        self.classes = {str(c["name"]): c for c in settings["classes"]}
        self._patterns = settings["patterns"]
        self._assignments = settings["assignments"]
        self._rules = design.get("rules") or {}

    @property
    def found(self) -> bool:
        return bool(self.classes)

    # -- board minimums ------------------------------------------------

    def _limit(self, key: str, attribute: str, default: float) -> float:
        value = _number(self._rules.get(key))
        if value is not None:
            return value
        try:
            stored = getattr(self._board.GetDesignSettings(), attribute)
        except AttributeError:
            return default
        return default if _number(stored) is None else stored / _MM

    @property
    def min_clearance(self) -> float:
        return self._limit("min_clearance", "m_MinClearance", 0.0)

    @property
    def min_track(self) -> float:
        return self._limit("min_track_width", "m_TrackMinWidth", 0.0)

    @property
    def edge_clearance(self) -> float:
        return self._limit("min_copper_edge_clearance", "m_CopperEdgeClearance", 0.5)

    @property
    def hole_clearance(self) -> float:
        return self._limit("min_hole_clearance", "m_HoleClearance", 0.25)

    @property
    def hole_to_hole(self) -> float:
        return self._limit("min_hole_to_hole", "m_HoleToHoleMin", 0.25)

    @property
    def min_via(self) -> float:
        return self._limit("min_via_diameter", "m_ViasMinSize", 0.0)

    @property
    def min_drill(self) -> float:
        return self._limit("min_through_hole_diameter", "m_MinThroughDrill", 0.0)

    # -- net classes ---------------------------------------------------

    def net_class(self, net: str) -> Dict[str, Any]:
        """Effective values for a net: its classes by priority, then Default."""
        if net not in self._cache:
            names = list(self._assignments.get(net, ()))
            names += [c for p, c in self._patterns if _matches(p, net) and c not in names]
            found = [self.classes[n] for n in names if n in self.classes]
            found.sort(key=lambda c: c.get("priority", 0))
            out: Dict[str, Any] = {}
            for source in found + [self.classes.get("Default", {})]:
                for key, value in source.items():
                    out.setdefault(key, value)
            self._cache[net] = out
        return self._cache[net]

    def value(self, net: str, key: str) -> Optional[float]:
        value = _number(self.net_class(net).get(key))
        return value if value else None

    def clearance(self, net: str) -> Optional[float]:
        value = _number(self.net_class(net).get("clearance"))
        return None if value is None else max(value, self.min_clearance)
