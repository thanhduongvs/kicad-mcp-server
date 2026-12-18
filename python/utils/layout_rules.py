"""The layout rules of one project: parts that stay put, spacing, widths, nets to keep.

KiCad's own files hold clearances and net classes, but not the decisions a
layout is made by: which parts are placed by hand, how far apart parts sit,
which nets go first, which tracks nobody may touch. They live in
``<board>.layout-rules.json`` next to the board, and every command that places
or routes takes its defaults from there. What a caller states wins over the file.
"""

import copy
import json
import logging
import os
import re
import tempfile
from typing import Any, Callable, Dict, Iterable, List, Mapping, NamedTuple, Optional, Tuple

logger = logging.getLogger("kicad_interface")

SUFFIX = ".layout-rules.json"
VERSION = 1


class RulesError(ValueError):
    """The rules file cannot be used as it is."""


# -- what the file may hold ------------------------------------------------

_POSITIVE = "a number above 0"
_NOT_NEGATIVE = "a number, 0 or above"
_YES_NO = "true or false"
_NAMES = "a list of names"
_NAME = "a name"


def _is_number(value: Any) -> bool:
    return isinstance(value, (int, float)) and not isinstance(value, bool)


_CHECKS: Dict[str, Callable[[Any], bool]] = {
    _POSITIVE: lambda v: _is_number(v) and v > 0,
    _NOT_NEGATIVE: lambda v: _is_number(v) and v >= 0,
    _YES_NO: lambda v: isinstance(v, bool),
    _NAMES: lambda v: isinstance(v, list) and all(isinstance(n, str) and n for n in v),
    _NAME: lambda v: isinstance(v, str) and bool(v),
}

SECTIONS: Dict[str, Dict[str, str]] = {
    "placement": {
        "fixed": _NAMES,
        "spacing": _NOT_NEGATIVE,
        "grid": _POSITIVE,
        "edgeClearance": _NOT_NEGATIVE,
        "maxMove": _POSITIVE,
        "rotate": _YES_NO,
    },
    "routing": {
        "widths": "net names or patterns with a width each",
        "neckWidth": _POSITIVE,
        "clearance": _POSITIVE,
        "viaDiameter": _POSITIVE,
        "viaDrill": _POSITIVE,
        "first": _NAMES,
        "keep": _NAMES,
    },
    "cleanup": {"minLength": _POSITIVE, "cutCorners": _YES_NO, "moveVias": _YES_NO},
    "stitching": {
        "net": _NAME,
        "spacing": _POSITIVE,
        "viaDiameter": _POSITIVE,
        "viaDrill": _POSITIVE,
        "clearance": _POSITIVE,
    },
    "review": {"ignore": _NAMES},
}
PAIR = {
    "name": _NAME,
    "positive": _NAME,
    "negative": _NAME,
    "impedance": _POSITIVE,
    "tolerance": _POSITIVE,
    "maxSkew": _POSITIVE,
    "width": _POSITIVE,
    "gap": _POSITIVE,
    "frequencyGHz": _POSITIVE,
}
SINGLE = {
    "nets": _NAMES,
    "impedance": _POSITIVE,
    "tolerance": _POSITIVE,
    "frequencyGHz": _POSITIVE,
}
LISTS: Dict[str, Tuple[Dict[str, str], Tuple[str, ...]]] = {
    "pairs": (PAIR, ("positive", "negative")),
    "impedance": (SINGLE, ("nets", "impedance")),
}


def rules_path(board_path: str) -> str:
    return os.path.splitext(board_path)[0] + SUFFIX


def net_matches(pattern: str, net: str) -> bool:
    """A net by its full name, its last part, or a pattern with ``*``."""
    leaf = net.rsplit("/", 1)[-1]
    if pattern in (net, leaf):
        return True
    if "*" not in pattern:
        return False
    expr = ".*".join(re.escape(part) for part in pattern.split("*"))
    return bool(re.fullmatch(expr, net) or re.fullmatch(expr, leaf))


def problems(rules: Any) -> List[str]:
    """What is wrong with the content of a rules file; empty when nothing is."""
    if not isinstance(rules, dict):
        return ["the file must hold one JSON object"]
    out: List[str] = []
    known = {"version", "notes", *SECTIONS, *LISTS}
    out += [
        f"{k}: not a known section ({', '.join(sorted(known))})" for k in rules if k not in known
    ]
    if rules.get("version", VERSION) != VERSION:
        out.append(f"version: this server reads version {VERSION}")

    def check(where: str, values: Any, fields: Mapping[str, str]) -> None:
        if not isinstance(values, dict):
            out.append(f"{where}: must be an object")
            return
        for key, value in values.items():
            kind = fields.get(key)
            if kind is None:
                out.append(f"{where}.{key}: not known here ({', '.join(fields)})")
            elif key == "widths":
                if not isinstance(value, dict):
                    out.append(f"{where}.widths: must be an object of net name and width")
                    continue
                for net, width in value.items():
                    if not (_is_number(width) and width > 0):
                        out.append(f"{where}.widths.{net}: must be {_POSITIVE}")
            elif not _CHECKS[kind](value):
                out.append(f"{where}.{key}: must be {kind}")

    for section, fields in SECTIONS.items():
        if section in rules:
            check(section, rules[section], fields)
    for section, (fields, needed) in LISTS.items():
        if section not in rules:
            continue
        if not isinstance(rules[section], list):
            out.append(f"{section}: must be a list")
            continue
        for i, entry in enumerate(rules[section]):
            check(f"{section}[{i}]", entry, fields)
            if isinstance(entry, dict):
                out += [f"{section}[{i}].{k}: is missing" for k in needed if k not in entry]
    for section in ("routing", "stitching"):
        part = rules.get(section)
        if isinstance(part, dict):
            via, drill = part.get("viaDiameter"), part.get("viaDrill")
            if _is_number(via) and _is_number(drill) and via <= drill:  # type: ignore[operator]
                out.append(f"{section}.viaDrill: must be smaller than viaDiameter")
    return out


def merge(old: Dict[str, Any], patch: Mapping[str, Any]) -> Dict[str, Any]:
    """``patch`` laid over ``old``: objects merge, null removes a key, the rest replaces."""
    out = copy.deepcopy(old)
    for key, value in patch.items():
        if value is None:
            out.pop(key, None)
        elif isinstance(value, dict):
            base = out.get(key)
            out[key] = merge(base if isinstance(base, dict) else {}, value)
        else:
            out[key] = copy.deepcopy(value)
    return out


# -- the rules of a board --------------------------------------------------


class Applied(NamedTuple):
    params: Dict[str, Any]
    from_rules: Dict[str, Any]  # what the file added


class LayoutRules:
    """The rules file of one board; empty when there is none."""

    def __init__(self, data: Optional[Dict[str, Any]] = None, path: str = "") -> None:
        self.data: Dict[str, Any] = data or {}
        self.path = path

    @classmethod
    def load(cls, board_path: Optional[str]) -> "LayoutRules":
        """Read the file next to the board. A file with mistakes is an error, not ignored."""
        if not isinstance(board_path, str) or not board_path:
            return cls()
        path = rules_path(board_path)
        if not os.path.isfile(path):
            return cls()
        try:
            with open(path, encoding="utf-8-sig") as handle:
                data = json.load(handle)
        except (OSError, ValueError) as exc:
            raise RulesError(f"{os.path.basename(path)} cannot be read: {exc}") from exc
        wrong = problems(data)
        if wrong:
            raise RulesError(f"{os.path.basename(path)}: " + "; ".join(wrong))
        return cls(data, path)

    def save(self, board_path: str) -> str:
        wrong = problems(self.data)
        if wrong:
            raise RulesError("; ".join(wrong))
        path = rules_path(board_path)
        data = {"version": VERSION, **{k: v for k, v in self.data.items() if k != "version"}}
        handle, temporary = tempfile.mkstemp(dir=os.path.dirname(path) or ".", suffix=".tmp")
        try:
            with os.fdopen(handle, "w", encoding="utf-8", newline="\n") as out:
                json.dump(data, out, indent=2, ensure_ascii=False)
                out.write("\n")
            if os.path.exists(path):
                os.chmod(temporary, os.stat(path).st_mode & 0o777)
            else:
                os.chmod(temporary, 0o644)
            os.replace(temporary, path)
        except BaseException:
            if os.path.exists(temporary):
                os.unlink(temporary)
            raise
        self.path = path
        return path

    # -- reading -------------------------------------------------------

    def get(self, section: str, key: str, default: Any = None) -> Any:
        return (self.data.get(section) or {}).get(key, default)

    @property
    def fixed(self) -> List[str]:
        return list(self.get("placement", "fixed") or [])

    @property
    def keep(self) -> List[str]:
        return list(self.get("routing", "keep") or [])

    @property
    def pairs(self) -> List[Dict[str, Any]]:
        return list(self.data.get("pairs") or [])

    @property
    def impedance(self) -> List[Dict[str, Any]]:
        return list(self.data.get("impedance") or [])

    def is_kept(self, net: str) -> bool:
        return any(net_matches(p, net) for p in self.keep)

    def width(self, net: str) -> Optional[float]:
        """Width for a net: named in full, by its last part, then by pattern."""
        widths: Dict[str, float] = self.get("routing", "widths") or {}
        exact = widths.get(net, widths.get(net.rsplit("/", 1)[-1]))
        if exact is not None:
            return float(exact)
        return next((float(w) for p, w in widths.items() if net_matches(p, net)), None)

    def unknown(self, refs: Iterable[str], nets: Iterable[str]) -> List[str]:
        """Parts and nets the file names that the board does not have."""
        refs, nets = set(refs), list(nets)
        out = [f"placement.fixed: no part {r}" for r in self.fixed if r not in refs]
        named: List[Tuple[str, str]] = []
        named += [("routing.widths", n) for n in self.get("routing", "widths") or {}]
        named += [("routing.first", n) for n in self.get("routing", "first") or []]
        named += [("routing.keep", n) for n in self.keep]
        if self.get("stitching", "net"):
            named.append(("stitching.net", self.get("stitching", "net")))
        for pair in self.pairs:
            named += [("pairs", pair["positive"]), ("pairs", pair["negative"])]
        for entry in self.impedance:
            named += [("impedance", n) for n in entry["nets"]]
        out += [f"{w}: no net {n}" for w, n in named if not any(net_matches(n, x) for x in nets)]
        return out

    # -- defaults for a command ----------------------------------------

    def apply(self, command: str, params: Dict[str, Any]) -> Applied:
        """The parameters of a command with the file's values where the caller gave none."""
        if not self.data or command not in _DEFAULTS:
            return Applied(params, {})
        added = {
            key: value
            for key, value in _DEFAULTS[command](self, params).items()
            if value is not None and value != [] and value != {}
        }
        return Applied({**params, **added}, added)


def _missing(params: Mapping[str, Any], values: Mapping[str, Any]) -> Dict[str, Any]:
    return {k: v for k, v in values.items() if params.get(k) is None}


def _spread(rules: LayoutRules, params: Mapping[str, Any]) -> Dict[str, Any]:
    place = rules.data.get("placement") or {}
    out = _missing(
        params, {k: place.get(k) for k in ("spacing", "grid", "edgeClearance", "maxMove", "rotate")}
    )
    return {**out, "fixedByRules": rules.fixed, "keepNets": rules.keep}


def _suggest(rules: LayoutRules, params: Mapping[str, Any]) -> Dict[str, Any]:
    place = rules.data.get("placement") or {}
    out = _missing(
        params,
        {
            "margin_mm": place.get("spacing"),
            "grid_mm": place.get("grid"),
            "rotate": place.get("rotate"),
        },
    )
    given = list(params.get("locked") or [])
    more = [r for r in rules.fixed if r not in given]
    return {**out, **({"locked": given + more} if more else {})}


def _route_board(rules: LayoutRules, params: Mapping[str, Any]) -> Dict[str, Any]:
    route = rules.data.get("routing") or {}
    out = _missing(
        params,
        {k: route.get(k) for k in ("neckWidth", "clearance", "viaDiameter", "viaDrill", "first")},
    )
    if route.get("widths"):
        out["widths"] = {**route["widths"], **(params.get("widths") or {})}
    return {**out, "keepNets": rules.keep}


def _cleanup(rules: LayoutRules, params: Mapping[str, Any]) -> Dict[str, Any]:
    part = rules.data.get("cleanup") or {}
    out = _missing(params, {k: part.get(k) for k in ("minLength", "cutCorners", "moveVias")})
    return {**out, "keepNets": rules.keep}


def _keep(rules: LayoutRules, _params: Mapping[str, Any]) -> Dict[str, Any]:
    return {"keepNets": rules.keep}


def _stitch(rules: LayoutRules, params: Mapping[str, Any]) -> Dict[str, Any]:
    part, route = rules.data.get("stitching") or {}, rules.data.get("routing") or {}
    return _missing(
        params,
        {
            "gndNet": part.get("net"),
            "spacing": part.get("spacing"),
            "viaSize": part.get("viaDiameter", route.get("viaDiameter")),
            "viaDrill": part.get("viaDrill", route.get("viaDrill")),
            "clearance": part.get("clearance"),
        },
    )


def _track(rules: LayoutRules, params: Mapping[str, Any]) -> Dict[str, Any]:
    net = params.get("net")
    return _missing(params, {"width": rules.width(net)}) if isinstance(net, str) and net else {}


def _via(rules: LayoutRules, params: Mapping[str, Any]) -> Dict[str, Any]:
    route = rules.data.get("routing") or {}
    if params.get("diameter") is not None or params.get("size") is not None:
        return {}
    return _missing(params, {"size": route.get("viaDiameter"), "drill": route.get("viaDrill")})


def _pair(rules: LayoutRules, params: Mapping[str, Any]) -> Dict[str, Any]:
    names = (str(params.get("positiveNet") or ""), str(params.get("negativeNet") or ""))
    for pair in rules.pairs:
        if net_matches(pair["positive"], names[0]) and net_matches(pair["negative"], names[1]):
            return _missing(params, {"width": pair.get("width"), "gap": pair.get("gap")})
    return {}


_DEFAULTS: Dict[str, Callable[[LayoutRules, Mapping[str, Any]], Dict[str, Any]]] = {
    "spread_components": _spread,
    "suggest_placement": _suggest,
    "route_board": _route_board,
    "cleanup_short_tracks": _cleanup,
    "delete_trace": _keep,
    "modify_trace": _keep,
    "add_gnd_stitching_vias": _stitch,
    "route_trace": _track,
    "route_arc_trace": _track,
    "route_pad_to_pad": _track,
    "add_via": _via,
    "route_differential_pair": _pair,
}


_MOVES = {
    "align_components",
    "batch_move_components",
    "delete_component",
    "move_component",
    "replace_component",
    "rotate_component",
}
RULED_COMMANDS = frozenset(_MOVES | set(_DEFAULTS))


def moved_parts(command: str, params: Mapping[str, Any]) -> List[str]:
    """Parts a command moves, turns, swaps or deletes by name."""
    if command == "align_components":
        return [str(r) for r in params.get("references") or []]
    if command == "batch_move_components":
        moves = params.get("moves") or {}
        if isinstance(moves, dict):
            return [str(r) for r in moves]
        return [str(m.get("reference") or m.get("ref") or "") for m in moves if isinstance(m, dict)]
    return [str(params.get("reference") or "")] if command in _MOVES else []


__all__ = [
    "LayoutRules",
    "RULED_COMMANDS",
    "RulesError",
    "SUFFIX",
    "merge",
    "moved_parts",
    "net_matches",
    "problems",
    "rules_path",
]
