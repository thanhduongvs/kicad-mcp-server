"""Read the routes of a Specctra session (``.ses``), as Freerouting writes it.

pcbnew's ``ImportSpecctraSES`` has no counterpart in KiCad's IPC API or kicad-cli, so the
IPC engine reads the session here and adds the tracks and vias itself. Only the routing
is read; placement in the session is ignored.
"""

from __future__ import annotations

import re
from typing import Any, Dict, Iterator, List, NamedTuple, Optional, Tuple

_TOKEN = re.compile(r'"((?:[^"\\]|\\.)*)"|([()])|([^\s()"]+)')
# "Via[0-1]_800:400_um": first and last copper layer, diameter and drill.
_VIA = re.compile(r"Via\[(\d+)-(\d+)\]_(\d+(?:\.\d+)?):(\d+(?:\.\d+)?)_(um|mil|mm|inch)")
_UNIT_NM = {"um": 1e3, "mm": 1e6, "cm": 1e7, "mil": 25400.0, "inch": 25.4e6}


Stack = Tuple[Optional[int], Optional[int], str, str]


class Wire(NamedTuple):
    net: str
    layer: str
    width: int
    start: Tuple[int, int]
    end: Tuple[int, int]


class SessionVia(NamedTuple):
    net: str
    at: Tuple[int, int]
    diameter: Optional[int]
    drill: Optional[int]
    first: str
    last: str


def _parse(text: str) -> List[Any]:
    # (string_quote ") would open a string that never ends.
    text = re.sub(r'\(string_quote\s+"\s*\)', "", text)
    stack: List[List[Any]] = [[]]
    for quoted, bracket, word in _TOKEN.findall(text):
        if bracket == "(":
            stack.append([])
        elif bracket == ")":
            if len(stack) < 2:
                raise ValueError("the session has a closing bracket too many")
            done = stack.pop()
            stack[-1].append(done)
        else:
            stack[-1].append(word or quoted)
    if len(stack) != 1 or not stack[0]:
        raise ValueError("the session file is cut short or empty")
    return stack[0][0]


def _find(node: List[Any], name: str) -> Iterator[List[Any]]:
    for child in node:
        if isinstance(child, list) and child and str(child[0]).lower() == name:
            yield child


def _scale(node: List[Any], default: float) -> float:
    """Nanometres per unit under ``(resolution um 10)``."""
    for res in _find(node, "resolution"):
        return _UNIT_NM[str(res[1]).lower()] / float(res[2])
    return default


def _padstacks(routes: List[Any], scale: float) -> Dict[str, Stack]:
    """Via padstack -> diameter, drill, first and last layer."""
    out = {}
    for library in _find(routes, "library_out"):
        own = _scale(library, scale)
        for stack in _find(library, "padstack"):
            layers, width = [], None
            for shape in _find(stack, "shape"):
                for circle in _find(shape, "circle"):
                    layers.append(str(circle[1]))
                    width = round(float(circle[2]) * own)
            named = _VIA.match(str(stack[1]))
            drill = None
            if named:
                drill = round(float(named[4]) * _UNIT_NM[named[5]])
                width = width or round(float(named[3]) * _UNIT_NM[named[5]])
            out[str(stack[1])] = (
                width,
                drill,
                layers[0] if layers else "",
                layers[-1] if layers else "",
            )
    return out


def read_session(text: str) -> Tuple[List[Wire], List[SessionVia]]:
    """The wires and vias of a session; y is turned to KiCad's downward axis."""
    root = _parse(text)
    if str(root[0]).lower() != "session":
        raise ValueError("not a Specctra session file")
    routes = next(_find(root, "routes"), None)
    if routes is None:
        raise ValueError("the session has no routes section")
    scale = _scale(routes, 100.0)
    stacks = _padstacks(routes, scale)
    wires: List[Wire] = []
    vias: List[SessionVia] = []

    def points(values: List[Any], unit: float) -> List[Tuple[int, int]]:
        numbers = [float(v) for v in values if not isinstance(v, list)]
        return [(round(x * unit), round(-y * unit)) for x, y in zip(numbers[0::2], numbers[1::2])]

    for network in _find(routes, "network_out"):
        unit = _scale(network, scale)
        for net in _find(network, "net"):
            name = str(net[1])
            for wire in _find(net, "wire"):
                for path in [*_find(wire, "path"), *_find(wire, "polyline_path")]:
                    layer, width = str(path[1]), round(float(path[2]) * unit)
                    at = points(path[3:], unit)
                    wires += [Wire(name, layer, width, a, b) for a, b in zip(at, at[1:]) if a != b]
            for via in _find(net, "via"):
                diameter, drill, first, last = stacks.get(str(via[1]), (None, None, "", ""))
                for at_via in points(via[2:], unit):
                    vias.append(SessionVia(name, at_via, diameter, drill, first, last))
    return wires, vias
