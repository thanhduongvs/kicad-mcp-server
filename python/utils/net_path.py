"""The way a signal takes along the copper of one net: its length, vias, and segments.

Pure geometry in millimetres, without pcbnew, so it can be tested alone.
"""

import heapq
import itertools
import re
from typing import Any, Dict, Iterable, List, NamedTuple, Optional, Sequence, Tuple

from utils.track_simplify import Pt, dist, in_poly

NEAR = 0.002


class Line(NamedTuple):
    layer: int
    a: Pt
    b: Pt
    width: float


class Via(NamedTuple):
    at: Pt
    r: float


class Pad(NamedTuple):
    ref: str
    number: str
    layers: Tuple[int, ...]
    polygons: Tuple[Tuple[Pt, ...], ...]


class Way(NamedTuple):
    length: float
    vias: int
    lines: Tuple[Line, ...]


Node = Tuple[Any, ...]


def _foot(p: Pt, a: Pt, b: Pt) -> Tuple[float, float]:
    """Where p falls on a line: distance to the line, and how far along it (0 to 1)."""
    dx, dy = b[0] - a[0], b[1] - a[1]
    long = dx * dx + dy * dy
    if long == 0:
        return dist(p, a), 0.0
    t = max(0.0, min(1.0, ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / long))
    return dist(p, (a[0] + t * dx, a[1] + t * dy)), t


class NetPath:
    """The copper of one net as a graph."""

    def __init__(
        self, lines: Sequence[Line], vias: Sequence[Via], pads: Sequence[Pad], layers: Sequence[int]
    ) -> None:
        self.pads = list(pads)
        self._edges: Dict[Node, List[Tuple[Node, float, int, Optional[Line]]]] = {}
        stops: Dict[int, List[Tuple[float, Node]]] = {
            i: [(0.0, self._at(s.layer, s.a)), (1.0, self._at(s.layer, s.b))]
            for i, s in enumerate(lines)
        }
        ends = {(s.layer, p) for s in lines for p in (s.a, s.b)}
        for v in vias:
            ends |= {(layer, v.at) for layer in layers}
            for upper, lower in itertools.combinations(layers, 2):
                self._join(self._at(upper, v.at), self._at(lower, v.at), 0.0, 1, None)
        for i, s in enumerate(lines):
            for layer, p in ends:
                if layer != s.layer or p in (s.a, s.b):
                    continue
                away, t = _foot(p, s.a, s.b)
                if away <= s.width / 2 + NEAR:
                    stops[i].append((t, self._at(layer, p)))
        for i, s in enumerate(lines):
            whole = dist(s.a, s.b)
            row = sorted(stops[i], key=lambda e: e[0])
            for (t0, n0), (t1, n1) in zip(row, row[1:]):
                part = Line(
                    s.layer,
                    (s.a[0] + t0 * (s.b[0] - s.a[0]), s.a[1] + t0 * (s.b[1] - s.a[1])),
                    (s.a[0] + t1 * (s.b[0] - s.a[0]), s.a[1] + t1 * (s.b[1] - s.a[1])),
                    s.width,
                )
                self._join(n0, n1, (t1 - t0) * whole, 0, part)
        for v in vias:  # tracks that stop inside the via without reaching its centre
            for layer, p in ends:
                if p != v.at and dist(p, v.at) <= v.r + NEAR:
                    self._join(self._at(layer, p), self._at(layer, v.at), dist(p, v.at), 0, None)
        self._touch: Dict[int, List[Node]] = {}
        for k, pad in enumerate(self.pads):
            self._touch[k] = [
                self._at(layer, p)
                for layer, p in ends
                if layer in pad.layers and any(in_poly(p, poly) for poly in pad.polygons)
            ]

    @staticmethod
    def _at(layer: int, p: Pt) -> Node:
        return (layer, round(p[0], 4), round(p[1], 4))

    def _join(self, a: Node, b: Node, length: float, vias: int, line: Optional[Line]) -> None:
        if a != b:
            self._edges.setdefault(a, []).append((b, length, vias, line))
            self._edges.setdefault(b, []).append((a, length, vias, line))

    def way(self, start: Iterable[int], end: Iterable[int]) -> Optional[Way]:
        """Shortest way between two groups of pads, given by their index."""
        goal = {n for k in end for n in self._touch[k]}
        order = itertools.count()
        heap: List[Tuple[float, int, Node]] = []
        best: Dict[Node, float] = {}
        back: Dict[Node, Tuple[Node, int, Optional[Line]]] = {}
        for k in start:
            for n in self._touch[k]:
                best[n] = 0.0
                heapq.heappush(heap, (0.0, next(order), n))
        while heap:
            d, _, node = heapq.heappop(heap)
            if d > best[node]:
                continue
            if node in goal:
                vias, lines = 0, []
                at = node
                while at in back:
                    at, hop, line = back[at]
                    vias += hop
                    if line is not None:
                        lines.append(line)
                return Way(d - 0.01 * vias, vias, tuple(reversed(lines)))
            for other, length, hop, line in self._edges.get(node, ()):
                new = d + length + 0.01 * hop
                if new < best.get(other, float("inf")):
                    best[other] = new
                    back[other] = (node, hop, line)
                    heapq.heappush(heap, (new, next(order), other))
        return None


def ends_of(positive: Sequence[Pad], negative: Sequence[Pad]) -> List[str]:
    """Parts that both nets of a pair reach."""
    return sorted({p.ref for p in positive} & {p.ref for p in negative})


_PAIR_ENDINGS = (
    (re.compile(r"(.*[^A-Za-z0-9])P([0-9]*)"), r"\1N\2"),
    (re.compile(r"(.*)\+"), r"\1-"),
    (re.compile(r"(.*D)P([0-9]*)"), r"\1M\2"),
    (re.compile(r"(.*D)P([0-9]*)"), r"\1N\2"),
    (re.compile(r"(.*[^A-Za-z0-9])DP([^A-Za-z]*)"), r"\1DM\2"),
)


def find_pairs(nets: Iterable[str]) -> List[Tuple[str, str]]:
    """Nets that look like a differential pair by name: _P and _N, + and -, DP and DM."""
    names = set(nets)
    out = []
    for net in sorted(names):
        for pattern, other in _PAIR_ENDINGS:
            match = pattern.fullmatch(net)
            partner = match.expand(other) if match else ""
            if partner in names and partner != net:
                out.append((net, partner))
                break
    return out


def samples(lines: Sequence[Line], step: float = 0.25, most: int = 400) -> List[Tuple[Line, Pt]]:
    """Points spread evenly along a way, with the segment each one lies on."""
    total = sum(dist(s.a, s.b) for s in lines)
    step = max(step, total / most)
    out = []
    for s in lines:
        long = dist(s.a, s.b)
        n = max(1, int(round(long / step)))
        for i in range(n):
            t = (i + 0.5) / n
            out.append((s, (s.a[0] + t * (s.b[0] - s.a[0]), s.a[1] + t * (s.b[1] - s.a[1]))))
    return out


def gaps(way: Way, other: Sequence[Line]) -> List[Tuple[Line, Pt, Optional[float]]]:
    """Copper-to-copper distance to the other net along a way, None where it has no track."""
    out: List[Tuple[Line, Pt, Optional[float]]] = []
    for line, at in samples(way.lines):
        near = [
            _foot(at, o.a, o.b)[0] - (line.width + o.width) / 2
            for o in other
            if o.layer == line.layer
        ]
        out.append((line, at, min(near) if near else None))
    return out


__all__ = [
    "Line",
    "NetPath",
    "Pad",
    "Via",
    "Way",
    "ends_of",
    "find_pairs",
    "gaps",
    "samples",
]
