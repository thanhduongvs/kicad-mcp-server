"""Remove needlessly short segments and square corners from routed tracks.

Grid routers and hand edits leave chains such as 0.05 mm jogs between two long
45 degree runs. This module rewrites each chain of same-width segments with
fewer, longer ones. It is plain geometry in millimetres and does not import
pcbnew, so it can be tested without KiCad.

A chain keeps its copper contacts: every pad, via, and track end that lay on
the old centreline still lies on the new one. A net whose copper would fall
into more pieces than before is put back as it was.

Tracks end at the centre of a pad, not just somewhere on its copper: ends that
stop short are led there first, and nothing later takes them away again.
"""

import math
import time
from collections import defaultdict
from typing import Any, Callable, Dict, Iterable, List, NamedTuple, Optional, Sequence, Tuple

Pt = Tuple[float, float]
EPS = 1e-6
TOUCH = 2e-3  # mm: a point this close to a centreline is on it


class Seg(NamedTuple):
    """One straight track."""

    id: Any
    net: str
    layer: str
    a: Pt
    b: Pt
    width: float
    fixed: bool = False  # locked: never changed


class Item(NamedTuple):
    """Copper or a keep-out that is not a straight track.

    ``pts`` is a polygon (three or more points), a line (two) or a centre
    (one); ``r`` is added around it. ``clearance`` is the distance tracks of
    another net must keep. ``net`` None never matches a track's net.
    """

    net: Optional[str]
    layers: Tuple[str, ...]
    pts: Tuple[Pt, ...]
    r: float
    clearance: float
    kind: str  # "pad", "via", "copper", "keepout", "edge", "hole"
    center: Optional[Pt] = None
    id: Any = None
    movable: bool = False  # a via this code may shift a little


def dist(p: Pt, q: Pt) -> float:
    return math.hypot(p[0] - q[0], p[1] - q[1])


def pt_seg(p: Pt, a: Pt, b: Pt) -> float:
    dx, dy = b[0] - a[0], b[1] - a[1]
    d2 = dx * dx + dy * dy
    if d2 < EPS * EPS:
        return dist(p, a)
    t = max(0.0, min(1.0, ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / d2))
    return math.hypot(p[0] - a[0] - t * dx, p[1] - a[1] - t * dy)


def _cross(o: Pt, a: Pt, b: Pt) -> float:
    return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])


def seg_seg(a: Pt, b: Pt, c: Pt, d: Pt) -> float:
    if _cross(a, b, c) * _cross(a, b, d) < 0 and _cross(c, d, a) * _cross(c, d, b) < 0:
        return 0.0
    return min(pt_seg(a, c, d), pt_seg(b, c, d), pt_seg(c, a, b), pt_seg(d, a, b))


def in_poly(p: Pt, poly: Sequence[Pt]) -> bool:
    inside = False
    j = len(poly) - 1
    for i in range(len(poly)):
        xi, yi = poly[i]
        xj, yj = poly[j]
        if (yi > p[1]) != (yj > p[1]) and p[0] < (xj - xi) * (p[1] - yi) / (yj - yi) + xi:
            inside = not inside
        j = i
    return inside


def seg_shape(a: Pt, b: Pt, pts: Sequence[Pt]) -> float:
    """Distance from segment a-b to a point, line, or filled polygon."""
    if len(pts) == 1:
        return pt_seg(pts[0], a, b)
    if len(pts) == 2:
        return seg_seg(a, b, pts[0], pts[1])
    if in_poly(a, pts):
        return 0.0
    return min(seg_seg(a, b, pts[i - 1], pts[i]) for i in range(len(pts)))


def length(path: Sequence[Pt]) -> float:
    return sum(dist(p, q) for p, q in zip(path, path[1:]))


class _Index:
    """Buckets of copper per layer, for neighbour lookups."""

    CELL = 1.0

    def __init__(self) -> None:
        self.cells: Dict[Tuple[str, int, int], Dict[int, Tuple]] = defaultdict(dict)
        self.where: Dict[int, List[Tuple[str, int, int]]] = {}
        self._n = 0

    def _span(self, pts: Sequence[Pt], r: float) -> Iterable[Tuple[int, int]]:
        x0 = math.floor((min(p[0] for p in pts) - r) / self.CELL)
        x1 = math.floor((max(p[0] for p in pts) + r) / self.CELL)
        y0 = math.floor((min(p[1] for p in pts) - r) / self.CELL)
        y1 = math.floor((max(p[1] for p in pts) + r) / self.CELL)
        return ((x, y) for x in range(x0, x1 + 1) for y in range(y0, y1 + 1))

    def add(self, layer: str, pts: Sequence[Pt], r: float, data: Tuple) -> int:
        self._n += 1
        key = self._n
        cells = [(layer, x, y) for x, y in self._span(pts, r)]
        for cell in cells:
            self.cells[cell][key] = data
        self.where.setdefault(key, []).extend(cells)
        return key

    def remove(self, key: int) -> None:
        for cell in self.where.pop(key, []):
            self.cells[cell].pop(key, None)

    def near(self, layer: str, pts: Sequence[Pt], r: float) -> Dict[int, Tuple]:
        out: Dict[int, Tuple] = {}
        for x, y in self._span(pts, r):
            hit = self.cells.get((layer, x, y))
            if hit:
                out.update(hit)
        return out


class Simplifier:
    def __init__(
        self,
        segs: Sequence[Seg],
        items: Sequence[Item],
        clearance: Callable[[str], float],
        min_length: float = 0.3,
        max_detour: float = 0.3,
        max_angle: float = 1.5,
        max_via_shift: float = 0.2,
        max_drift: float = 0.5,
        corners: bool = True,
        time_limit: float = 60.0,
        nets: Optional[Iterable[str]] = None,
        box: Optional[Tuple[float, float, float, float]] = None,
        centers: bool = True,
        reach: float = 0.0,
        neck: Optional[float] = None,
    ) -> None:
        self.items = list(items)
        self.clearance = clearance
        self.min_length = min_length
        self.max_detour = max_detour
        self.max_angle = max_angle
        self.max_via_shift = max_via_shift
        self.max_drift = max_drift
        self.corners = corners
        self.time_limit = time_limit
        self.nets = set(nets) if nets is not None else None
        self.box = box
        self.centers = centers
        self.reach = reach  # an end this near a pad's centre belongs to the pad
        # narrowest piece to lead to a pad's centre where a track does not fit
        self.neck = min((s.width for s in segs), default=0.0) if neck is None else neck
        self.original: Dict[str, List[Seg]] = defaultdict(list)
        self.segs: Dict[str, List[Seg]] = defaultdict(list)
        for s in segs:
            self.original[s.net].append(s)
            if s.fixed or dist(s.a, s.b) > EPS:
                self.segs[s.net].append(s)
        self.undo: List[Tuple[str, Any, Any]] = []
        self.index = _Index()
        self.keys: Dict[str, List[int]] = defaultdict(list)
        self.max_clear = max([i.clearance for i in self.items] + [0.0])
        for net in self.segs:
            self._index_net(net)
        self.net_items: Dict[str, List[Item]] = defaultdict(list)
        self.boxes: Dict[int, Tuple[float, float, float, float]] = {}
        self.pad_gaps: Dict[Tuple[int, int], float] = {}
        self.item_keys: Dict[Any, List[int]] = {}
        self.via_home: Dict[Any, Pt] = {}
        for item in self.items:
            self._index_item(item)
            if item.net and item.kind in ("pad", "via", "copper"):
                self.net_items[item.net].append(item)
            if item.movable:
                self.via_home[item.id] = item.pts[0]

    # -- index ---------------------------------------------------------

    def _index_item(self, item: Item) -> None:
        ref = item if item.movable else None
        keys = [
            self.index.add(
                layer, item.pts, item.r, (item.net, item.pts, item.r, item.clearance, ref)
            )
            for layer in item.layers
        ]
        if item.movable:
            self.item_keys[item.id] = keys

    def _swap_via(self, old: Item, new: Item) -> None:
        self.undo.append(("via", old, new))
        self._put_via(old, new)

    def _rollback(self, mark: int) -> None:
        while len(self.undo) > mark:
            kind, a, b = self.undo.pop()
            if kind == "via":
                self._put_via(b, a)
            else:
                self.segs[a] = b
                self._index_net(a)

    def _put_via(self, old: Item, new: Item) -> None:
        for key in self.item_keys.pop(old.id):
            self.index.remove(key)
        self._index_item(new)
        own = self.net_items[str(old.net)]
        own[own.index(old)] = new

    def _index_net(self, net: str) -> None:
        for key in self.keys.pop(net, []):
            self.index.remove(key)
        clear = self.clearance(net)
        self.max_clear = max(self.max_clear, clear)
        for s in self.segs[net]:
            data = (net, (s.a, s.b), s.width / 2, clear, None if s.fixed else s)
            self.keys[net].append(self.index.add(s.layer, (s.a, s.b), s.width / 2, data))

    def clear(self, net: str, layer: str, width: float, path: Sequence[Pt]) -> bool:
        return not self._hits(net, layer, width, path)

    def in_the_way(self, net: str, layer: str, width: float, path: Sequence[Pt]) -> List[str]:
        """What a track would be too close to: net names, or "no net"."""
        own = self.clearance(net)
        out = set()
        for a, b in zip(path, path[1:]):
            near = self.index.near(layer, (a, b), width / 2 + max(own, self.max_clear))
            for other, pts, r, c, _ref in near.values():
                need = width / 2 + r + (max(own, c) if other is not None else c)
                if other == net or self._beyond(a, b, pts, need):
                    continue
                if seg_shape(a, b, pts) < need - EPS:
                    out.add(other or "no net")
        return sorted(out)

    # A path this close to fitting (mm) is eased sideways until it fits.
    NUDGE = 0.05

    def _hits(
        self, net: str, layer: str, width: float, path: Sequence[Pt]
    ) -> List[Tuple[int, float, Pt]]:
        """For each segment: how far, and which way, it must move to fit."""
        own = self.clearance(net)
        half = width / 2
        out: List[Tuple[int, float, Pt]] = []
        for i, (a, b) in enumerate(zip(path, path[1:])):
            worst: Optional[Tuple[float, Pt]] = None
            for other, pts, r, c, _ref in self.index.near(
                layer, (a, b), half + max(own, self.max_clear)
            ).values():
                if other == net:
                    continue
                need = half + r + (max(own, c) if other is not None else c)
                if self._beyond(a, b, pts, need):
                    continue
                d = seg_shape(a, b, pts)
                if d >= need - EPS or (worst and need - d <= worst[0]):
                    continue
                if d < EPS:
                    return [(i, 1.0, (0.0, 0.0))]
                p, q = _nearest(a, b, pts)
                worst = (need - d, ((p[0] - q[0]) / d, (p[1] - q[1]) / d))
            if worst:
                out.append((i, worst[0], worst[1]))
        return out

    def _on_angle(self, path: Sequence[Pt]) -> bool:
        """Every segment lies within ``max_angle`` of a multiple of 45 degrees."""
        for p, q in zip(path, path[1:]):
            ax, ay = abs(q[0] - p[0]), abs(q[1] - p[1])
            off = min(ax, ay, abs(ax - ay) / math.sqrt(2))
            if off > 1e-5 and off > dist(p, q) * math.sin(math.radians(self.max_angle)):
                return False
        return True

    def _slid(self, path: Sequence[Pt], by: float) -> Iterable[List[Pt]]:
        """The path with one inner segment moved sideways, angles unchanged."""
        for i in range(1, len(path) - 2):
            p, q = path[i], path[i + 1]
            d = dist(p, q)
            if d < EPS:
                continue
            nx, ny = -(q[1] - p[1]) / d, (q[0] - p[0]) / d
            for side in (by, -by):
                a = (p[0] + nx * side, p[1] + ny * side)
                b = (q[0] + nx * side, q[1] + ny * side)
                x = self._meet(path[i - 1], p, a, b)
                y = self._meet(a, b, q, path[i + 2])
                if x and y and dist(x, p) <= 4 * by and dist(y, q) <= 4 * by:
                    yield list(path[:i]) + [x, y] + list(path[i + 2 :])

    def _fit(self, net: str, layer: str, width: float, path: List[Pt]) -> Optional[List[Pt]]:
        """The path itself if it fits, or eased by a few hundredths if that does it."""
        hits = self._hits(net, layer, width, path)
        if not hits:
            return path
        by = max(h[1] for h in hits)
        if by > self.NUDGE:
            return None
        for other in self._slid(path, math.ceil((by + 0.0004) * 1000) / 1000):
            if not self._hits(net, layer, width, other):
                return other
        cur = list(path)
        for step in range(8):
            hits = self._hits(net, layer, width, cur)
            if not hits:
                return cur if step == 0 or self._on_angle(cur) else None
            if max(h[1] for h in hits) > self.NUDGE:
                return None
            for i, by, (ux, uy) in hits:
                for k in (i, i + 1):
                    if 0 < k < len(cur) - 1:
                        cur[k] = (
                            round(cur[k][0] + ux * (by + 0.0004), 4),
                            round(cur[k][1] + uy * (by + 0.0004), 4),
                        )
            if any(dist(p, q) > self.NUDGE for p, q in zip(cur, path)):
                return None
        return None

    # -- chains --------------------------------------------------------

    @staticmethod
    def _k(p: Pt) -> Tuple[int, int]:
        return (round(p[0] * 1e4), round(p[1] * 1e4))

    def _chains(self, net: str) -> Tuple[List[Dict[str, Any]], List[Seg]]:
        """Split a net into unbranched runs of equal width, and the rest."""
        nodes: Dict[Tuple[str, Tuple[int, int]], List[int]] = defaultdict(list)
        segs = self.segs[net]
        for i, s in enumerate(segs):
            nodes[(s.layer, self._k(s.a))].append(i)
            nodes[(s.layer, self._k(s.b))].append(i)
        stops = set()
        for item in self.net_items[net]:
            # a via centre, and the ends of arcs, are always chain ends
            ends = [item.pts[0]] if item.kind == "via" else []
            if item.kind == "copper" and item.center is None:
                ends = [item.pts[0], item.pts[-1]]
            for layer in item.layers:
                stops.update((layer, self._k(p)) for p in ends)

        def through(layer: str, p: Pt, i: int) -> Optional[int]:
            at = nodes[(layer, self._k(p))]
            if len(at) != 2 or (layer, self._k(p)) in stops:
                return None
            j = at[0] if at[1] == i else at[1]
            if j == i or segs[j].fixed or abs(segs[j].width - segs[i].width) > EPS:
                return None
            return j

        used = [False] * len(segs)
        chains: List[Dict[str, Any]] = []
        rest: List[Seg] = []
        for i, s in enumerate(segs):
            if used[i]:
                continue
            used[i] = True
            if s.fixed:
                rest.append(s)
                continue
            path, ids = [s.a, s.b], [s.id]
            for forward in (True, False):
                cur = i
                while True:
                    p = path[-1] if forward else path[0]
                    nxt = through(s.layer, p, cur)
                    if nxt is None or used[nxt]:
                        break
                    used[nxt] = True
                    n = segs[nxt]
                    q = n.b if self._k(n.a) == self._k(p) else n.a
                    if forward:
                        path.append(q)
                        ids.append(n.id)
                    else:
                        path.insert(0, q)
                        ids.insert(0, n.id)
                    cur = nxt
            chains.append({"layer": s.layer, "width": s.width, "path": path, "ids": ids})
        for c in chains:
            for end in (0, -1):
                key = (c["layer"], self._k(c["path"][end]))
                c["free0" if end == 0 else "free1"] = len(nodes[key]) == 1 and key not in stops
        return chains, rest

    # -- widths --------------------------------------------------------

    def _merge_widths(self, net: str) -> bool:
        """Give a stubby run of another width the width of its neighbour.

        A run shorter than twice its own width carries no more current than
        the narrower track it sits in, and leaves a lump on the board.
        """
        chains, rest = self._chains(net)
        by_node: Dict[Tuple[str, Tuple[int, int]], List[Dict[str, Any]]] = defaultdict(list)
        for c in chains:
            for p in (c["path"][0], c["path"][-1]):
                by_node[(c["layer"], self._k(p))].append(c)
        changed = False
        for c in chains:
            if length(c["path"]) >= max(self.min_length, 2 * c["width"]):
                continue
            if not self._selected(c["path"]):
                continue
            widths = []
            for p in (c["path"][0], c["path"][-1]):
                at = by_node[(c["layer"], self._k(p))]
                if len(at) == 2:
                    widths += [o["width"] for o in at if o is not c]
            if not widths or any(abs(w - c["width"]) < EPS for w in widths):
                continue
            w = min(widths)
            if w < c["width"] or self.clear(net, c["layer"], w, c["path"]):
                c["width"] = w
                changed = True
        if changed:
            self._store(net, chains, rest)
        return changed

    def _drop_inside(self, net: str) -> bool:
        """Delete a loose run that never leaves the pad it ends in."""
        chains, rest = self._chains(net)
        keep = []
        for c in chains:
            inside = (
                (c["free0"] != c["free1"])
                and length(c["path"]) < self.min_length
                and self._selected(c["path"])
                and any(
                    i.kind == "pad"
                    and c["layer"] in i.layers
                    and len(i.pts) >= 3
                    and all(in_poly(p, i.pts) for p in c["path"])
                    and not (self.centers and self._only_way(net, c, i))
                    for i in self.net_items[net]
                )
            )
            if not inside:
                keep.append(c)
        if len(keep) == len(chains):
            return False
        self._store(net, keep, rest)
        return True

    # -- pad centres ---------------------------------------------------

    def _box_of(self, pts: Sequence[Pt]) -> Tuple[float, float, float, float]:
        """Bounding box; kept for polygons, which never move."""
        box = self.boxes.get(id(pts)) if len(pts) >= 3 else None
        if box is None:
            xs, ys = [p[0] for p in pts], [p[1] for p in pts]
            box = (min(xs), min(ys), max(xs), max(ys))
            if len(pts) >= 3:
                self.boxes[id(pts)] = box
        return box

    def _meets(self, a: Pt, b: Pt, pts: Sequence[Pt], r: float) -> bool:
        """Is segment a-b within r of a shape of ``self.items``?"""
        return not self._beyond(a, b, pts, r + EPS) and seg_shape(a, b, pts) <= r

    def _beyond(self, a: Pt, b: Pt, pts: Sequence[Pt], r: float) -> bool:
        """Quick test: are the boxes around a-b and a shape r or more apart?"""
        x0, y0, x1, y1 = self._box_of(pts)
        ax, bx = (a[0], b[0]) if a[0] < b[0] else (b[0], a[0])
        ay, by = (a[1], b[1]) if a[1] < b[1] else (b[1], a[1])
        return x0 - bx >= r or ax - x1 >= r or y0 - by >= r or ay - y1 >= r

    def _pad_gap(self, p: Sequence[Pt], q: Sequence[Pt]) -> float:
        """``_shape_gap``, remembered for two pads, which never move."""
        if len(p) < 3 or len(q) < 3:
            return _shape_gap(p, q)
        key = (id(p), id(q)) if id(p) < id(q) else (id(q), id(p))
        if key not in self.pad_gaps:
            self.pad_gaps[key] = _shape_gap(p, q)
        return self.pad_gaps[key]

    def _overlapping(self, pad: Item, pads: Sequence[Item]) -> List[Item]:
        """The pad and those that lie on it: one centre is enough for them."""
        a = self._box_of(pad.pts)
        out = []
        for o in pads:
            b = self._box_of(o.pts)
            if o is pad or (
                a[0] <= b[2] + EPS
                and b[0] <= a[2] + EPS
                and a[1] <= b[3] + EPS
                and b[1] <= a[3] + EPS
                and self._pad_gap(o.pts, pad.pts) <= EPS
            ):
                out.append(o)
        return out

    def _only_way(self, net: str, chain: Dict[str, Any], pad: Item) -> bool:
        """Is this chain the only track that reaches the centre of the pad?"""
        c, path, layer = pad.center, chain["path"], chain["layer"]
        if c is None or not any(pt_seg(c, a, b) <= TOUCH for a, b in zip(path, path[1:])):
            return False
        own = {frozenset((self._k(a), self._k(b))) for a, b in zip(path, path[1:])}
        return not any(
            s.layer == layer
            and frozenset((self._k(s.a), self._k(s.b))) not in own
            and pt_seg(c, s.a, s.b) <= TOUCH
            for s in self.segs[net]
        )

    def _pads_on(self, net: str, layer: str) -> List[Item]:
        """Pads of a net with a centre on their copper, smallest first."""

        def size(i: Item) -> float:
            x0, y0, x1, y1 = self._box_of(i.pts)
            return (x1 - x0) * (y1 - y0)

        return sorted(
            (
                i
                for i in self.net_items[net]
                if i.kind == "pad"
                and layer in i.layers
                and i.center is not None
                and len(i.pts) >= 3
                and in_poly(i.center, i.pts)
            ),
            key=size,
        )

    def _pad_of_end(self, p: Pt, chain: Dict[str, Any], free: bool, pads: List[Item]) -> Any:
        """The pad whose centre a chain's end should move to, or None."""
        inside = [i for i in pads if self._meets(p, p, i.pts, 0.0)]
        if not inside and free:  # the end lies beside the pad, its copper on it
            half = chain["width"] / 2
            inside = [
                i for i in pads if self._meets(p, p, i.pts, half) or dist(p, i.center) <= self.reach
            ]
        if not inside or any(dist(p, i.center) <= EPS for i in inside):
            return None
        return inside[0]

    def _into(self, path: Sequence[Pt], c: Pt) -> List[List[Pt]]:
        """Ways to end a path at c instead of where it ends now, best first."""
        n = len(path)
        out: List[List[Pt]] = []
        for k in range(n - 1, max(-1, n - 7), -1):
            head = list(path[: k + 1])
            if dist(path[k], c) < EPS:
                out.append(head)
                continue
            if self._on_angle((path[k], c)):
                out.append(head + [c])
            out += [head + mid + [c] for mid in self._links(path[k], c, k < n - 1)]
            if k >= 1:  # run on, or turn off earlier, and go straight into the pad
                for dx, dy in ((1.0, 0.0), (0.0, 1.0), (1.0, 1.0), (1.0, -1.0)):
                    x = self._meet(path[k - 1], path[k], c, (c[0] + dx, c[1] + dy))
                    if x is not None and dist(x, c) < dist(path[k], c) + 1.0:
                        out.append(list(path[:k]) + [x, c])
        tidy = [t for t in map(_tidy, out) if len(t) > 1]
        tidy.sort(key=self._cost)
        # at an odd angle only when nothing else fits: it is hidden by the pad
        return tidy + [_tidy(list(path) + [c])]

    def _near_old(self, new: Sequence[Pt], old: Sequence[Pt], slack: float) -> bool:
        """No detour, and no corner far from the track that was there."""
        if length(new) > length(old) + 2 * slack + self.max_detour:
            return False
        return all(
            min(pt_seg(p, a, b) for a, b in zip(old, old[1:])) <= max(self.max_drift, slack)
            for p in new[1:-1]
        )

    def _end_at(self, net: str, chain: Dict[str, Any], last: bool, pad: Item) -> Optional[Dict]:
        """Lead one end of a chain to the pad's centre; a stub to add, if that is how."""
        path = list(chain["path"]) if last else list(reversed(chain["path"]))
        c, layer, width = pad.center, chain["layer"], chain["width"]
        assert c is not None
        end = path[-1]
        # what else met the track inside the pad is still joined, by the pad
        touches = [
            t
            for t in self._touches(net, chain)
            if not (t[0] == "point" and (dist(t[1], end) <= TOUCH or in_poly(t[1], pad.pts)))
        ]
        for new in self._into(path, c):
            if (
                self._near_old(new, path, dist(end, c))
                and all(self._still(t, new) for t in touches)
                and self.clear(net, layer, width, new)
            ):
                chain["path"] = new if last else list(reversed(new))
                return None
        return self._stub(net, layer, width, end, pad)

    def _stub(self, net: str, layer: str, width: float, p: Pt, pad: Item) -> Optional[Dict]:
        """A piece from p to the pad's centre, no wider than the pad."""
        c = pad.center
        assert c is not None
        xs, ys = [q[0] for q in pad.pts], [q[1] for q in pad.pts]
        slim = min(width, max(xs) - min(xs), max(ys) - min(ys))
        for w in (width, max(slim, min(width, self.neck)), min(width, self.neck)):
            if dist(p, c) > EPS and self.clear(net, layer, w, (p, c)):
                return {"layer": layer, "width": w, "path": [p, c], "ids": []}
        return None

    def _center_net(self, net: str) -> None:
        """Lead the tracks of one net that stop on a pad to the pad's centre."""
        chains, rest = self._chains(net)
        pads = {layer: self._pads_on(net, layer) for layer in {c["layer"] for c in chains}}
        vias = [i for i in self.net_items[net] if i.kind == "via"]
        keep: List[Dict[str, Any]] = []
        for c in chains:
            if not self._selected(c["path"]) or not pads[c["layer"]]:
                keep.append(c)
                continue
            goals = []
            for last in (False, True):
                p = c["path"][-1 if last else 0]
                at_via = any(c["layer"] in v.layers and dist(p, v.pts[0]) <= EPS for v in vias)
                free = c["free1" if last else "free0"]
                goals.append(None if at_via else self._pad_of_end(p, c, free, pads[c["layer"]]))
            if goals[0] is not None and goals[0] is goals[1]:
                pad = goals[0]
                to_via = any(
                    c["layer"] in v.layers and self._still(("item", v), c["path"]) for v in vias
                )
                inside = all(in_poly(p, pad.pts) for p in c["path"])
                if inside and not to_via and not (c["free0"] and c["free1"]):
                    continue  # its ends now meet at the centre
                goals[0] = None
            for last, pad in zip((False, True), goals):
                if pad is not None:
                    stub = self._end_at(net, c, last, pad)
                    if stub:
                        keep.append(stub)
            keep.append(c)
        self._store(net, keep, rest)
        for layer, own in pads.items():
            self._center_passing(net, layer, own, vias)

    def _center_passing(self, net: str, layer: str, pads: List[Item], vias: List[Item]) -> None:
        """Pads that a track only crosses or brushes, with no track to their centre."""
        joints = [v.pts[0] for v in vias if layer in v.layers]
        for pad in pads:
            c = pad.center
            assert c is not None
            lines = [s for s in self.segs[net] if s.layer == layer]
            near = [s for s in lines if self._meets(s.a, s.b, pad.pts, s.width / 2)]
            if not near or any(in_poly(v, pad.pts) for v in joints):
                continue
            same = self._overlapping(pad, pads)
            if any(pt_seg(o.center or c, s.a, s.b) <= TOUCH for o in same for s in lines):
                continue
            chains, rest = self._chains(net)
            best: Optional[Tuple[float, int, Dict[str, Any]]] = None
            for chain in chains:
                path = chain["path"]
                if chain["layer"] != layer or not self._selected(path):
                    continue
                for i, (a, b) in enumerate(zip(path, path[1:])):
                    if self._meets(a, b, pad.pts, chain["width"] / 2):
                        d = pt_seg(c, a, b)
                        if best is None or d < best[0]:
                            best = (d, i, chain)
            if best is None:
                continue
            gap, i, chain = best
            new = self._through(net, chain, i, c, gap)
            if new:
                chain["path"] = new
            else:
                a, b = chain["path"][i], chain["path"][i + 1]
                stub = self._stub(net, layer, chain["width"], _foot(c, a, b), pad)
                if stub is None:
                    continue
                chains.append(stub)
            self._store(net, chains, rest)

    def _through(
        self, net: str, chain: Dict[str, Any], i: int, c: Pt, gap: float
    ) -> Optional[List[Pt]]:
        """The chain led through c near its segment i, if that costs little."""
        path = chain["path"]
        touches = self._touches(net, chain)
        limit = self._cost(path) + 8.0
        options = []
        for j in range(max(0, i - 2), i + 1):
            for k in range(i + 1, min(len(path), i + 4)):
                if min(dist(path[j], c), dist(path[k], c)) < EPS:
                    continue
                for before in self._links(path[j], c, False):
                    for after in self._links(c, path[k], False):
                        new = _tidy(path[: j + 1] + before + [c] + after + path[k:])
                        if self._cost(new) < limit and self._near_old(new, path, gap):
                            options.append(new)
        for new in sorted(options, key=self._cost):
            if all(self._still(t, new) for t in touches) and self.clear(
                net, chain["layer"], chain["width"], new
            ):
                return new
        return None

    def center_ends(self, names: Iterable[str], deadline: float = math.inf) -> None:
        """Lead the tracks of these nets to the centres of their pads."""
        for net in names:
            if time.monotonic() > deadline:
                self.timed_out = True
                return
            saved = list(self.segs[net])
            self._center_net(net)
            if self._pieces(net, self.segs[net]) > self._pieces(net, saved):
                self.segs[net] = saved
                self._index_net(net)

    def off_center(self, names: Iterable[str]) -> List[Tuple[str, str, Pt]]:
        """Pads that tracks touch without one reaching the centre."""
        out = []
        for net in names:
            for layer in sorted({s.layer for s in self.segs[net]}):
                lines = [s for s in self.segs[net] if s.layer == layer]
                pads = self._pads_on(net, layer)
                joints = [
                    i.pts[0] for i in self.net_items[net] if i.kind == "via" and layer in i.layers
                ]
                for pad in pads:
                    if (
                        any(self._meets(s.a, s.b, pad.pts, s.width / 2) for s in lines)
                        and not any(in_poly(v, pad.pts) for v in joints)
                        and not any(
                            pt_seg(o.center or s.a, s.a, s.b) <= TOUCH
                            for o in self._overlapping(pad, pads)
                            for s in lines
                        )
                    ):
                        out.append((net, layer, pad.center or pad.pts[0]))
        return out

    # -- one chain -----------------------------------------------------

    def _selected(self, path: Sequence[Pt]) -> bool:
        if self.box is None:
            return True
        x0, y0, x1, y1 = self.box
        return all(x0 <= p[0] <= x1 and y0 <= p[1] <= y1 for p in path)

    # What a corner sharper than 45 degrees costs. More than a short diagonal
    # across it (7), less than one under TINY mm (11), which nobody would see.
    SHARP = 10.5
    TINY = 0.1

    # Cosine of the turn below which a corner counts as square or sharper.
    SQUARE = 0.17

    @staticmethod
    def turn(p: Pt, q: Pt, r: Pt) -> float:
        """Cosine of the change of direction at q: 1 straight on, 0 square."""
        u, v = (q[0] - p[0], q[1] - p[1]), (r[0] - q[0], r[1] - q[1])
        return (u[0] * v[0] + u[1] * v[1]) / (math.hypot(*u) * math.hypot(*v))

    def _sharp(self, path: Sequence[Pt]) -> List[bool]:
        """For each point of a path: is there a corner of about 90 degrees or more?"""
        inner = [self.turn(p, q, r) < self.SQUARE for p, q, r in zip(path, path[1:], path[2:])]
        return [False] + inner + [False]

    def _cost(self, path: Sequence[Pt]) -> float:
        cost = 2.0 * length(path)
        for p, q in zip(path, path[1:]):
            d = dist(p, q)
            cost += 1.0
            if d < self.min_length - EPS:
                cost += 10.0 if d < self.TINY - EPS else 6.0
        for p, q, r in zip(path, path[1:], path[2:]):
            cos = self.turn(p, q, r)
            if cos < -self.SQUARE:
                cost += 40.0
            elif cos < 0.6:
                cost += self.SHARP if self.corners else 5.0
        return cost

    # How far, in mm, the diagonal of a link may slide from either extreme.
    SLIDES = (0.05, 0.1, 0.15, 0.2, 0.3, 0.4, 0.6, 0.8, 1.2)

    @classmethod
    def _links(cls, a: Pt, b: Pt, rich: bool = True) -> List[List[Pt]]:
        """Octilinear ways from a to b: the points strictly between them.

        Besides the two plain doglegs this offers the same link with its
        diagonal slid along, and corners cut by a shorter diagonal. Those are
        what gets a track past a pad corner without a jog.
        """
        dx, dy = b[0] - a[0], b[1] - a[1]
        ax, ay = abs(dx), abs(dy)
        sx, sy = math.copysign(1.0, dx), math.copysign(1.0, dy)
        if ax < EPS or ay < EPS or abs(ax - ay) < EPS:
            out: List[List[Pt]] = [[]]
        else:
            m = min(ax, ay)
            out = [[(a[0] + sx * m, a[1] + sy * m)], [(b[0] - sx * m, b[1] - sy * m)]]
        if not rich or ax < EPS or ay < EPS:
            return out
        m, over = min(ax, ay), abs(ax - ay)
        hx, hy = (sx, 0.0) if ax > ay else (0.0, sy)
        for t in {v for d in cls.SLIDES for v in (d, over - d) if EPS < v < over - EPS}:
            p = (a[0] + hx * t, a[1] + hy * t)
            out.append([p, (p[0] + sx * m, p[1] + sy * m)])
        for k in {v for d in cls.SLIDES for v in (d, m - d) if EPS < v < m - EPS}:
            out.append([(b[0] - sx * k, a[1]), (b[0], a[1] + sy * k)])
            out.append([(a[0], b[1] - sy * k), (a[0] + sx * k, b[1])])
        return out

    @staticmethod
    def _meet(a: Pt, b: Pt, c: Pt, d: Pt) -> Optional[Pt]:
        """Where the line through a, b crosses the line through c, d."""
        u, v = (b[0] - a[0], b[1] - a[1]), (d[0] - c[0], d[1] - c[1])
        den = u[0] * v[1] - u[1] * v[0]
        if abs(den) < 1e-3 * math.hypot(*u) * math.hypot(*v):
            return None
        t = ((c[0] - a[0]) * v[1] - (c[1] - a[1]) * v[0]) / den
        return (round(a[0] + t * u[0], 6), round(a[1] + t * u[1], 6))

    def _touches(self, net: str, chain: Dict[str, Any]) -> List[Tuple[str, Any]]:
        """What the chain is joined to along its way, besides its own ends."""
        path, layer = chain["path"], chain["layer"]
        out: List[Tuple[str, Any]] = []
        for item in self.net_items[net]:
            if layer in item.layers and any(
                self._meets(a, b, item.pts, item.r) for a, b in zip(path, path[1:])
            ):
                out.append(("item", item))
                # a track through the centre of a pad stays there
                c = item.center if item.kind == "pad" else None
                if c and any(pt_seg(c, a, b) <= TOUCH for a, b in zip(path, path[1:])):
                    out.append(("point", c))
        own = {frozenset((self._k(a), self._k(b))) for a, b in zip(path, path[1:])}
        for s in self.segs[net]:
            if s.layer != layer or frozenset((self._k(s.a), self._k(s.b))) in own:
                continue
            for p in (s.a, s.b):
                if any(pt_seg(p, a, b) <= TOUCH for a, b in zip(path, path[1:])):
                    out.append(("point", p))
        return out

    def _still(self, touch: Tuple[str, Any], path: Sequence[Pt]) -> bool:
        kind, what = touch
        if kind == "point":
            return any(pt_seg(what, a, b) <= TOUCH for a, b in zip(path, path[1:]))
        return any(self._meets(a, b, what.pts, what.r) for a, b in zip(path, path[1:]))

    def _end_points(self, net: str, chain: Dict[str, Any], last: bool) -> List[Pt]:
        """Other places in the same pad or via where a loose end may stop."""
        if not chain["free1" if last else "free0"]:
            return []
        p = chain["path"][-1 if last else 0]
        for item in self.net_items[net]:
            if item.kind == "via" and chain["layer"] in item.layers:
                if EPS < dist(p, item.pts[0]) <= item.r:
                    return [item.pts[0]]
        for item in self.net_items[net]:
            if item.kind != "pad" or chain["layer"] not in item.layers or len(item.pts) < 3:
                continue
            if not in_poly(p, item.pts) or item.center is None:
                continue
            c = item.center
            if self.centers:
                return [c] if dist(p, c) > TOUCH and in_poly(c, item.pts) else []
            out = [c, (c[0], p[1]), (p[0], c[1])]
            return [q for q in out if dist(p, q) > EPS and in_poly(q, item.pts)]
        return []

    def _cuts(self, a: Pt, corner: Pt, b: Pt) -> List[List[Pt]]:
        """Ways to cut a corner between a and b with a diagonal, of several sizes."""
        la, lb = dist(a, corner), dist(b, corner)
        least = self.min_length / math.sqrt(2)
        sizes = [least * k for k in (1.0, 1.5, 2.0, 3.0, 5.0, 8.0)]
        sizes += [la, lb, la - self.min_length, lb - self.min_length]
        return [
            [_toward(corner, a, size), _toward(corner, b, size)]
            for size in sizes
            if least - EPS <= size <= min(la, lb) + EPS
        ]

    def _options(
        self, net: str, chain: Dict[str, Any], limit: float, short_only: bool = True
    ) -> List[Tuple[float, List[Pt]]]:
        """Other ways to draw a chain that cost less than ``limit``, best first."""
        path: List[Pt] = list(chain["path"])
        n = len(path)
        sharp = self._sharp(path) if self.corners else [False] * n
        short = [
            dist(path[i], path[i + 1]) < self.min_length - EPS or sharp[i] or sharp[i + 1]
            for i in range(n - 1)
        ]
        ends0 = self._end_points(net, chain, False)
        ends1 = self._end_points(net, chain, True)
        longest = chain.setdefault("length0", length(path)) + self.max_detour
        first, last = path[0], path[-1]
        seen = set()
        out: List[Tuple[float, List[Pt]]] = []

        def offer(new: List[Pt]) -> None:
            tidy = _tidy(new)
            key = tuple((round(x, 5), round(y, 5)) for x, y in tidy)
            if len(tidy) < 2 or key in seen:
                return
            seen.add(key)
            # moving an end within its own pad is not a detour
            moved = dist(tidy[0], first) + dist(tidy[-1], last)
            if length(tidy) > longest + moved:
                return
            cost = self._cost(tidy)
            if cost >= limit:
                return
            # stay close to the routing that is there
            drift = max(
                (min(pt_seg(p, a, b) for a, b in zip(path, path[1:])) for p in tidy[1:-1]),
                default=0.0,
            )
            if drift <= self.max_drift:
                out.append((cost + 3.0 * drift, tidy))

        for i in range(1, n - 1):
            if sharp[i]:
                for cut in self._cuts(path[i - 1], path[i], path[i + 1]):
                    offer(path[:i] + cut + path[i + 1 :])
        for i in range(n - 1):
            for j in range(i + 1, min(n, i + 14)):
                if short_only and not any(short[max(0, i - 1) : j + 1]):
                    continue
                heads = [path[i]] + (ends0 if i == 0 else [])
                tails = [path[j]] + (ends1 if j == n - 1 else [])
                rich = dist(path[i], path[j]) < 8.0
                for a in heads:
                    for b in tails:
                        if dist(a, b) < EPS:
                            continue
                        if self._on_angle((a, b)):
                            offer(path[:i] + [a, b] + path[j + 1 :])
                        for mid in self._links(a, b, rich):
                            offer(path[:i] + [a] + mid + [b] + path[j + 1 :])
                if i >= 1 and j + 1 < n:
                    x = self._meet(path[i - 1], path[i], path[j], path[j + 1])
                    if x is not None:
                        offer(path[:i] + [x] + path[j + 1 :])
                # run on in the same direction, then square into the pad
                if i >= 1 and j == n - 1:
                    for b in ends1:
                        for c in ((b[0], b[1] + 1.0), (b[0] + 1.0, b[1])):
                            x = self._meet(path[i - 1], path[i], b, c)
                            if x is not None and dist(x, b) < 1.5:
                                offer(path[:i] + [x, b])
                if i == 0 and j + 1 < n:
                    for a in ends0:
                        for c in ((a[0], a[1] + 1.0), (a[0] + 1.0, a[1])):
                            x = self._meet(a, c, path[j], path[j + 1])
                            if x is not None and dist(x, a) < 1.5:
                                offer([a, x] + path[j + 1 :])
        out.sort(key=lambda o: o[0])
        return out

    def _untidy(self, path: Sequence[Pt]) -> bool:
        """Does a chain hold a short segment, or a square corner to cut?"""
        if any(dist(p, q) < self.min_length - EPS for p, q in zip(path, path[1:])):
            return True
        return self.corners and any(self._sharp(path))

    def _strays(self, net: str, layer: str, path: Sequence[Pt]) -> bool:
        """True when a corner has left the neighbourhood of the original copper."""
        old = [s for s in self.original[net] if s.layer == layer]
        return any(
            min((pt_seg(p, s.a, s.b) for s in old), default=0.0) > self.max_drift
            for p in path[1:-1]
        )

    def _first_fit(
        self, net: str, chain: Dict[str, Any], limit: float, short_only: bool = True
    ) -> Optional[List[Pt]]:
        touches = self._touches(net, chain)
        for _cost, new in self._options(net, chain, limit, short_only)[:400]:
            fitted = self._fit(net, chain["layer"], chain["width"], new)
            if (
                fitted is not None
                and self._cost(fitted) < limit
                and all(self._still(t, fitted) for t in touches)
                and not self._strays(net, chain["layer"], fitted)
            ):
                return fitted
        return None

    def _simplify_chain(self, net: str, chain: Dict[str, Any]) -> bool:
        if not self._selected(chain["path"]):
            return False
        changed = False
        for _ in range(4 * len(chain["path"]) + 8):
            if not self._untidy(chain["path"]):
                break
            new = self._first_fit(net, chain, self._cost(chain["path"]) - 0.2)
            if new is None:
                break
            chain["path"] = new
            changed = True
        return changed

    # -- pushing neighbours aside ---------------------------------------

    # Farthest (mm) a neighbour is asked to move to let a straighter track by.
    PUSH = 0.12

    def _blockers(
        self, net: str, layer: str, width: float, path: Sequence[Pt]
    ) -> List[Tuple[float, Any, Pt]]:
        """Everything in the way: how far it must move, what it is, and which way."""
        own = self.clearance(net)
        half = width / 2
        found: Dict[Any, Tuple[float, Any, Pt]] = {}
        for a, b in zip(path, path[1:]):
            for other, pts, r, c, ref in self.index.near(
                layer, (a, b), half + max(own, self.max_clear)
            ).values():
                if other == net:
                    continue
                need = half + r + (max(own, c) if other is not None else c)
                if self._beyond(a, b, pts, need):
                    continue
                d = seg_shape(a, b, pts)
                if d >= need - EPS:
                    continue
                if d < EPS or ref is None:
                    return [(9.9, None, (0.0, 0.0))]
                p, q = _nearest(a, b, pts)
                away = ((q[0] - p[0]) / d, (q[1] - p[1]) / d)
                if ref not in found or found[ref][0] < need - d:
                    found[ref] = (need - d, ref, away)
        return sorted(found.values(), key=lambda f: -f[0])

    def _allowed(self, net: str) -> bool:
        return self.nets is None or net in self.nets

    def _push_chain(self, net: str, index: int, deadline: float) -> bool:
        """Straighten one chain by moving a via or a track beside it a little."""
        chain = self._chains(net)[0][index]
        path = chain["path"]
        base = self._cost(path)
        touches = self._touches(net, chain)
        tried = 0
        self.undo.clear()
        for _cost, new in self._options(net, chain, base - 1.0)[:200]:
            if tried >= 12 or time.monotonic() > deadline:
                return False
            hits = self._blockers(net, chain["layer"], chain["width"], new)
            if not hits or hits[0][0] > self.PUSH or len(hits) > 4:
                continue
            if not all(self._still(t, new) for t in touches):
                continue
            if self._strays(net, chain["layer"], new):
                continue
            tried += 1
            if self._try_push(net, index, new):
                return True
        return False

    def _try_push(self, net: str, index: int, new: List[Pt]) -> bool:
        mark = len(self.undo)
        chains, rest = self._chains(net)
        layer, width = chains[index]["layer"], chains[index]["width"]
        chains[index]["path"] = new
        self._store(net, chains, rest)
        if self._make_room(net, layer, width, new, self.PUSH_DEPTH, (net,)):
            # the log's oldest entry for a net is how it was before
            old: Dict[str, List[Seg]] = {}
            vias: Dict[Any, Item] = {}
            for kind, a, b in reversed(self.undo[mark:]):
                if kind == "net":
                    old[a] = b
                else:
                    vias[a.id] = a
            now = {n: self.segs[n] for n in old}
            after = sum(self._net_cost(n) for n in old)
            after_pieces = {n: self._pieces(n, now[n]) for n in old}
            log = self.undo[mark:]
            self._rollback(mark)
            before = sum(self._net_cost(n) for n in old)
            fine = after < before - 0.5 and all(
                after_pieces[n] <= self._pieces(n, self.segs[n]) for n in old
            )
            if fine:
                latest: Dict[Any, Item] = {}
                for kind, a, b in log:
                    if kind == "via":
                        latest[a.id] = b
                for i, was in vias.items():
                    self._put_via(was, latest[i])
                for n, segs in now.items():
                    self.segs[n] = segs
                    self._index_net(n)
                return True
            return False
        self._rollback(mark)
        return False

    # How many neighbours deep a push may travel.
    PUSH_DEPTH = 2

    def _make_room(
        self,
        net: str,
        layer: str,
        width: float,
        path: Sequence[Pt],
        depth: int,
        busy: Tuple[str, ...],
    ) -> bool:
        """Move what is in the way of a path that is already on the board."""
        for _ in range(6):
            hits = self._blockers(net, layer, width, path)
            if not hits:
                return True
            by, ref, away = hits[0]
            if ref is None or by > self.PUSH or ref.net in busy or not self._allowed(ref.net):
                return False
            if isinstance(ref, Item):
                # straight away first; else along one axis, if a neighbour
                # on the other axis leaves no room
                ways = [(by + 0.0005, away)]
                for x, y in ((away[0], 0.0), (0.0, away[1])):
                    part = abs(x + y)
                    if 0.3 < part < 0.99:
                        ways.append(((by + 0.0005) / part, (x / part, y / part)))
                for far, way in ways:
                    mark = len(self.undo)
                    if self._move_via(ref, far, way, depth - 1, busy):
                        break
                    self._rollback(mark)
                else:
                    return False
            elif not self._yield_track(ref, depth - 1, busy):
                return False
        return False

    def _pushable(self, net: str, c: Dict[str, Any], path: Sequence[Pt]) -> bool:
        hits = self._blockers(net, c["layer"], c["width"], path)
        return bool(hits) and len(hits) <= 4 and hits[0][0] <= self.PUSH

    def _net_cost(self, net: str) -> float:
        chains, _rest = self._chains(net)
        return sum(self._cost(c["path"]) for c in chains)

    def _yield_track(self, seg: Seg, depth: int, busy: Tuple[str, ...]) -> bool:
        """Redraw the chain a track belongs to so that it fits again."""
        net = seg.net
        chains, rest = self._chains(net)
        key = _shape(seg)
        for c in chains:
            if c["layer"] != seg.layer or not any(
                _shape(Seg(None, net, seg.layer, a, b, c["width"])) == key
                for a, b in zip(c["path"], c["path"][1:])
            ):
                continue
            if not self._selected(c["path"]):
                return False
            touches = self._touches(net, c)
            new = self._fit(net, c["layer"], c["width"], list(c["path"]))
            if new is None or not all(self._still(t, new) for t in touches):
                limit = self._cost(c["path"]) + 4.0
                new = self._first_fit(net, c, limit, False)
                if new is None and depth > 0:
                    options = [o for _c, o in self._options(net, c, limit, False)[:120]]
                    return self._push_on(net, chains, rest, c, options, touches, depth, busy)
            if new is None:
                return False
            c["path"] = new
            self._store(net, chains, rest)
            return True
        return False

    def _push_on(
        self,
        net: str,
        chains: List[Dict[str, Any]],
        rest: List[Seg],
        c: Dict[str, Any],
        options: Sequence[List[Pt]],
        touches: Sequence[Tuple[str, Any]],
        depth: int,
        busy: Tuple[str, ...],
    ) -> bool:
        """Nothing fits: try a few near misses and push their neighbours too."""
        tried = 0
        was = c["path"]
        for option in options:
            if tried >= 4:
                break
            if not self._pushable(net, c, option) or not all(
                self._still(t, option) for t in touches
            ):
                continue
            tried += 1
            mark = len(self.undo)
            c["path"] = option
            self._store(net, chains, rest)
            if self._make_room(net, c["layer"], c["width"], option, depth, busy + (net,)):
                return True
            self._rollback(mark)
            c["path"] = was
        return False

    def _move_via(self, via: Item, by: float, away: Pt, depth: int, busy: Tuple[str, ...]) -> bool:
        """Shift a via and redraw the tracks that end on it."""
        net, old = str(via.net), via.pts[0]
        new = (round(old[0] + away[0] * by, 4), round(old[1] + away[1] * by, 4))
        if dist(new, self.via_home[via.id]) > self.max_via_shift + EPS:
            return False
        if self.box is not None and not self._selected([old, new]):
            return False
        own = self.clearance(net)
        for layer in via.layers:
            for other, pts, r, c, ref in self.index.near(
                layer, (new,), via.r + max(own, self.max_clear)
            ).values():
                d = seg_shape(new, new, pts) - r
                if other == net:
                    if ref is None or (isinstance(ref, Item) and ref.id != via.id):
                        # never onto a pad, nor close to another via's hole
                        if d < via.r + (0.05 if ref is not None else 0.0) - EPS:
                            return False
                    continue
                if d < via.r + (max(own, c) if other is not None else c) - EPS:
                    return False
        chains, rest = self._chains(net)
        if any(s.layer in via.layers and pt_seg(old, s.a, s.b) <= via.r for s in rest):
            return False
        moved = via._replace(pts=(new,))
        ends = []
        for c in chains:
            if c["layer"] not in via.layers:
                continue
            at = [dist(c["path"][e], old) <= via.r for e in (0, -1)]
            if at[0] and at[1]:
                return False
            if at[0] or at[1]:
                ends.append((c, at[1]))
            elif any(pt_seg(old, a, b) <= via.r for a, b in zip(c["path"], c["path"][1:])):
                return False
        self._swap_via(via, moved)
        for c, last in ends:
            if not self._selected(c["path"]):
                return False
            path = list(reversed(c["path"])) if last else list(c["path"])
            limit = self._cost(path) + 8.0
            touches = [
                t
                for t in self._touches(net, {**c, "path": path[1:] if len(path) > 2 else path})
                if not (t[0] == "item" and t[1].kind == "via" and t[1].id == via.id)
                and not (t[0] == "point" and dist(t[1], old) <= via.r)
            ]
            options = []
            for j in range(1, min(len(path), 7)):
                tail = path[j:]
                if self._on_angle((new, path[j])):
                    options.append(_tidy([new] + tail))
                options += [_tidy([new] + m + tail) for m in self._links(new, path[j])]
                if j + 1 < len(path):
                    for c2 in ((1.0, 0.0), (0.0, 1.0), (1.0, 1.0), (1.0, -1.0)):
                        x = self._meet(new, (new[0] + c2[0], new[1] + c2[1]), path[j], path[j + 1])
                        if x is not None and dist(x, new) < dist(new, path[j + 1]) + 0.5:
                            options.append(_tidy([new, x] + path[j + 1 :]))
            options = [o for o in options if len(o) > 1 and self._cost(o) < limit]
            options.sort(key=self._cost)
            for option in options[:60]:
                fitted = self._fit(net, c["layer"], c["width"], option)
                if fitted is not None and all(self._still(t, fitted) for t in touches):
                    c["path"] = list(reversed(fitted)) if last else fitted
                    self._store(net, chains, rest)
                    break
            else:
                if depth < 1:
                    return False
                turned = [list(reversed(o)) if last else o for o in options]
                if not self._push_on(net, chains, rest, c, turned, touches, depth, busy):
                    return False
        return True

    # -- nets ----------------------------------------------------------

    def _store(self, net: str, chains: List[Dict[str, Any]], rest: List[Seg]) -> None:
        self.undo.append(("net", net, self.segs[net]))
        out = list(rest)
        for c in chains:
            ids = list(c["ids"])
            for a, b in zip(c["path"], c["path"][1:]):
                out.append(Seg(ids.pop(0) if ids else None, net, c["layer"], a, b, c["width"]))
        self.segs[net] = out
        self._index_net(net)

    def _pieces(self, net: str, segs: Sequence[Seg]) -> int:
        """Number of separate copper pieces that hold at least one pad."""
        nodes: List[Tuple[Tuple[str, ...], Tuple[Pt, ...], float, bool]] = [
            (i.layers, i.pts, i.r, i.kind == "pad") for i in self.net_items[net]
        ]
        nodes += [((s.layer,), (s.a, s.b), s.width / 2, False) for s in segs]
        parent = list(range(len(nodes)))

        def find(i: int) -> int:
            while parent[i] != i:
                parent[i] = parent[parent[i]]
                i = parent[i]
            return i

        index = _Index()
        for i, (layers, pts, r, _pad) in enumerate(nodes):
            for layer in layers:
                for (j,) in index.near(layer, pts, r).values():
                    if find(i) == find(j):
                        continue
                    q, reach = nodes[j][1], r + nodes[j][2] + EPS
                    if len(q) <= 2 and self._beyond(q[0], q[-1], pts, reach + EPS):
                        continue
                    if len(pts) <= 2 and self._beyond(pts[0], pts[-1], q, reach + EPS):
                        continue
                    if self._pad_gap(pts, q) <= reach:
                        parent[find(i)] = find(j)
                index.add(layer, pts, r, (i,))
        return len({find(i) for i, n in enumerate(nodes) if n[3]})

    def _square_corners(self, names: Sequence[str]) -> List[Tuple[str, str, Pt]]:
        """Corners of 90 degrees or more along a track, not at a pad, via, or branch."""
        out = []
        for net in names:
            for c in self._chains(net)[0]:
                path = _tidy(c["path"])
                for p, sharp in zip(path, self._sharp(path)):
                    if sharp and not any(
                        c["layer"] in i.layers and _shape_gap((p,), i.pts) <= i.r + EPS
                        for i in self.net_items[net]
                    ):
                        out.append((net, c["layer"], p))
        return out

    # Straightening one net can make room for the next, so nets are revisited.
    PASSES = 6

    def _straighten(self, names: Sequence[str], deadline: float) -> None:
        for _ in range(self.PASSES):
            again = False
            for net in sorted(names):
                if net in self.restored or time.monotonic() > deadline:
                    continue
                saved = list(self.segs[net])
                self._drop_inside(net)
                self._merge_widths(net)
                chains, rest = self._chains(net)
                for c in chains:
                    if self._simplify_chain(net, c):
                        # later chains of this net must see the new copper
                        self._store(net, chains, rest)
                if {_shape(s) for s in self.segs[net]} == {_shape(s) for s in saved}:
                    continue
                if self._pieces(net, self.segs[net]) > self._pieces(net, saved):
                    self.segs[net] = saved
                    self._index_net(net)
                    self.restored.append(net)
                else:
                    again = True
            if not again:
                return

    def _push_all(self, names: Sequence[str], deadline: float) -> bool:
        pushed = False
        for net in sorted(names):
            if net in self.restored:
                continue
            index = 0
            chains = self._chains(net)[0]
            while index < len(chains):
                if time.monotonic() > deadline:
                    self.timed_out = True
                    return pushed
                chain = chains[index]
                if (
                    self._untidy(chain["path"])
                    and self._selected(chain["path"])
                    and self._push_chain(net, index, deadline)
                ):
                    pushed = True
                    chains = self._chains(net)[0]
                else:
                    index += 1
        return pushed

    def run(self) -> Dict[str, Any]:
        names = [n for n in self.segs if self._allowed(n)]
        before_all = [s for n in names for s in self.original[n]]
        self.restored: List[str] = []
        self.timed_out = False
        touched: List[str] = []
        square_before = self._square_corners(names)
        missed_before = self.off_center(names) if self.centers else []
        deadline = time.monotonic() + self.time_limit
        if self.centers:
            self.center_ends(names, deadline)
        self._straighten(names, deadline)
        if self.max_via_shift > 0:
            for _ in range(3):
                if not self._push_all(names, deadline):
                    break
                self._straighten(names, deadline)
        result: Dict[str, Any] = {"restored": self.restored, "nets": {}}
        for net in names:
            old = {s.id: s for s in self.original[net]}
            keep, add = {}, []
            for s in self.segs[net]:
                if s.id is not None and s.id in old and s.id not in keep:
                    keep[s.id] = s
                else:
                    add.append(s)
            change = [s for i, s in keep.items() if _shape(s) != _shape(old[i])]
            gone = [i for i in old if i not in keep]
            if change or gone or add:
                touched.append(net)
                result["nets"][net] = {"change": change, "remove": gone, "add": add}
        after_all = [s for n in names for s in self.segs[n]]

        def count(segs: Sequence[Seg]) -> int:
            return sum(1 for s in segs if dist(s.a, s.b) < self.min_length - EPS)

        left = [s for s in after_all if dist(s.a, s.b) < self.min_length - EPS]
        square = self._square_corners(names)
        result["summary"] = {
            "segmentsBefore": len(before_all),
            "segmentsAfter": len(after_all),
            "shortBefore": count(before_all),
            "shortAfter": count(after_all),
            "lengthBeforeMm": round(sum(dist(s.a, s.b) for s in before_all), 3),
            "lengthAfterMm": round(sum(dist(s.a, s.b) for s in after_all), 3),
            "netsChanged": len(touched),
            "squareCornersBefore": len(square_before),
            "squareCornersAfter": len(square),
        }
        if self.centers:
            result["offCenter"] = self.off_center(names)
            result["summary"]["padsOffCenterBefore"] = len(missed_before)
            result["summary"]["padsOffCenterAfter"] = len(result["offCenter"])
        result["square"] = square
        result["left"] = left
        result["timedOut"] = self.timed_out
        result["vias"] = [
            (i.id, self.via_home[i.id], i.pts[0])
            for own in self.net_items.values()
            for i in own
            if i.movable and dist(i.pts[0], self.via_home[i.id]) > EPS
        ]
        return result


def _shape(s: Seg) -> Tuple:
    return (s.layer, s.width, *sorted((s.a, s.b)))


def _shape_gap(p: Sequence[Pt], q: Sequence[Pt]) -> float:
    """Distance between two shapes given as point, line, or polygon."""
    if len(p) > len(q):
        p, q = q, p
    if len(p) == 1:
        return seg_shape(p[0], p[0], q)
    if len(p) == 2:
        return seg_shape(p[0], p[1], q)
    if in_poly(q[0], p):
        return 0.0
    return min(seg_shape(p[i - 1], p[i], q) for i in range(len(p)))


def _foot(p: Pt, a: Pt, b: Pt) -> Pt:
    """The point of segment a-b nearest to p."""
    dx, dy = b[0] - a[0], b[1] - a[1]
    t = ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / (dx * dx + dy * dy)
    t = max(0.0, min(1.0, t))
    return (round(a[0] + t * dx, 6), round(a[1] + t * dy, 6))


def _toward(p: Pt, q: Pt, d: float) -> Pt:
    """The point d along the way from p to q."""
    t = d / dist(p, q)
    return (p[0] + (q[0] - p[0]) * t, p[1] + (q[1] - p[1]) * t)


def _nearest(a: Pt, b: Pt, pts: Sequence[Pt]) -> Tuple[Pt, Pt]:
    """Closest points of segment a-b and a shape that does not touch it."""

    def on(p: Pt, u: Pt, v: Pt) -> Pt:
        dx, dy = v[0] - u[0], v[1] - u[1]
        d2 = dx * dx + dy * dy
        t = 0.0 if d2 < EPS * EPS else ((p[0] - u[0]) * dx + (p[1] - u[1]) * dy) / d2
        t = max(0.0, min(1.0, t))
        return (u[0] + t * dx, u[1] + t * dy)

    best: Optional[Tuple[float, Pt, Pt]] = None
    sides = [(pts[0], pts[0])] if len(pts) == 1 else [(pts[0], pts[1])]
    if len(pts) > 2:
        sides = [(pts[i - 1], pts[i]) for i in range(len(pts))]
    for u, v in sides:
        for p, q in (
            (a, on(a, u, v)),
            (b, on(b, u, v)),
            (on(u, a, b), u),
            (on(v, a, b), v),
        ):
            d = dist(p, q)
            if best is None or d < best[0]:
                best = (d, p, q)
    assert best is not None
    return best[1], best[2]


def _tidy(path: Sequence[Pt]) -> List[Pt]:
    """Drop repeated points and points in the middle of a straight run."""
    out: List[Pt] = []
    for p in path:
        if out and dist(out[-1], p) < EPS:
            continue
        while len(out) >= 2:
            a, b = out[-2], out[-1]
            u, v = (b[0] - a[0], b[1] - a[1]), (p[0] - b[0], p[1] - b[1])
            if (
                abs(u[0] * v[1] - u[1] * v[0]) < 1e-4 * math.hypot(*u) * math.hypot(*v)
                and u[0] * v[0] + u[1] * v[1] > 0
            ):
                out.pop()
            else:
                break
        out.append(p)
    return out
