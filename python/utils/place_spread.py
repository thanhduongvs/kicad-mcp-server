"""Give placed parts room: a minimum spacing, round coordinates, short nets.

Plain geometry in millimetres; it does not import pcbnew, so it can be tested
without KiCad. Parts are boxes (their courtyards) on one side of the board.
The search takes a few neighbouring parts off the board, puts each back at the
best free place, and keeps the result when it is better. "Best" weighs:

- a decoupling capacitor stays near the IC pin it serves,
- small nets stay short (distance to the nearest pad of the net),
- a part stays near where it was,
- parts line up with their neighbours.

Every position is a multiple of ``grid``. Spacing is never traded for length:
only a part with no free place left anywhere gets a smaller gap, and it is
reported in ``tight``.
"""

import math
import random
import re
import time
from collections import defaultdict
from dataclasses import dataclass, field
from typing import Any, Dict, List, Optional, Sequence, Tuple

from utils.track_simplify import in_poly, seg_shape

Pt = Tuple[float, float]
Box = Tuple[float, float, float, float]

EPS = 1e-6
GROUND = re.compile(r"(^|[^A-Z])[A-Z]{0,3}GND|VSS|GROUND", re.I)
RAIL = 9  # a net with this many pads is a supply rail: it can be tapped anywhere


@dataclass
class Part:
    """A footprint. ``box`` and ``pads`` are in its own frame, at 0 degrees."""

    ref: str
    side: str  # "F" or "B"
    x: float
    y: float
    angle: float
    box: Box
    pads: List[Tuple[str, float, float]] = field(default_factory=list)  # net, x, y
    movable: bool = False
    through: List[Box] = field(default_factory=list)  # drilled pads: block both sides


@dataclass
class Keepout:
    """An area parts must not cover. ``pts`` is a polygon, or two box corners."""

    sides: str  # "F", "B", or "FB"
    pts: Sequence[Pt]
    gap: float = 0.0


def turn(x: float, y: float, angle: float) -> Pt:
    """KiCad's rotation: y runs down, a positive angle is counter-clockwise."""
    a = math.radians(angle)
    c, s = round(math.cos(a), 12), round(math.sin(a), 12)
    return (x * c + y * s, -x * s + y * c)


def turn_box(box: Box, angle: float) -> Box:
    pts = [turn(x, y, angle) for x in (box[0], box[2]) for y in (box[1], box[3])]
    xs, ys = [p[0] for p in pts], [p[1] for p in pts]
    return (min(xs), min(ys), max(xs), max(ys))


def gap(a: Box, b: Box) -> float:
    """Distance between two boxes; below zero when they overlap."""
    dx = max(a[0] - b[2], b[0] - a[2])
    dy = max(a[1] - b[3], b[1] - a[3])
    if dx > 0 and dy > 0:
        return math.hypot(dx, dy)
    return max(dx, dy)


def _far(dx: float, dy: float) -> float:
    """Length of a track with 45 degree turns."""
    dx, dy = abs(dx), abs(dy)
    return dx + 0.414 * dy if dx > dy else dy + 0.414 * dx


def _wide(box: Box) -> bool:
    return box[2] - box[0] > box[3] - box[1]


def is_ground(net: str) -> bool:
    return bool(GROUND.search(net))


class Spreader:
    HOLE_GAP = 0.5  # courtyard to a drilled pad of a part on the other side
    HOLD = 0.15  # cost of a millimetre away from where the part was
    TETHER = 1.5  # cost of a millimetre between a capacitor and its pin ...
    FREE = 2.5  # ... which grows faster beyond this distance
    ALIGN = 0.25  # worth of lining up with a neighbour, at most twice

    def __init__(
        self,
        parts: Sequence[Part],
        outline: Sequence[Sequence[Pt]] = (),
        keepouts: Sequence[Keepout] = (),
        spacing: float = 1.0,
        grid: float = 0.1,
        edge: float = 0.5,
        bounds: Optional[Box] = None,
        rotations: Sequence[float] = (0, 90, 180, 270),
        rounds: int = 300,
        reach: float = 8.0,
        hold: Optional[float] = None,
        time_limit: float = 120.0,
    ) -> None:
        self.parts = {p.ref: p for p in parts}
        self.outline = [list(o) for o in outline if len(o) >= 3]
        self.keepouts = list(keepouts)
        self.spacing = spacing
        self.grid = grid
        self.edge = edge
        self.bounds = bounds
        self.rotations = [float(r) for r in rotations]
        self.rounds = rounds
        self.reach = reach
        self.hold = self.HOLD if hold is None else hold
        self.time_limit = time_limit
        self.movers = [r for r in self.parts if self.parts[r].movable]
        self.home = {r: (p.x, p.y, p.angle) for r, p in self.parts.items()}
        self.pose: Dict[str, Tuple[float, float, float]] = dict(self.home)
        self.short: Dict[str, float] = {}  # parts given only this share of the spacing
        self._geometry: Dict[Tuple[str, float], Tuple[Box, List[Pt]]] = {}
        self._nets()
        xs = [p[0] for o in self.outline for p in o]
        ys = [p[1] for o in self.outline for p in o]
        self.area: Optional[Box] = bounds
        if xs and bounds is None:
            self.area = (min(xs) + edge, min(ys) + edge, max(xs) - edge, max(ys) - edge)

    # -- nets ----------------------------------------------------------

    def _nets(self) -> None:
        pads: Dict[str, List[Tuple[str, int]]] = defaultdict(list)
        for ref, p in self.parts.items():
            for i, (net, _x, _y) in enumerate(p.pads):
                if net:
                    pads[net].append((ref, i))
        self.signals: Dict[str, List[Tuple[str, int]]] = {
            net: at
            for net, at in pads.items()
            if len({r for r, _ in at}) > 1 and len(at) < RAIL and not is_ground(net)
        }
        self.of: Dict[str, List[Tuple[str, int]]] = defaultdict(list)
        for net, at in self.signals.items():
            for ref, i in at:
                self.of[ref].append((net, i))
        # what holds a capacitor to its pin: part -> (own pad, other part, its pad)
        self.tethers: Dict[str, List[Tuple[int, str, int]]] = defaultdict(list)
        self.tethered: Dict[str, List[str]] = defaultdict(list)
        for ref in self.movers:
            own = self.parts[ref].pads
            if len(own) != 2 or own[0][0] == own[1][0]:
                continue
            grounded = [is_ground(n) for n, _x, _y in own]
            if sum(grounded) != 1:
                continue
            i = grounded.index(False)
            here = self.pad_at(ref, i)
            best = None
            for other, k in pads.get(own[i][0], []):
                if other == ref or len(self.parts[other].pads) < 3:
                    continue
                there = self.pad_at(other, k)
                d = _far(here[0] - there[0], here[1] - there[1])
                if best is None or d < best[0] - EPS:
                    best = (d, other, k)
            if best:
                self.tethers[ref].append((i, best[1], best[2]))
                self.tethered[best[1]].append(ref)

    # -- geometry ------------------------------------------------------

    def _shape(self, ref: str, angle: float) -> Tuple[Box, List[Pt]]:
        key = (ref, angle)
        if key not in self._geometry:
            p = self.parts[ref]
            self._geometry[key] = (
                turn_box(p.box, angle),
                [turn(x, y, angle) for _net, x, y in p.pads],
            )
        return self._geometry[key]

    def pad_at(self, ref: str, i: int) -> Pt:
        x, y, a = self.pose[ref]
        dx, dy = self._shape(ref, a)[1][i]
        return (x + dx, y + dy)

    def box_at(self, ref: str) -> Box:
        x, y, a = self.pose[ref]
        b = self._shape(ref, a)[0]
        return (x + b[0], y + b[1], x + b[2], y + b[3])

    def _holes(self, ref: str) -> List[Box]:
        x, y, a = self.pose[ref]
        return [
            (x + b[0], y + b[1], x + b[2], y + b[3])
            for b in (turn_box(h, a) for h in self.parts[ref].through)
        ]

    def _blocks(self, ref: str, placed: Sequence[str], spacing: float) -> List[Tuple[Box, float]]:
        """Boxes a part must stay clear of, each with the distance to keep."""
        part = self.parts[ref]
        out = []
        for other in placed:
            if other == ref:
                continue
            if self.parts[other].side == part.side:
                out.append((self.box_at(other), spacing))
            elif self.parts[other].through:
                out += [(h, min(spacing, self.HOLE_GAP)) for h in self._holes(other)]
        for k in self.keepouts:
            if part.side in k.sides:
                xs, ys = [p[0] for p in k.pts], [p[1] for p in k.pts]
                out.append(((min(xs), min(ys), max(xs), max(ys)), k.gap))
        return out

    def _under_holes(
        self, ref: str, pose: Tuple[float, float, float], placed: Sequence[str]
    ) -> bool:
        """Would the drilled pads of a part land on a part of the other side?"""
        part = self.parts[ref]
        if not part.through:
            return False
        x, y, a = pose
        holes = [turn_box(h, a) for h in part.through]
        for other in placed:
            if other == ref or self.parts[other].side == part.side:
                continue
            b = self.box_at(other)
            if any(
                gap((x + h[0], y + h[1], x + h[2], y + h[3]), b) < min(self.spacing, self.HOLE_GAP)
                for h in holes
            ):
                return True
        return False

    def _inside(self, box: Box) -> bool:
        if not self.outline:
            return True
        corners = [(box[0], box[1]), (box[2], box[1]), (box[2], box[3]), (box[0], box[3])]
        for o in self.outline:
            if all(in_poly(c, o) for c in corners) and all(
                min(seg_shape(o[i - 1], o[i], (c,)) for i in range(len(o))) >= self.edge - EPS
                for c in corners
            ):
                return True
        return False

    # -- cost ----------------------------------------------------------

    def _net_length(self, net: str) -> float:
        pts = [self.pad_at(r, i) for r, i in self.signals[net]]
        todo = pts[1:]
        near = [_far(p[0] - pts[0][0], p[1] - pts[0][1]) for p in todo]
        total = 0.0
        while todo:
            k = min(range(len(todo)), key=near.__getitem__)
            total += near.pop(k)
            q = todo.pop(k)
            near = [min(d, _far(p[0] - q[0], p[1] - q[1])) for d, p in zip(near, todo)]
        return total

    def _tether_cost(self, d: float) -> float:
        return self.TETHER * d + (0.9 * (d - self.FREE) ** 2 if d > self.FREE else 0.0)

    def _aligned(self, ref: str) -> int:
        x, y, a = self.pose[ref]
        box = self._shape(ref, a)[0]
        n = 0
        for other in self.movers:
            if other == ref or self.parts[other].side != self.parts[ref].side:
                continue
            ox, oy, oa = self.pose[other]
            if abs(ox - x) > 6 or abs(oy - y) > 6:
                continue
            if _wide(box) == _wide(self._shape(other, oa)[0]) and (
                abs(ox - x) < EPS or abs(oy - y) < EPS
            ):
                if gap(self.box_at(other), (x + box[0], y + box[1], x + box[2], y + box[3])) < 3:
                    n += 1
        return min(n, 2)

    def cost(self) -> float:
        total = sum(self._net_length(n) for n in self.signals)
        for ref in self.movers:
            x, y, _a = self.pose[ref]
            hx, hy, _ = self.home[ref]
            total += self.hold * math.hypot(x - hx, y - hy) - self.ALIGN * self._aligned(ref)
            for i, other, k in self.tethers.get(ref, ()):
                p, q = self.pad_at(ref, i), self.pad_at(other, k)
                total += self._tether_cost(_far(p[0] - q[0], p[1] - q[1]))
            if ref in self.short:
                # less room than asked for; none at all is never worth a shorter net
                total += 60.0 * (1.0 - self.short[ref]) if self.short[ref] > 0 else 5000.0
        return total

    # -- search --------------------------------------------------------

    def _snap(self, v: float, how: Any = round) -> float:
        return round(how(round(v / self.grid, 6)) * self.grid, 6)

    def _ticks(self, centre: float, reach: float, step: float) -> List[float]:
        n = int(reach / step)
        return [self._snap(centre + i * step) for i in range(-n, n + 1)]

    def _put(
        self, ref: str, placed: Sequence[str], spacing: float, reach: float, step: float
    ) -> Optional[Tuple[float, float, float]]:
        """The cheapest free place for a part among the placed ones."""
        part = self.parts[ref]
        hx, hy, ha = self.home[ref]
        on = set(placed)
        pulls: List[Tuple[int, List[Pt], bool]] = []  # own pad, targets, is a tether
        for i, other, k in self.tethers.get(ref, ()):
            if other in on:
                pulls.append((i, [self.pad_at(other, k)], True))
        for net, i in self.of.get(ref, ()):
            at = [self.pad_at(r, k) for r, k in self.signals[net] if r != ref and r in on]
            if at:
                pulls.append((i, at, False))
        for other in self.tethered.get(ref, ()):
            if other in on:
                for k, _ref, i in self.tethers[other]:
                    pulls.append((i, [self.pad_at(other, k)], True))
        blocks = self._blocks(ref, placed, spacing)
        rotations = self.rotations if abs(ha % 90) < EPS else [ha]
        centres = [(hx, hy)]
        near = [
            min(at, key=lambda p: _far(p[0] - hx, p[1] - hy)) for _i, at, _t in pulls
        ]  # also look where its nets are
        for q in near[:3]:
            if _far(q[0] - hx, q[1] - hy) > reach / 2:
                centres.append(q)
        # the centres of neighbours, to line up with
        rows = [
            (self.pose[r][0], self.pose[r][1], _wide(self.box_at(r)), self.box_at(r))
            for r in placed
            if self.parts[r].movable and self.parts[r].side == part.side
        ]
        found: List[Tuple[float, float, float, float]] = []
        for angle in rotations:
            box, pads = self._shape(ref, angle)
            walls = [
                (b[0] - g - box[2], b[1] - g - box[3], b[2] + g - box[0], b[3] + g - box[1])
                for b, g in blocks
            ]  # where the origin of the part may not be
            mates = [r for r in rows if r[2] == _wide(box)]
            offsets = [(pads[i], at, tether) for i, at, tether in pulls]
            for cx, cy in centres:
                x0, x1, y0, y1 = cx - reach, cx + reach, cy - reach, cy + reach
                if self.area:
                    x0, x1 = max(x0, self.area[0] - box[0]), min(x1, self.area[2] - box[2])
                    y0, y1 = max(y0, self.area[1] - box[1]), min(y1, self.area[3] - box[3])
                local = [w for w in walls if w[0] < x1 and w[2] > x0 and w[1] < y1 and w[3] > y0]
                xs, ys = set(self._ticks(cx, reach, step)), set(self._ticks(cy, reach, step))
                for w in local:
                    xs.update((self._snap(w[0], math.floor), self._snap(w[2], math.ceil)))
                    ys.update((self._snap(w[1], math.floor), self._snap(w[3], math.ceil)))
                for m in mates:
                    if abs(m[0] - cx) <= reach + 3 and abs(m[1] - cy) <= reach + 3:
                        xs.add(self._snap(m[0]))
                        ys.add(self._snap(m[1]))
                tall = sorted(y for y in ys if y0 - EPS <= y <= y1 + EPS)
                for x in sorted(xs):
                    if not x0 - EPS <= x <= x1 + EPS:
                        continue
                    shut = sorted(
                        (w[1] + EPS, w[3] - EPS) for w in local if w[0] + EPS < x < w[2] - EPS
                    )
                    k, top = 0, -1e9
                    for y in tall:
                        while k < len(shut) and shut[k][0] < y:
                            top = max(top, shut[k][1])
                            k += 1
                        if y < top:
                            continue
                        c = self.hold * math.hypot(x - hx, y - hy)
                        for (px, py), at, tether in offsets:
                            d = min(_far(x + px - qx, y + py - qy) for qx, qy in at)
                            c += self._tether_cost(d) if tether else d
                        found.append((c, x, y, angle))
            # lining up is worth a little
            if mates and found:
                found = [
                    (
                        c - self.ALIGN * self._mates(x, y, box, mates) if a == angle else c,
                        x,
                        y,
                        a,
                    )
                    for c, x, y, a in found
                ]
        found.sort()
        for _c, x, y, angle in found:
            b = self._shape(ref, angle)[0]
            if self._inside((x + b[0], y + b[1], x + b[2], y + b[3])) and not self._under_holes(
                ref, (x, y, angle), placed
            ):
                return (x, y, angle)
        return None

    @staticmethod
    def _mates(x: float, y: float, box: Box, mates: Sequence[Tuple]) -> int:
        n = 0
        for mx, my, _a, b in mates:
            if (abs(mx - x) < EPS or abs(my - y) < EPS) and gap(
                b, (x + box[0], y + box[1], x + box[2], y + box[3])
            ) < 3:
                n += 1
                if n == 2:
                    break
        return n

    def _insert(self, ref: str, placed: List[str], step: float) -> None:
        self.short.pop(ref, None)
        pose = self._put(ref, placed, self.spacing, self.reach, step)
        if pose is None:
            pose = self._put(ref, placed, self.spacing, 60.0, 1.0)
        if pose is None:
            for part in (0.75, 0.5, 0.25, 0.1):
                pose = self._put(ref, placed, self.spacing * part, self.reach, step)
                pose = pose or self._put(ref, placed, self.spacing * part, 60.0, 1.0)
                if pose is not None:
                    self.short[ref] = part
                    break
            else:
                self.short[ref] = 0.0
        x, y, a = self.home[ref]
        self.pose[ref] = pose or (self._snap(x), self._snap(y), a)
        placed.append(ref)

    def _settled(self, ref: str) -> bool:
        """Whether a part already lies on the grid with its spacing all around."""
        x, y, _a = self.pose[ref]
        if abs(self._snap(x) - x) > EPS or abs(self._snap(y) - y) > EPS:
            return False
        box, others = self.box_at(ref), list(self.parts)
        return (
            all(gap(box, b) >= d - EPS for b, d in self._blocks(ref, others, self.spacing))
            and not self._under_holes(ref, self.pose[ref], others)
            and self._inside(box)
        )

    def run(self) -> Dict[str, Any]:
        """Move the movable parts; see the module text for what is weighed."""
        rng = random.Random(1)  # the same board always gives the same answer
        start = time.monotonic()
        before = self.report()
        fixed = [r for r in self.parts if not self.parts[r].movable]
        size = {
            r: (self.parts[r].box[2] - self.parts[r].box[0])
            * (self.parts[r].box[3] - self.parts[r].box[1])
            for r in self.movers
        }
        # big parts first, then those held to a pin
        order = sorted(self.movers, key=lambda r: (-round(size[r]), -len(self.tethers.get(r, ()))))
        placed = list(fixed)
        crowded = {r for r in order if not self._settled(r)}
        mostly_fine = 2 * len(crowded) <= len(order)
        if mostly_fine:  # a board that was spread before: move only what needs it
            placed += [r for r in order if r not in crowded]
            order = [r for r in order if r in crowded]
        for ref in order:
            self._insert(ref, placed, 0.5)
        best = self.cost()
        done = idle = 0
        # a handful of parts settles at once; do not search on for nothing
        patience = max(30, 2 * len(self.movers))
        for done in range(min(self.rounds, 10 * len(self.movers))):
            if idle >= patience or time.monotonic() - start > self.time_limit:
                break
            if mostly_fine and not self.short:
                break
            seed = rng.choice(sorted(self.short) or self.movers)
            sx, sy, _ = self.pose[seed] if rng.random() < 0.7 else self.home[seed]
            around = sorted(
                (r for r in self.movers if r != seed),
                key=lambda r: (
                    math.hypot(self.pose[r][0] - sx, self.pose[r][1] - sy),
                    r,
                ),
            )
            out = [seed] + around[: rng.randint(1, 5)]
            rng.shuffle(out)
            keep = dict(self.pose), dict(self.short)
            rest = [r for r in self.parts if r not in out]
            for ref in out:
                self._insert(ref, rest, rng.choice((0.4, 0.5, 0.7)))
            now = self.cost()
            if now < best - 1e-9:
                best, idle = now, 0
            else:
                idle += 1
                self.pose, self.short = keep
        after = self.report()
        return {
            "poses": {r: self.pose[r] for r in self.movers},
            "before": before,
            "after": after,
            "tight": [(a, b, g) for g, a, b in self.gaps() if g < self.spacing - EPS],
            "rounds": done,
            "timedOut": time.monotonic() - start > self.time_limit,
        }

    # -- report --------------------------------------------------------

    def gaps(self) -> List[Tuple[float, str, str]]:
        """Pairs on one side that are nearer than twice the spacing, where one can move."""
        boxes = {r: self.box_at(r) for r in self.parts}
        refs = list(self.parts)
        out = []
        for i, a in enumerate(refs):
            for b in refs[i + 1 :]:
                pa, pb = self.parts[a], self.parts[b]
                if pa.side == pb.side and (pa.movable or pb.movable):
                    g = gap(boxes[a], boxes[b])
                    if g < 2 * self.spacing:
                        out.append((round(g, 4), a, b))
        return sorted(out)

    def report(self) -> Dict[str, Any]:
        gaps = self.gaps()
        return {
            "minGapMm": gaps[0][0] if gaps else None,
            "pairsUnderSpacing": sum(g < self.spacing - EPS for g, _a, _b in gaps),
            "netLengthMm": round(sum(self._net_length(n) for n in self.signals), 1),
        }
