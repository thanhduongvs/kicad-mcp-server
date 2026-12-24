"""Plain geometry and value types for the IPC board engine.

The names and methods follow pcbnew's, so the board commands read the same whether
the IPC engine or the old SWIG module answers them. Everything is in nanometres with
y pointing down, and angles turn counter-clockwise on screen, as in KiCad.
"""

from __future__ import annotations

import math
import uuid
from typing import Any, Callable, Iterable, Iterator, List, Optional, Sequence, Tuple

ARC_ERROR = 5000  # KiCad's default "maximum allowed deviation" for arcs: 0.005 mm
CHAIN_GAP = 10000  # ends of outline segments this close belong together: 0.01 mm
PCB_LAYER_ID_COUNT = 128

F_Cu, F_Mask, B_Cu, B_Mask, F_SilkS, B_SilkS, F_Adhes, B_Adhes = 0, 1, 2, 3, 5, 7, 9, 11
F_Paste, B_Paste, Dwgs_User, Cmts_User, Eco1_User, Eco2_User = 13, 15, 17, 19, 21, 23
Edge_Cuts, Margin, B_CrtYd, F_CrtYd, B_Fab, F_Fab, Rescue = 25, 27, 29, 31, 33, 35, 37


def _int(value: Any) -> int:
    return int(round(value))


class VECTOR2I:
    """A point or a size in nanometres."""

    __slots__ = ("x", "y")

    def __init__(self, x: Any = 0, y: Any = None) -> None:
        if y is None and not isinstance(x, (int, float)):
            x, y = (x.x, x.y) if hasattr(x, "x") else (x[0], x[1])
        self.x, self.y = int(x), int(y or 0)

    def __add__(self, o: Any) -> "VECTOR2I":
        return VECTOR2I(self.x + o.x, self.y + o.y)

    def __sub__(self, o: Any) -> "VECTOR2I":
        return VECTOR2I(self.x - o.x, self.y - o.y)

    def __neg__(self) -> "VECTOR2I":
        return VECTOR2I(-self.x, -self.y)

    def __mul__(self, k: float) -> "VECTOR2I":
        return VECTOR2I(_int(self.x * k), _int(self.y * k))

    def __eq__(self, o: Any) -> bool:
        return hasattr(o, "x") and hasattr(o, "y") and self.x == o.x and self.y == o.y

    def __hash__(self) -> int:
        return hash((self.x, self.y))

    def __iter__(self) -> Iterator[int]:
        return iter((self.x, self.y))

    def __getitem__(self, i: int) -> int:
        return (self.x, self.y)[i]

    def __len__(self) -> int:
        return 2

    def EuclideanNorm(self) -> int:
        return _int(math.hypot(self.x, self.y))

    def __repr__(self) -> str:
        return f"VECTOR2I({self.x}, {self.y})"


wxPoint = VECTOR2I
Point = Tuple[float, float]

DEGREES_T = 1
TENTHS_OF_A_DEGREE_T = 0
RADIANS_T = 2


class EDA_ANGLE:
    def __init__(self, value: float = 0.0, unit: int = DEGREES_T) -> None:
        scale = {TENTHS_OF_A_DEGREE_T: 0.1, RADIANS_T: 180 / math.pi}.get(unit, 1.0)
        self._deg = float(value) * scale

    def AsDegrees(self) -> float:
        return self._deg

    def AsTenthsOfADegree(self) -> int:
        return _int(self._deg * 10)

    def AsRadians(self) -> float:
        return math.radians(self._deg)

    def __eq__(self, o: Any) -> bool:
        return isinstance(o, EDA_ANGLE) and abs(self._deg - o._deg) < 1e-9

    def __hash__(self) -> int:
        return hash(self._deg)

    def __repr__(self) -> str:
        return f"EDA_ANGLE({self._deg})"


def degrees_of(angle: Any) -> float:
    return float(angle.AsDegrees()) if hasattr(angle, "AsDegrees") else float(angle)


def normalize180(deg: float) -> float:
    """KiCad keeps orientations in (-180, 180]."""
    deg = deg % 360.0
    return deg - 360.0 if deg > 180.0 else deg


def rotate(x: float, y: float, deg: float) -> Point:
    """KiCad's RotatePoint about the origin; exact for quarter turns."""
    quarter = (deg % 360.0) / 90.0
    if quarter == int(quarter):
        return [(x, y), (y, -x), (-x, -y), (-y, x)][int(quarter) % 4]
    c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg))
    return y * s + x * c, y * c - x * s


class BOX2I:
    def __init__(self, pos: Any = None, size: Any = None) -> None:
        self._x, self._y = (pos.x, pos.y) if pos is not None else (0, 0)
        self._w, self._h = (size.x, size.y) if size is not None else (0, 0)

    @classmethod
    def of(cls, points: Iterable[Any], grow: float = 0) -> "BOX2I":
        pts = [(p.x, p.y) if hasattr(p, "x") else (p[0], p[1]) for p in points]
        if not pts:
            return cls()
        x0, x1 = min(p[0] for p in pts) - grow, max(p[0] for p in pts) + grow
        y0, y1 = min(p[1] for p in pts) - grow, max(p[1] for p in pts) + grow
        x0, y0, x1, y1 = _int(x0), _int(y0), _int(x1), _int(y1)
        return cls(VECTOR2I(x0, y0), VECTOR2I(x1 - x0, y1 - y0))

    def GetX(self) -> int:
        return self._x

    def GetY(self) -> int:
        return self._y

    GetLeft, GetTop = GetX, GetY

    def GetRight(self) -> int:
        return self._x + self._w

    def GetBottom(self) -> int:
        return self._y + self._h

    def GetWidth(self) -> int:
        return self._w

    def GetHeight(self) -> int:
        return self._h

    def GetPosition(self) -> VECTOR2I:
        return VECTOR2I(self._x, self._y)

    GetOrigin = GetPosition

    def GetEnd(self) -> VECTOR2I:
        return VECTOR2I(self.GetRight(), self.GetBottom())

    def GetSize(self) -> VECTOR2I:
        return VECTOR2I(self._w, self._h)

    def GetCenter(self) -> VECTOR2I:
        return VECTOR2I(self._x + self._w // 2, self._y + self._h // 2)

    Centre = GetCenter

    def GetArea(self) -> float:
        return float(self._w) * float(self._h)

    def Move(self, by: Any) -> None:
        self._x, self._y = self._x + by.x, self._y + by.y

    def Inflate(self, dx: int, dy: Optional[int] = None) -> "BOX2I":
        dy = dx if dy is None else dy
        self._x, self._y = self._x - dx, self._y - dy
        self._w, self._h = self._w + 2 * dx, self._h + 2 * dy
        return self

    def Merge(self, o: Any) -> "BOX2I":
        pts = [o] if not isinstance(o, BOX2I) else [o.GetPosition(), o.GetEnd()]
        box = BOX2I.of([self.GetPosition(), self.GetEnd(), *pts])
        self._x, self._y, self._w, self._h = box._x, box._y, box._w, box._h
        return self

    def Intersects(self, o: "BOX2I") -> bool:
        return (
            self._x <= o.GetRight()
            and o._x <= self.GetRight()
            and self._y <= o.GetBottom()
            and o._y <= self.GetBottom()
        )

    def Contains(self, p: Any, y: Optional[int] = None) -> bool:
        if isinstance(p, BOX2I):
            return self.Contains(p.GetPosition()) and self.Contains(p.GetEnd())
        px, py = (p, y) if y is not None else (p.x, p.y)
        return self._x <= px <= self.GetRight() and self._y <= py <= self.GetBottom()

    def copy(self) -> "BOX2I":
        return BOX2I(self.GetPosition(), self.GetSize())

    def __repr__(self) -> str:
        return f"BOX2I(({self._x}, {self._y}), ({self._w}, {self._h}))"


class KIID:
    def __init__(self, value: Any = None) -> None:
        self._v = str(value) if value else str(uuid.uuid4())

    def AsString(self) -> str:
        return self._v

    __str__ = AsString

    def __eq__(self, o: Any) -> bool:
        return str(self) == str(o)

    def __hash__(self) -> int:
        return hash(self._v)


class KIID_PATH:
    """``/sheet-uuid/.../symbol-uuid``; empty for a footprint with no symbol."""

    def __init__(self, text: Any = "") -> None:
        self.parts = [p for p in str(text or "").split("/") if p]

    def AsString(self) -> str:
        return "".join("/" + p for p in self.parts)

    __str__ = AsString

    def empty(self) -> bool:
        return not self.parts


class UTF8(str):
    """pcbnew hands library names out as UTF8 objects; this is a str with their methods."""

    def GetUTF8(self) -> str:
        return str(self)

    wx_str = c_str = GetUTF8


class LIB_ID:
    def __init__(self, library: Any = "", name: Any = "") -> None:
        self._lib, self._name = str(library), str(name)

    def GetLibNickname(self) -> UTF8:
        return UTF8(self._lib)

    def GetLibItemName(self) -> UTF8:
        return UTF8(self._name)

    def GetUniStringLibId(self) -> str:
        return f"{self._lib}:{self._name}" if self._lib else self._name

    Format = GetUniStringLibId
    __str__ = GetUniStringLibId


def is_copper(layer: int) -> bool:
    return 0 <= layer < PCB_LAYER_ID_COUNT and layer != F_Mask and layer != B_Mask and not layer % 2


IsCopperLayer = is_copper


def copper_order(layer: int) -> int:
    """Position in the physical stack: front, inner layers, back."""
    return {F_Cu: -1, B_Cu: PCB_LAYER_ID_COUNT}.get(layer, layer)


class LSET:
    """A set of layers."""

    def __init__(self, layers: Iterable[int] = ()) -> None:
        items: Iterable[int] = [layers] if isinstance(layers, int) else layers
        self._s = {int(x) for x in items}

    def Contains(self, layer: int) -> bool:
        return layer in self._s

    __contains__ = Contains

    def AddLayer(self, layer: int) -> "LSET":
        self._s.add(int(layer))
        return self

    addLayer = AddLayer

    def RemoveLayer(self, layer: int) -> "LSET":
        self._s.discard(int(layer))
        return self

    def CuStack(self) -> List[int]:
        return sorted((x for x in self._s if is_copper(x)), key=copper_order)

    def Seq(self) -> List[int]:
        return sorted(self._s)

    def count(self) -> int:
        return len(self._s)

    def __iter__(self) -> Iterator[int]:
        return iter(self.Seq())

    def __len__(self) -> int:
        return len(self._s)

    def __eq__(self, o: Any) -> bool:
        return isinstance(o, LSET) and self._s == o._s

    __hash__ = None  # type: ignore[assignment]

    @staticmethod
    def AllCuMask(count: int = 32) -> "LSET":
        inner = [4 + 2 * i for i in range(max(count - 2, 0))]
        return LSET([F_Cu, *inner, B_Cu])


# --------------------------------------------------------------------- shapes


def arc_center(a: Point, m: Point, b: Point) -> Optional[Point]:
    """Centre of the circle through three points; None when they are in line."""
    ax, ay, bx, by = a[0] - m[0], a[1] - m[1], b[0] - m[0], b[1] - m[1]
    d = 2 * (ax * by - ay * bx)
    if abs(d) < 1e-6:
        return None
    sa, sb = ax * ax + ay * ay, bx * bx + by * by
    return m[0] + (by * sa - ay * sb) / d, m[1] + (ax * sb - bx * sa) / d


def arc_sweep(a: Point, m: Point, b: Point, c: Point) -> float:
    """Signed angle in radians from ``a`` through ``m`` to ``b`` about ``c``."""
    t0, t1, t2 = (math.atan2(p[1] - c[1], p[0] - c[0]) for p in (a, m, b))
    to_mid, to_end = (t1 - t0) % math.tau, (t2 - t0) % math.tau
    if a == b:
        return math.tau
    return to_end if to_mid <= to_end else to_end - math.tau


def _steps(radius: float, sweep: float, error: float) -> int:
    if radius <= error:
        return 4
    return max(1, math.ceil(abs(sweep) / (2 * math.acos(1 - error / radius))))


def arc_points(a: Point, m: Point, b: Point, error: float = ARC_ERROR) -> List[Point]:
    c = arc_center(a, m, b)
    if c is None:
        return [a, b]
    r, sweep = math.hypot(a[0] - c[0], a[1] - c[1]), arc_sweep(a, m, b, c)
    n, t0 = max(_steps(r, sweep, error), 2), math.atan2(a[1] - c[1], a[0] - c[0])
    inner = [
        (c[0] + r * math.cos(t0 + sweep * i / n), c[1] + r * math.sin(t0 + sweep * i / n))
        for i in range(1, n)
    ]
    return [a, *inner, b]


def circle_points(c: Point, r: float, error: float = ARC_ERROR) -> List[Point]:
    n = (max(8, _steps(r, math.tau, error)) + 3) // 4 * 4  # so the four extremes are points
    return [
        (c[0] + r * math.cos(math.tau * i / n), c[1] + r * math.sin(math.tau * i / n))
        for i in range(n)
    ]


def rounded_rect(w: float, h: float, r: float, error: float = ARC_ERROR) -> List[Point]:
    """Corner-rounded rectangle about the origin; ``r`` of half the short side is an oval."""
    r = min(r, w / 2, h / 2)
    if r <= 0:
        return [(-w / 2, -h / 2), (w / 2, -h / 2), (w / 2, h / 2), (-w / 2, h / 2)]
    n, out = max(_steps(r, math.pi / 2, error), 2), []
    for k, (sx, sy) in enumerate(((1, 1), (-1, 1), (-1, -1), (1, -1))):
        cx, cy = sx * (w / 2 - r), sy * (h / 2 - r)
        for i in range(n + 1):
            t = math.pi / 2 * (k + i / n)
            out.append((cx + r * math.cos(t), cy + r * math.sin(t)))
    return out


def capsule(a: Point, b: Point, half: float, error: float = ARC_ERROR) -> List[Point]:
    length = math.hypot(b[0] - a[0], b[1] - a[1])
    if length == 0:
        return circle_points(a, half, error)
    c, s = (b[0] - a[0]) / length, (b[1] - a[1]) / length
    mx, my = (a[0] + b[0]) / 2, (a[1] + b[1]) / 2
    return [
        (mx + x * c - y * s, my + x * s + y * c)
        for x, y in rounded_rect(length + 2 * half, 2 * half, half, error)
    ]


def area_of(points: Sequence[Any]) -> float:
    total = 0.0
    for i, p in enumerate(points):
        q = points[i - 1]
        total += q[0] * p[1] - p[0] * q[1]
    return total / 2


def inside(points: Sequence[Any], x: float, y: float) -> bool:
    hit, j = False, len(points) - 1
    for i, p in enumerate(points):
        q = points[j]
        if (p[1] > y) != (q[1] > y):
            if x < (q[0] - p[0]) * (y - p[1]) / (q[1] - p[1]) + p[0]:
                hit = not hit
        j = i
    return hit


def segment_distance(x: float, y: float, a: Any, b: Any) -> float:
    dx, dy = b[0] - a[0], b[1] - a[1]
    long2 = dx * dx + dy * dy
    t = 0.0 if not long2 else max(0.0, min(1.0, ((x - a[0]) * dx + (y - a[1]) * dy) / long2))
    return math.hypot(x - a[0] - t * dx, y - a[1] - t * dy)


def edge_distance(points: Sequence[Any], x: float, y: float) -> float:
    return min(
        (segment_distance(x, y, points[i - 1], p) for i, p in enumerate(points)), default=math.inf
    )


class SEG:
    def __init__(self, a: VECTOR2I, b: VECTOR2I) -> None:
        self.A, self.B = a, b


class SHAPE_LINE_CHAIN:
    """One closed contour."""

    def __init__(self, points: Optional[List[VECTOR2I]] = None, changed: Any = None) -> None:
        self.points: List[VECTOR2I] = points if points is not None else []
        self._changed: Optional[Callable[[], None]] = changed

    def PointCount(self) -> int:
        return len(self.points)

    SegmentCount = PointCount

    def CPoint(self, i: int) -> VECTOR2I:
        return self.points[i]

    GetPoint = CPoint

    def CSegment(self, i: int) -> SEG:
        return SEG(self.points[i], self.points[(i + 1) % len(self.points)])

    def Width(self) -> int:
        return 0  # the points are the outline itself

    def CPoints(self) -> List[VECTOR2I]:
        return list(self.points)

    def Append(self, x: Any, y: Any = None) -> None:
        self.points.append(VECTOR2I(x, y))
        if self._changed:
            self._changed()

    def BBox(self, clearance: int = 0) -> BOX2I:
        return BOX2I.of(self.points, clearance)

    def Area(self, absolute: bool = True) -> float:
        area = area_of(self.points)
        return abs(area) if absolute else area

    def IsClosed(self) -> bool:
        return True

    def PointInside(self, p: Any, accuracy: int = 0) -> bool:
        return inside(self.points, p.x, p.y) or (
            accuracy > 0 and edge_distance(self.points, p.x, p.y) <= accuracy
        )

    def Collide(self, p: Any, clearance: int = 0) -> bool:
        return self.PointInside(p, max(clearance, 1))


class SHAPE_POLY_SET:
    """Polygons with holes. ``changed`` is called after every edit, so the outline of a
    zone can write itself back to the zone."""

    def __init__(self, polygons: Any = None, changed: Any = None) -> None:
        if isinstance(polygons, SHAPE_POLY_SET):
            polygons = [[list(c) for c in p] for p in polygons.polygons]
        self.polygons: List[List[List[VECTOR2I]]] = polygons or []
        self._changed: Optional[Callable[[], None]] = changed

    def _edited(self) -> None:
        if self._changed:
            self._changed()

    def add(self, outline: Iterable[Any], holes: Iterable[Iterable[Any]] = ()) -> None:
        contours = [outline, *holes]
        self.polygons.append([[VECTOR2I(_int(p[0]), _int(p[1])) for p in c] for c in contours])
        self._edited()

    def NewOutline(self) -> int:
        self.polygons.append([[]])
        return len(self.polygons) - 1

    def NewHole(self, outline: int = -1) -> int:
        self.polygons[outline].append([])
        return len(self.polygons[outline]) - 2

    def Append(self, x: Any, y: Any = None, outline: int = -1, hole: int = -1) -> int:
        if isinstance(x, SHAPE_POLY_SET):
            self.polygons += SHAPE_POLY_SET(x).polygons
        else:
            self.polygons[outline][hole + 1 if hole >= 0 else 0].append(VECTOR2I(x, y))
        self._edited()
        return 0

    def AddOutline(self, chain: SHAPE_LINE_CHAIN) -> int:
        self.add(chain.points)
        return len(self.polygons) - 1

    def AddHole(self, chain: SHAPE_LINE_CHAIN, outline: int = -1) -> int:
        self.polygons[outline].append(list(chain.points))
        self._edited()
        return len(self.polygons[outline]) - 2

    def RemoveAllContours(self) -> None:
        self.polygons.clear()
        self._edited()

    def OutlineCount(self) -> int:
        return len(self.polygons)

    def HoleCount(self, i: int) -> int:
        return len(self.polygons[i]) - 1

    def Outline(self, i: int) -> SHAPE_LINE_CHAIN:
        return SHAPE_LINE_CHAIN(self.polygons[i][0], self._edited)

    COutline = Outline

    def Hole(self, i: int, j: int) -> SHAPE_LINE_CHAIN:
        return SHAPE_LINE_CHAIN(self.polygons[i][j + 1], self._edited)

    CHole = Hole

    def TotalVertices(self) -> int:
        return sum(len(c) for p in self.polygons for c in p)

    def BBox(self, clearance: int = 0) -> BOX2I:
        return BOX2I.of([v for p in self.polygons for v in p[0]], clearance)

    def Area(self) -> float:
        return sum(
            abs(area_of(p[0])) - sum(abs(area_of(h)) for h in p[1:]) for p in self.polygons if p[0]
        )

    def Contains(self, p: Any, sub: int = -1, accuracy: int = 0) -> bool:
        for poly in self.polygons if sub < 0 else [self.polygons[sub]]:
            if accuracy > 0 and any(edge_distance(c, p.x, p.y) <= accuracy for c in poly):
                return True
            if inside(poly[0], p.x, p.y) and not any(inside(h, p.x, p.y) for h in poly[1:]):
                return True
        return False

    def Collide(self, p: Any, clearance: int = 0) -> bool:
        return self.Contains(p, -1, max(clearance, 1))

    def Move(self, by: Any) -> None:
        self.polygons = [[[v + by for v in c] for c in p] for p in self.polygons]
        self._edited()


def outline_polygons(pieces: Iterable[List[Point]], gap: float = CHAIN_GAP) -> SHAPE_POLY_SET:
    """Join open polylines end to end and nest the closed contours into outlines and holes.

    Pieces that never close are left out, as KiCad leaves out a malformed outline.
    """
    closed: List[List[Point]] = []
    left: List[List[Point]] = []
    for piece in pieces:
        ends = math.hypot(piece[0][0] - piece[-1][0], piece[0][1] - piece[-1][1])
        (closed if len(piece) > 2 and ends <= 1 else left).append(piece)
    while left:
        chain = left.pop(0)
        while True:
            end = chain[-1]
            if len(chain) > 2 and math.hypot(end[0] - chain[0][0], end[1] - chain[0][1]) <= gap:
                closed.append(chain)
                break
            best = min(
                (
                    (math.hypot(p[i][0] - end[0], p[i][1] - end[1]), k, i)
                    for k, p in enumerate(left)
                    for i in (0, -1)
                ),
                default=None,
            )
            if best is None or best[0] > gap:
                break
            piece = left.pop(best[1])
            chain = chain + (piece if best[2] == 0 else piece[::-1])[1:]
    loops = sorted((c[:-1] for c in closed), key=lambda c: -abs(area_of(c)))
    depth = [sum(inside(o, *c[0]) and o is not c for o in loops[:i]) for i, c in enumerate(loops)]
    out = SHAPE_POLY_SET()
    for i, loop in enumerate(loops):
        if depth[i] % 2:
            continue
        holes = [
            h
            for j, h in enumerate(loops)
            if depth[j] == depth[i] + 1 and j > i and inside(loop, *h[0])
        ]
        out.add(loop, holes)
    return out


def FromMM(value: Any) -> Any:
    return int(float(value) * 1_000_000 + (0.5 if float(value) >= 0 else -0.5))


def ToMM(value: Any) -> Any:
    if hasattr(value, "x"):
        return value.x / 1_000_000, value.y / 1_000_000
    return float(value) / 1_000_000


def VECTOR2I_MM(x: float, y: float) -> VECTOR2I:
    return VECTOR2I(FromMM(x), FromMM(y))
