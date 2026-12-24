"""Board items for the IPC engine, with pcbnew's method names.

Each object wraps one protobuf message of KiCad's IPC API. Reading answers from the
message; editing changes it and marks the item, and the board sends every marked item
to KiCad in one go (see ``pcb_ipc.BOARD.flush``). Items inside a footprint belong to
the footprint's message, so editing one marks the footprint.
"""

from __future__ import annotations

import math
from typing import Any, Callable, Dict, Iterable, List, Optional, Tuple

from kicad_api.pcb_geometry import (
    ARC_ERROR,
    BOX2I,
    EDA_ANGLE,
    KIID,
    KIID_PATH,
    LIB_ID,
    LSET,
    SHAPE_POLY_SET,
    VECTOR2I,
    B_Cu,
    B_Fab,
    B_Mask,
    B_Paste,
    F_Cu,
    F_Fab,
    F_Mask,
    F_Paste,
    Point,
    arc_center,
    arc_points,
    arc_sweep,
    capsule,
    circle_points,
    copper_order,
    degrees_of,
    edge_distance,
    inside,
    is_copper,
    normalize180,
    outline_polygons,
    rotate,
    rounded_rect,
    segment_distance,
)
from kipy.proto.board import board_types_pb2 as pb
from kipy.proto.common.types import base_types_pb2 as base
from kipy.proto.common.types import enums_pb2 as enums

# --- layers: pcbnew's numbers <-> the API's BoardLayer ---------------------------------

_NAMED = {
    "F_Cu": 0, "B_Cu": 2, "F_Mask": 1, "B_Mask": 3, "F_SilkS": 5, "B_SilkS": 7, "F_Adhes": 9,
    "B_Adhes": 11, "F_Paste": 13, "B_Paste": 15, "Dwgs_User": 17, "Cmts_User": 19,
    "Eco1_User": 21, "Eco2_User": 23, "Edge_Cuts": 25, "Margin": 27, "B_CrtYd": 29,
    "F_CrtYd": 31, "B_Fab": 33, "F_Fab": 35, "Rescue": 37,
}  # fmt: skip
LAYER_NAMES = {
    **_NAMED,
    **{f"In{n}_Cu": 2 + 2 * n for n in range(1, 31)},
    **{f"User_{n}": 37 + 2 * n for n in range(1, 46)},
}
_TO_API = {
    i: pb.BoardLayer.Value(f"BL_{n}")
    for n, i in LAYER_NAMES.items()
    if f"BL_{n}" in pb.BoardLayer.keys()
}
_FROM_API = {v: k for k, v in _TO_API.items()}


def to_api(layer: int) -> int:
    if int(layer) not in _TO_API:
        raise ValueError(f"KiCad has no layer {layer}")
    return _TO_API[int(layer)]


def from_api(layer: int) -> int:
    return _FROM_API.get(layer, -1)


# --- constants pcbnew uses, and what the API calls them -------------------------------

PAD_SHAPE_CIRCLE, PAD_SHAPE_RECT, PAD_SHAPE_OVAL, PAD_SHAPE_TRAPEZOID = 0, 1, 2, 3
PAD_SHAPE_ROUNDRECT, PAD_SHAPE_CHAMFERED_RECT, PAD_SHAPE_CUSTOM = 4, 5, 6
PAD_SHAPE_RECTANGLE = PAD_SHAPE_RECT
PAD_ATTRIB_PTH, PAD_ATTRIB_SMD, PAD_ATTRIB_CONN, PAD_ATTRIB_NPTH = 0, 1, 2, 3
SHAPE_T_SEGMENT, SHAPE_T_RECT, SHAPE_T_ARC, SHAPE_T_CIRCLE = 0, 1, 2, 3
SHAPE_T_POLY, SHAPE_T_BEZIER, SHAPE_T_RECTANGLE = 4, 5, 1
_SHAPES = ("segment", "rectangle", "arc", "circle", "polygon", "bezier")
FP_THROUGH_HOLE, FP_SMD, FP_EXCLUDE_FROM_POS_FILES, FP_EXCLUDE_FROM_BOM = 1, 2, 4, 8
FP_BOARD_ONLY, FP_DNP = 16, 64
VIATYPE_THROUGH, VIATYPE_BLIND, VIATYPE_BURIED, VIATYPE_MICROVIA = 4, 2, 3, 1
_VIA_TYPES = {4: pb.VT_THROUGH, 2: pb.VT_BLIND, 3: pb.VT_BURIED, 1: pb.VT_MICRO}
ZONE_CONNECTION_INHERITED, ZONE_CONNECTION_NONE, ZONE_CONNECTION_THERMAL = -1, 0, 1
ZONE_CONNECTION_FULL, ZONE_CONNECTION_THT_THERMAL = 2, 3
ZONE_FILL_MODE_POLYGONS, ZONE_FILL_MODE_HATCH_PATTERN = 0, 1
PCB_FOOTPRINT_T, PCB_PAD_T, PCB_SHAPE_T, PCB_FIELD_T, PCB_TEXT_T = 3, 4, 5, 7, 9
PCB_TEXTBOX_T, PCB_TRACE_T, PCB_VIA_T, PCB_ARC_T, PCB_DIMENSION_T = 10, 13, 14, 15, 17
PCB_ZONE_T, PCB_NETINFO_T, PCB_GROUP_T = 25, 27, 28
GR_TEXT_H_ALIGN_LEFT, GR_TEXT_H_ALIGN_CENTER, GR_TEXT_H_ALIGN_RIGHT = -1, 0, 1
GR_TEXT_V_ALIGN_TOP, GR_TEXT_V_ALIGN_CENTER, GR_TEXT_V_ALIGN_BOTTOM = -1, 0, 1

_LOCKED = {False: base.LS_UNLOCKED, True: base.LS_LOCKED}


def vec(p: Any) -> VECTOR2I:
    return VECTOR2I(p.x_nm, p.y_nm)


def put(target: Any, p: Any) -> None:
    target.x_nm, target.y_nm = int(p.x), int(p.y)


def _pt(p: Any) -> Point:
    return p.x_nm, p.y_nm


# --- moving a whole message ------------------------------------------------------------

# Vectors that are sizes or offsets in the item's own frame, not points on the board.
_NOT_POINTS = {"size", "offset", "trapezoid_delta", "diameter", "hatching_offset", "anchor"}


def _map_points(msg: Any, fn: Callable[[Any], None], deg: float) -> None:
    """Apply ``fn`` to every board point in ``msg`` and turn its angles by ``deg``."""
    for field, value in msg.ListFields():
        name = field.name
        if name in _NOT_POINTS or field.message_type is None:
            continue
        kind = field.message_type.name
        if name == "pad_stack":
            if deg:
                value.angle.value_degrees = normalize180(value.angle.value_degrees + deg)
        elif name == "attributes" and kind == "TextAttributes":
            if deg:
                value.angle.value_degrees = normalize180(value.angle.value_degrees + deg)
        elif kind in ("KIID", "Distance", "Angle", "Net", "LibraryIdentifier", "Any", "Ratio"):
            continue
        elif field.label == field.LABEL_REPEATED:
            if field.message_type.GetOptions().map_entry:
                continue
            for one in value:
                fn(one) if kind == "Vector2" else _map_points(one, fn, deg)
        elif kind == "Vector2":
            fn(value)
        else:
            _map_points(value, fn, deg)


def _shift(msg: Any, dx: int, dy: int) -> None:
    def fn(p: Any) -> None:
        p.x_nm, p.y_nm = p.x_nm + dx, p.y_nm + dy

    _map_points(msg, fn, 0.0)


def _turn(msg: Any, deg: float, about: Point) -> None:
    def fn(p: Any) -> None:
        x, y = rotate(p.x_nm - about[0], p.y_nm - about[1], deg)
        p.x_nm, p.y_nm = round(x + about[0]), round(y + about[1])

    for shape in _shapes_of(msg):  # a rectangle turned off-axis is a polygon
        if shape.WhichOneof("geometry") == "rectangle" and deg % 90:
            corners = _rect_corners(shape.rectangle)
            line = base.PolyLine(closed=True)
            for x, y in corners:
                line.nodes.add().point.CopyFrom(base.Vector2(x_nm=int(x), y_nm=int(y)))
            shape.polygon.polygons.add().outline.CopyFrom(line)
    _map_points(msg, fn, deg)


def _shapes_of(msg: Any) -> List[Any]:
    return [msg.shape] if isinstance(msg, pb.BoardGraphicShape) else []


def _rect_corners(r: Any) -> List[Point]:
    (x0, y0), (x1, y1) = _pt(r.top_left), _pt(r.bottom_right)
    return [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]


def fresh_ids(msg: Any) -> None:
    """New UUIDs for an item and everything in it (a copy must not share them)."""
    if msg.DESCRIPTOR.fields_by_name.get("id") is None:
        return
    if msg.DESCRIPTOR.fields_by_name["id"].message_type is base.KIID.DESCRIPTOR:
        msg.id.value = KIID().AsString()


def poly_points(line: Any, error: float = ARC_ERROR) -> List[Point]:
    out: List[Point] = []
    for node in line.nodes:
        if node.HasField("arc"):
            out += arc_points(_pt(node.arc.start), _pt(node.arc.mid), _pt(node.arc.end), error)
        else:
            out.append(_pt(node.point))
    return out[:-1] if len(out) > 1 and out[0] == out[-1] else out


def poly_from_api(polyset: Any, changed: Any = None) -> SHAPE_POLY_SET:
    polygons = [
        [[VECTOR2I(*p) for p in poly_points(c)] for c in (poly.outline, *poly.holes)]
        for poly in polyset.polygons
    ]
    return SHAPE_POLY_SET(polygons, changed)


def poly_to_api(poly: SHAPE_POLY_SET, target: Any) -> None:
    del target.polygons[:]
    for contours in poly.polygons:
        if not contours[0]:
            continue
        out = target.polygons.add()
        for i, contour in enumerate(contours):
            line = out.outline if i == 0 else out.holes.add()
            line.closed = True
            for p in contour:
                put(line.nodes.add().point, p)


# --- base classes ----------------------------------------------------------------------


class BOARD_ITEM:
    """What every item can do."""

    _message: Any = None
    _class, _type = "BOARD_ITEM", 0

    def __init__(self, parent: Any = None, proto: Any = None) -> None:
        self._p = proto if proto is not None else self._new()
        # A footprint for its own items, else the board the item is on (None before Add).
        self._owner: Any = parent if proto is not None else None
        self._hint = parent  # the board named in the constructor; nets come from it
        self._box: Optional[BOX2I] = None
        if "id" in self._p.DESCRIPTOR.fields_by_name and not self._p.id.value:
            self._p.id.value = KIID().AsString()

    def _new(self) -> Any:
        return self._message()

    # bookkeeping
    def _touch(self) -> None:
        self._box = None
        if self._owner is not None:
            self._owner._changed(self)

    def GetBoard(self) -> Any:
        owner = self._owner if self._owner is not None else self._hint
        return owner.GetBoard() if owner is not None and hasattr(owner, "GetBoard") else owner

    @property
    def m_Uuid(self) -> KIID:
        return KIID(self._p.id.value)

    def GetClass(self) -> str:
        return self._class

    def Type(self) -> int:
        return self._type

    def IsSelected(self) -> bool:
        return False

    def SetModified(self) -> None:
        self._touch()

    def GetParentFootprint(self) -> Any:
        return self._owner if isinstance(self._owner, FOOTPRINT) else None

    def GetParent(self) -> Any:
        return self._owner

    def GetParentGroup(self) -> Any:
        board = self.GetBoard()
        return board._group_of(self._p.id.value) if board is not None else None

    def IsLocked(self) -> bool:
        return self._p.locked == base.LS_LOCKED

    def SetLocked(self, on: bool = True) -> None:
        self._p.locked = _LOCKED[bool(on)]
        self._touch()

    # layers
    def GetLayer(self) -> int:
        return from_api(self._p.layer)

    def SetLayer(self, layer: int) -> None:
        self._p.layer = to_api(layer)
        self._touch()

    def GetLayerName(self) -> str:
        board = self.GetBoard()
        return board.GetLayerName(self.GetLayer()) if board is not None else ""

    def GetLayerSet(self) -> LSET:
        return LSET([self.GetLayer()])

    def IsOnLayer(self, layer: int) -> bool:
        return self.GetLayerSet().Contains(layer)

    def IsOnCopperLayer(self) -> bool:
        return any(is_copper(x) for x in self.GetLayerSet())

    # place
    def Move(self, by: Any) -> None:
        box = self._box
        _shift(self._p, int(by.x), int(by.y))
        self._touch()
        if box is not None:
            self._box = box.copy()
            self._box.Move(by)

    def SetPosition(self, p: Any) -> None:
        self.Move(VECTOR2I(p) - self.GetPosition())

    def GetPosition(self) -> VECTOR2I:
        raise NotImplementedError

    def GetX(self) -> int:
        return self.GetPosition().x

    def GetY(self) -> int:
        return self.GetPosition().y

    def GetCenter(self) -> VECTOR2I:
        return self.GetPosition()

    def Rotate(self, center: Any, angle: Any) -> None:
        _turn(self._p, degrees_of(angle), (center.x, center.y))
        self._touch()

    def Flip(self, center: Any = None, direction: Any = False) -> None:
        """Flip to the other side about ``center``; KiCad does it, so the result is its own."""
        board = self.GetBoard()
        if self._owner is None or self._owner is not board:
            raise RuntimeError("only an item already on the board can be flipped")
        about = VECTOR2I(center) if center is not None else self.GetPosition()
        before = self.GetPosition()
        board._flip(self, bool(direction))
        after = self.GetPosition()
        # The API flips an item about its own centre; carry it over to the mirrored point.
        want = (
            VECTOR2I(before.x, 2 * about.y - before.y)
            if direction
            else VECTOR2I(2 * about.x - before.x, before.y)
        )
        if want != after:
            self.Move(want - after)

    # shape
    def _polygons(self, layer: int, grow: int, error: float) -> List[List[Point]]:
        return []

    def TransformShapeToPolygon(
        self, poly: SHAPE_POLY_SET, layer: int, clearance: int = 0, error: int = ARC_ERROR, *_: Any
    ) -> None:
        for points in self._polygons(layer, int(clearance), error):
            poly.add(points)

    def GetEffectiveShape(self, *_: Any) -> SHAPE_POLY_SET:
        poly = SHAPE_POLY_SET()
        self.TransformShapeToPolygon(poly, self.GetLayer())
        return poly

    def _measure(self) -> Optional[BOX2I]:
        return None

    def GetBoundingBox(self, *_: Any) -> BOX2I:
        if self._box is None:
            self._box = self._measure() or self._ask_box()
        return self._box.copy()

    def _ask_box(self) -> BOX2I:
        board = self.GetBoard()
        box = board._box_of(self) if board is not None and self._owner is not None else None
        return box or BOX2I(self.GetPosition(), VECTOR2I(0, 0))

    def HitTest(self, p: Any, accuracy: int = 0) -> bool:
        for points in self._polygons(self.GetLayer(), 0, ARC_ERROR):
            if inside(points, p.x, p.y) or edge_distance(points, p.x, p.y) <= max(accuracy, 1):
                return True
        return False

    def Duplicate(self, *_: Any) -> Any:
        proto = type(self._p)()
        proto.CopyFrom(self._p)
        fresh_ids(proto)
        copy = type(self)(self.GetBoard(), proto)
        copy._hint, copy._owner = self.GetBoard(), None
        return copy

    def CopyFrom(self, other: "BOARD_ITEM") -> None:
        keep = self._p.id.value
        self._p.CopyFrom(other._p)
        self._p.id.value = keep
        self._touch()

    def __repr__(self) -> str:
        return f"<{self._class} {self._p.id.value}>"


class NETINFO_ITEM:
    """A net. The API knows nets by name, so the numbers are this session's own."""

    def __init__(self, board: Any = None, name: str = "", code: int = -1) -> None:
        self._board, self._name, self._code = board, str(name), code
        self._class_name: Optional[str] = None

    def GetNetname(self) -> str:
        return self._name

    def GetShortNetname(self) -> str:
        return self._name.rsplit("/", 1)[-1]

    def GetNetCode(self) -> int:
        return self._code

    def GetClass(self) -> str:
        return "NETINFO_ITEM"

    def Type(self) -> int:
        return PCB_NETINFO_T

    def GetNetClassSlow(self) -> Any:
        return self._board._class_of(self._name)

    def GetNetClassName(self) -> str:
        return self._class_name or (self._board._class_of(self._name).GetName())

    def SetNetClass(self, netclass: Any) -> None:
        self._class_name = str(netclass.GetName())

    def __eq__(self, o: Any) -> bool:
        return isinstance(o, NETINFO_ITEM) and o._name == self._name

    def __hash__(self) -> int:
        return hash(self._name)


class _Connected(BOARD_ITEM):
    """An item with a net."""

    def _net_message(self) -> Any:
        return self._p.net

    def GetNetname(self) -> str:
        return self._net_message().name

    GetDisplayNetname = GetNetname

    def GetNetCode(self) -> int:
        name = self.GetNetname()
        board = self.GetBoard()
        return board._net(name).GetNetCode() if name and board is not None else 0

    def GetNet(self) -> Any:
        board = self.GetBoard()
        return board._net(self.GetNetname()) if board is not None else None

    def SetNet(self, net: Any) -> None:
        self._net_message().name = net.GetNetname() if net is not None else ""
        self._net_message().ClearField("code")
        self._touch()

    def SetNetCode(self, code: int, *_: Any) -> bool:
        net = self.GetBoard().GetNetInfo().GetNetItem(code) if code else None
        self.SetNet(net)
        return net is not None or not code

    def GetNetClassName(self) -> str:
        return self.GetEffectiveNetClass().GetName()

    def GetEffectiveNetClass(self) -> Any:
        return self.GetBoard()._class_of(self.GetNetname())

    def _local_clearance(self) -> Optional[int]:
        return None

    def GetOwnClearance(self, layer: int = -1, *_: Any) -> int:
        own = self._local_clearance()
        if own is None:
            own = int(self.GetEffectiveNetClass().GetClearance())
        return max(own, self.GetBoard().GetDesignSettings().m_MinClearance)


# --- tracks ----------------------------------------------------------------------------


class PCB_TRACK(_Connected):
    _message, _class, _type = pb.Track, "PCB_TRACK", PCB_TRACE_T

    def _new(self) -> Any:
        p = self._message(locked=base.LS_UNLOCKED, layer=to_api(F_Cu))
        p.width.value_nm = 200000
        for end in ("start", "end"):
            getattr(p, end).SetInParent()
        return p

    def GetStart(self) -> VECTOR2I:
        return vec(self._p.start)

    def GetEnd(self) -> VECTOR2I:
        return vec(self._p.end)

    GetPosition = GetStart

    def SetStart(self, p: Any) -> None:
        put(self._p.start, p)
        self._touch()

    def SetEnd(self, p: Any) -> None:
        put(self._p.end, p)
        self._touch()

    def GetCenter(self) -> VECTOR2I:
        a, b = self.GetStart(), self.GetEnd()
        return VECTOR2I((a.x + b.x) // 2, (a.y + b.y) // 2)

    def GetWidth(self, *_: Any) -> int:
        return self._p.width.value_nm

    def SetWidth(self, width: Any, *_: Any) -> None:
        self._p.width.value_nm = int(width)
        self._touch()

    def GetLength(self) -> float:
        a, b = self.GetStart(), self.GetEnd()
        return math.hypot(b.x - a.x, b.y - a.y)

    def _path(self, error: float = ARC_ERROR) -> List[Point]:
        return [_pt(self._p.start), _pt(self._p.end)]

    def _polygons(self, layer: int, grow: int, error: float) -> List[List[Point]]:
        path, half = self._path(error), self.GetWidth() / 2 + grow
        return [capsule(a, b, half, error) for a, b in zip(path, path[1:])]

    def _measure(self) -> BOX2I:
        return BOX2I.of(self._path(), (self.GetWidth() + 1) // 2)

    def HitTest(self, p: Any, accuracy: int = 0) -> bool:
        path, reach = self._path(), self.GetWidth() / 2 + accuracy
        return any(segment_distance(p.x, p.y, a, b) <= reach for a, b in zip(path, path[1:]))


class PCB_ARC(PCB_TRACK):
    _message, _class, _type = pb.Arc, "PCB_ARC", PCB_ARC_T

    def _new(self) -> Any:
        p = super()._new()
        p.mid.SetInParent()
        return p

    def GetMid(self) -> VECTOR2I:
        return vec(self._p.mid)

    def SetMid(self, p: Any) -> None:
        put(self._p.mid, p)
        self._touch()

    def _arc(self) -> Tuple[Point, Point, Point, Optional[Point]]:
        a, m, b = _pt(self._p.start), _pt(self._p.mid), _pt(self._p.end)
        return a, m, b, arc_center(a, m, b)

    def GetCenter(self) -> VECTOR2I:
        c = self._arc()[3]
        return VECTOR2I(round(c[0]), round(c[1])) if c else super().GetCenter()

    GetPosition = GetCenter

    def GetRadius(self) -> float:
        a, _m, _b, c = self._arc()
        return math.hypot(a[0] - c[0], a[1] - c[1]) if c else math.inf

    def GetAngle(self) -> EDA_ANGLE:
        a, m, b, c = self._arc()
        return EDA_ANGLE(math.degrees(arc_sweep(a, m, b, c)) if c else 0.0)

    def GetLength(self) -> float:
        a, m, b, c = self._arc()
        return abs(arc_sweep(a, m, b, c)) * self.GetRadius() if c else super().GetLength()

    def _path(self, error: float = ARC_ERROR) -> List[Point]:
        return arc_points(_pt(self._p.start), _pt(self._p.mid), _pt(self._p.end), error)

    def _measure(self) -> BOX2I:
        return BOX2I.of(self._path(100), (self.GetWidth() + 1) // 2)


class PCB_VIA(PCB_TRACK):
    _message, _class, _type = pb.Via, "PCB_VIA", PCB_VIA_T

    def _new(self) -> Any:
        p = pb.Via(locked=base.LS_UNLOCKED, type=pb.VT_THROUGH)
        p.position.SetInParent()
        stack = p.pad_stack
        stack.type = pb.PST_NORMAL
        stack.unconnected_layer_removal = pb.ULR_KEEP
        one = stack.copper_layers.add(layer=to_api(F_Cu), shape=pb.PSS_CIRCLE)
        one.size.x_nm = one.size.y_nm = 600000
        stack.drill.shape = pb.DS_CIRCLE
        stack.drill.diameter.x_nm = stack.drill.diameter.y_nm = 300000
        self._p = p
        self._span(F_Cu, B_Cu)
        return p

    def _span(self, top: int, bottom: int) -> None:
        stack = self._p.pad_stack
        lo, hi = sorted((top, bottom), key=copper_order)
        stack.drill.start_layer, stack.drill.end_layer = to_api(lo), to_api(hi)
        del stack.layers[:]
        stack.layers.extend(
            to_api(x)
            for x in LSET.AllCuMask().CuStack()
            if copper_order(lo) <= copper_order(x) <= copper_order(hi)
        )

    def GetPosition(self) -> VECTOR2I:
        return vec(self._p.position)

    GetStart = GetEnd = GetCenter = GetPosition

    def SetPosition(self, p: Any) -> None:
        put(self._p.position, p)
        self._touch()

    SetStart = SetEnd = SetPosition

    def _size_on(self, layer: Any) -> Any:
        entries = self._p.pad_stack.copper_layers
        for one in entries:
            if layer is not None and from_api(one.layer) == layer:
                return one.size
        return entries[0].size

    def GetWidth(self, layer: Any = None) -> int:
        return self._size_on(layer).x_nm

    def GetFrontWidth(self) -> int:
        return self.GetWidth(F_Cu)

    def SetWidth(self, width: Any, value: Any = None) -> None:
        """``SetWidth(width)`` for every layer, or ``SetWidth(layer, width)``."""
        targets = self._p.pad_stack.copper_layers
        if value is not None:
            targets, width = [x for x in targets if from_api(x.layer) == width], value
        for one in targets:
            one.size.x_nm = one.size.y_nm = int(width)
        self._touch()

    def GetDrill(self) -> int:
        return self._p.pad_stack.drill.diameter.x_nm

    GetDrillValue = GetDrill

    def SetDrill(self, drill: Any) -> None:
        hole = self._p.pad_stack.drill.diameter
        hole.x_nm = hole.y_nm = int(drill)
        self._touch()

    def TopLayer(self) -> int:
        return from_api(self._p.pad_stack.drill.start_layer)

    def BottomLayer(self) -> int:
        return from_api(self._p.pad_stack.drill.end_layer)

    GetLayer = TopLayer

    def SetLayer(self, layer: int) -> None:
        self.SetLayerPair(layer, self.BottomLayer())

    def SetLayerPair(self, top: int, bottom: int) -> None:
        self._span(top, bottom)
        self._touch()

    def GetLayerSet(self) -> LSET:
        lo, hi = copper_order(self.TopLayer()), copper_order(self.BottomLayer())
        board = self.GetBoard()
        stack = board.GetEnabledLayers() if board is not None else LSET.AllCuMask()
        return LSET(x for x in stack.CuStack() if lo <= copper_order(x) <= hi)

    def GetViaType(self) -> int:
        kinds = {v: k for k, v in _VIA_TYPES.items()}
        return kinds.get(self._p.type, VIATYPE_BLIND)

    def SetViaType(self, kind: int) -> None:
        self._p.type = _VIA_TYPES[int(kind)]
        self._touch()

    def GetIsFree(self) -> bool:
        return bool(getattr(self._p, "is_free", False))

    def SetIsFree(self, free: bool = True) -> None:
        # KiCad 10.0.7 and kicad-python 0.9 know the flag; before, vias stay as KiCad made them.
        if "is_free" in pb.Via.DESCRIPTOR.fields_by_name:
            self._p.is_free = bool(free)
            self._touch()

    def GetLength(self) -> float:
        return 0.0

    def _polygons(self, layer: int, grow: int, error: float) -> List[List[Point]]:
        return [circle_points(_pt(self._p.position), self.GetWidth(layer) / 2 + grow, error)]

    def _measure(self) -> BOX2I:
        widest = max(x.size.x_nm for x in self._p.pad_stack.copper_layers)
        return BOX2I.of([_pt(self._p.position)], (widest + 1) // 2)

    def HitTest(self, p: Any, accuracy: int = 0) -> bool:
        at = self.GetPosition()
        return math.hypot(p.x - at.x, p.y - at.y) <= self.GetWidth() / 2 + accuracy


# --- pads ------------------------------------------------------------------------------

_PAD_SHAPES = {
    PAD_SHAPE_CIRCLE: pb.PSS_CIRCLE,
    PAD_SHAPE_RECT: pb.PSS_RECTANGLE,
    PAD_SHAPE_OVAL: pb.PSS_OVAL,
    PAD_SHAPE_TRAPEZOID: pb.PSS_TRAPEZOID,
    PAD_SHAPE_ROUNDRECT: pb.PSS_ROUNDRECT,
    PAD_SHAPE_CHAMFERED_RECT: pb.PSS_CHAMFEREDRECT,
    PAD_SHAPE_CUSTOM: pb.PSS_CUSTOM,
}
_PAD_KINDS = {
    PAD_ATTRIB_PTH: pb.PT_PTH,
    PAD_ATTRIB_SMD: pb.PT_SMD,
    PAD_ATTRIB_CONN: pb.PT_EDGE_CONNECTOR,
    PAD_ATTRIB_NPTH: pb.PT_NPTH,
}


def _key(table: Dict[int, int], value: int, default: int) -> int:
    return next((k for k, v in table.items() if v == value), default)


class PAD(_Connected):
    _message, _class, _type = pb.Pad, "PAD", PCB_PAD_T

    def _new(self) -> Any:
        p = pb.Pad(locked=base.LS_UNLOCKED, type=pb.PT_PTH)
        p.position.SetInParent()
        stack = p.pad_stack
        stack.type = pb.PST_NORMAL
        stack.unconnected_layer_removal = pb.ULR_KEEP
        one = stack.copper_layers.add(layer=to_api(F_Cu), shape=pb.PSS_CIRCLE)
        one.size.x_nm = one.size.y_nm = 1524000
        one.offset.SetInParent()
        stack.drill.shape = pb.DS_CIRCLE
        stack.drill.start_layer, stack.drill.end_layer = to_api(F_Cu), to_api(B_Cu)
        stack.drill.diameter.x_nm = stack.drill.diameter.y_nm = 762000
        stack.layers.extend(to_api(x) for x in self.PTHMask())
        return p

    @staticmethod
    def PTHMask() -> LSET:
        return LSET([*LSET.AllCuMask(), F_Mask, B_Mask])

    @staticmethod
    def SMDMask() -> LSET:
        return LSET([F_Cu, F_Paste, F_Mask])

    @staticmethod
    def UnplatedHoleMask() -> LSET:
        return PAD.PTHMask()

    def GetPosition(self) -> VECTOR2I:
        return vec(self._p.position)

    def GetFPRelativePosition(self) -> VECTOR2I:
        """Position in the footprint's own frame, before its rotation."""
        home = self.GetParentFootprint()
        d = self.GetPosition() - home.GetPosition()
        x, y = rotate(d.x, d.y, -home.GetOrientationDegrees())
        return VECTOR2I(round(x), round(y))

    def SetFPRelativePosition(self, p: Any) -> None:
        home = self.GetParentFootprint()
        x, y = rotate(p.x, p.y, home.GetOrientationDegrees())
        self.SetPosition(home.GetPosition() + VECTOR2I(round(x), round(y)))

    def GetNumber(self) -> str:
        return self._p.number

    GetName = GetPadName = GetNumber

    def SetNumber(self, number: Any) -> None:
        self._p.number = str(number)
        self._touch()

    SetName = SetPadName = SetNumber

    def _stack(self, layer: Any = None) -> Any:
        entries = self._p.pad_stack.copper_layers
        if layer is not None and len(entries) > 1:
            side = {F_Mask: F_Cu, F_Paste: F_Cu, B_Mask: B_Cu, B_Paste: B_Cu}.get(layer, layer)
            for one in entries:
                if from_api(one.layer) == side:
                    return one
            if is_copper(side) and len(entries) == 3:  # front, inner, back
                return entries[1]
        return entries[0]

    def GetShape(self, layer: Any = None) -> int:
        return _key(_PAD_SHAPES, self._stack(layer).shape, PAD_SHAPE_CUSTOM)

    def SetShape(self, shape: int, *more: Any) -> None:
        shape = more[0] if more else shape
        for one in self._p.pad_stack.copper_layers:
            one.shape = _PAD_SHAPES[int(shape)]
        self._touch()

    def GetSize(self, layer: Any = None) -> VECTOR2I:
        return vec(self._stack(layer).size)

    def SetSize(self, size: Any, *more: Any) -> None:
        size = more[0] if more else size
        for one in self._p.pad_stack.copper_layers:
            put(one.size, size)
        self._touch()

    def GetOffset(self, layer: Any = None) -> VECTOR2I:
        return vec(self._stack(layer).offset)

    def GetAttribute(self) -> int:
        return _key(_PAD_KINDS, self._p.type, PAD_ATTRIB_SMD)

    def SetAttribute(self, kind: int) -> None:
        self._p.type = _PAD_KINDS[int(kind)]
        if int(kind) in (PAD_ATTRIB_SMD, PAD_ATTRIB_CONN):
            put(self._p.pad_stack.drill.diameter, VECTOR2I(0, 0))
        self._touch()

    def GetDrillSize(self) -> VECTOR2I:
        return vec(self._p.pad_stack.drill.diameter)

    def SetDrillSize(self, size: Any) -> None:
        drill = self._p.pad_stack.drill
        put(drill.diameter, size)
        drill.shape = pb.DS_CIRCLE if size.x == size.y else pb.DS_OBLONG
        self._touch()

    def GetLayerSet(self) -> LSET:
        return LSET(from_api(x) for x in self._p.pad_stack.layers)

    def SetLayerSet(self, layers: Any) -> None:
        stack = self._p.pad_stack
        del stack.layers[:]
        stack.layers.extend(to_api(x) for x in LSET(layers))
        self._touch()

    def GetLayer(self) -> int:
        layers = self.GetLayerSet()
        for side in (F_Cu, B_Cu):
            if layers.Contains(side):
                return side
        return B_Cu if self.IsFlipped() else F_Cu

    def IsFlipped(self) -> bool:
        owner = self.GetParentFootprint()
        return bool(owner and owner.IsFlipped())

    def GetOrientation(self) -> EDA_ANGLE:
        return EDA_ANGLE(self._p.pad_stack.angle.value_degrees)

    def GetOrientationDegrees(self) -> float:
        return self._p.pad_stack.angle.value_degrees

    def SetOrientation(self, angle: Any) -> None:
        self._p.pad_stack.angle.value_degrees = normalize180(degrees_of(angle))
        self._touch()

    SetOrientationDegrees = SetOrientation

    def _local_clearance(self) -> Optional[int]:
        if self._p.HasField("copper_clearance_override"):
            return self._p.copper_clearance_override.value_nm
        owner = self.GetParentFootprint()
        return owner._local_clearance() if owner else None

    def SetLocalClearance(self, clearance: Any) -> None:
        if clearance is None:
            self._p.ClearField("copper_clearance_override")
        else:
            self._p.copper_clearance_override.value_nm = int(clearance)
        self._touch()

    def _frame(self, points: Iterable[Point], one: Any) -> List[Point]:
        """From the pad's own frame to the board."""
        deg, (px, py) = self._p.pad_stack.angle.value_degrees, _pt(self._p.position)
        ox, oy = _pt(one.offset)
        turned = (rotate(x + ox, y + oy, deg) for x, y in points)
        return [(px + x, py + y) for x, y in turned]

    def _polygons(self, layer: int, grow: int, error: float) -> List[List[Point]]:
        one = self._stack(layer)
        shapes = [_pad_outline(one, one.shape, grow, error)]
        if one.shape == pb.PSS_CUSTOM:
            shapes = [_pad_outline(one, one.custom_anchor_shape, grow, error)]
            flat = pb.PadStackLayer()
            flat.offset.SetInParent()
            for part in one.custom_shapes:
                shapes += _graphic_polygons(part.shape, grow, error, solid=True)
            return [self._frame(s, flat if i else one) for i, s in enumerate(shapes) if s]
        return [self._frame(s, one) for s in shapes if s]

    def _measure(self) -> BOX2I:
        points: List[Point] = []
        for one in self._p.pad_stack.copper_layers:
            points += [q for s in self._polygons(from_api(one.layer), 0, 250) for q in s]
        hole = self.GetDrillSize()
        if hole.x > 0:
            plain = pb.PadStackLayer()
            plain.offset.SetInParent()
            points += self._frame(rounded_rect(hole.x, hole.y, min(hole.x, hole.y) / 2), plain)
        return BOX2I.of(points)


def _pad_outline(one: Any, shape: int, grow: int, error: float) -> List[Point]:
    w, h = one.size.x_nm + 2 * grow, one.size.y_nm + 2 * grow
    short = min(one.size.x_nm, one.size.y_nm)
    if w <= 0 or h <= 0:
        return []
    if shape == pb.PSS_CIRCLE:
        return circle_points((0, 0), w / 2, error)
    if shape == pb.PSS_OVAL:
        return rounded_rect(w, h, min(w, h) / 2, error)
    if shape == pb.PSS_ROUNDRECT:
        return rounded_rect(w, h, short * one.corner_rounding_ratio + grow, error)
    if shape == pb.PSS_TRAPEZOID:
        dx, dy = one.trapezoid_delta.x_nm / 2, one.trapezoid_delta.y_nm / 2
        return [
            (-w / 2 - dy, h / 2 + dx),
            (w / 2 + dy, h / 2 - dx),
            (w / 2 - dy, -h / 2 + dx),
            (-w / 2 + dy, -h / 2 - dx),
        ]
    if shape == pb.PSS_CHAMFEREDRECT:
        c, cut = short * one.chamfer_ratio, one.chamfered_corners
        out: List[Point] = []
        for sx, sy, on in (
            (-1, -1, cut.top_left),
            (1, -1, cut.top_right),
            (1, 1, cut.bottom_right),
            (-1, 1, cut.bottom_left),
        ):
            x, y = sx * w / 2, sy * h / 2
            if not on:
                out.append((x, y))
                continue
            pair = [(x - sx * c, y), (x, y - sy * c)]
            out += pair if sx * sy > 0 else pair[::-1]
        return _wound(out)
    return rounded_rect(w, h, grow, error)


def _wound(points: List[Point]) -> List[Point]:
    """Corner points of a convex outline put in order around the centre."""
    return sorted(points, key=lambda p: math.atan2(p[1], p[0]))


# --- graphics --------------------------------------------------------------------------


def _bezier(b: Any, n: int = 24) -> List[Point]:
    p = [_pt(x) for x in (b.start, b.control1, b.control2, b.end)]
    out = []
    for i in range(n + 1):
        t = i / n
        k = ((1 - t) ** 3, 3 * t * (1 - t) ** 2, 3 * t * t * (1 - t), t**3)
        out.append((sum(w * q[0] for w, q in zip(k, p)), sum(w * q[1] for w, q in zip(k, p))))
    return out


def graphic_paths(shape: Any, error: float = ARC_ERROR) -> List[List[Point]]:
    """The drawn line of a graphic: closed ones repeat their first point."""
    kind = shape.WhichOneof("geometry")
    if kind == "segment":
        return [[_pt(shape.segment.start), _pt(shape.segment.end)]]
    if kind == "arc":
        return [arc_points(_pt(shape.arc.start), _pt(shape.arc.mid), _pt(shape.arc.end), error)]
    if kind == "bezier":
        return [_bezier(shape.bezier)]
    if kind == "circle":
        c, r = _pt(shape.circle.center), _pt(shape.circle.radius_point)
        ring = circle_points(c, math.hypot(r[0] - c[0], r[1] - c[1]), error)
        return [[*ring, ring[0]]]
    if kind == "rectangle":
        ring = _rect_corners(shape.rectangle)
        radius = shape.rectangle.corner_radius.value_nm if hasattr(
            shape.rectangle, "corner_radius"
        ) else 0  # fmt: skip
        if radius:
            (x0, y0), (x1, y1) = ring[0], ring[2]
            mx, my = (x0 + x1) / 2, (y0 + y1) / 2
            ring = [
                (mx + x, my + y) for x, y in rounded_rect(abs(x1 - x0), abs(y1 - y0), radius, error)
            ]
        return [[*ring, ring[0]]]
    if kind == "polygon":
        rings = [poly_points(poly.outline, error) for poly in shape.polygon.polygons]
        return [[*ring, ring[0]] for ring in rings if ring]
    return []


def _graphic_polygons(shape: Any, grow: int, error: float, solid: bool) -> List[List[Point]]:
    """What a graphic covers: its line, and its inside when filled."""
    half = shape.attributes.stroke.width.value_nm / 2 + grow
    filled = shape.attributes.fill.fill_type == base.GFT_FILLED
    out: List[List[Point]] = []
    for path in graphic_paths(shape, error):
        closed = len(path) > 2 and path[0] == path[-1]
        if closed and (filled or (solid and shape.WhichOneof("geometry") == "polygon")):
            out.append(path[:-1])
        if half > 0:
            out += [capsule(a, b, half, error) for a, b in zip(path, path[1:])]
    return out


class PCB_SHAPE(_Connected):
    _message, _class, _type = pb.BoardGraphicShape, "PCB_SHAPE", PCB_SHAPE_T

    def __init__(self, parent: Any = None, proto: Any = None) -> None:
        kind = proto if isinstance(proto, int) else None
        super().__init__(parent, None if kind is not None else proto)
        if kind is not None:
            self.SetShape(kind)

    def _new(self) -> Any:
        p = pb.BoardGraphicShape(locked=base.LS_UNLOCKED, layer=to_api(F_Cu))
        p.shape.attributes.stroke.width.value_nm = 100000
        p.shape.attributes.stroke.style = enums.SLS_SOLID
        p.shape.attributes.fill.fill_type = base.GFT_UNFILLED
        p.shape.segment.start.SetInParent()
        p.shape.segment.end.SetInParent()
        return p

    def _geometry(self) -> Any:
        return getattr(self._p.shape, self._p.shape.WhichOneof("geometry"))

    def GetShape(self) -> int:
        kind = self._p.shape.WhichOneof("geometry")
        return _SHAPES.index(kind) if kind in _SHAPES else -1

    def ShowShape(self) -> str:
        return {0: "Line", 1: "Rect", 2: "Arc", 3: "Circle", 4: "Polygon", 5: "Bezier Curve"}.get(
            self.GetShape(), "??"
        )

    SHAPE_T_asString = ShowShape

    def SetShape(self, shape: int) -> None:
        getattr(self._p.shape, _SHAPES[int(shape)]).SetInParent()
        self._arc_parts: Dict[str, VECTOR2I] = {}
        self._touch()

    def GetWidth(self) -> int:
        return self._p.shape.attributes.stroke.width.value_nm

    def SetWidth(self, width: Any) -> None:
        self._p.shape.attributes.stroke.width.value_nm = int(width)
        self._touch()

    def IsFilled(self) -> bool:
        return self._p.shape.attributes.fill.fill_type == base.GFT_FILLED

    def SetFilled(self, on: bool = True) -> None:
        self._p.shape.attributes.fill.fill_type = base.GFT_FILLED if on else base.GFT_UNFILLED
        self._touch()

    SetFillMode = SetFilled

    def _ends(self) -> Tuple[Any, Any]:
        g = self._geometry()
        return {
            "segment": lambda: (g.start, g.end),
            "arc": lambda: (g.start, g.end),
            "bezier": lambda: (g.start, g.end),
            "rectangle": lambda: (g.top_left, g.bottom_right),
            "circle": lambda: (g.center, g.radius_point),
        }.get(self._p.shape.WhichOneof("geometry"), lambda: (None, None))()

    def GetStart(self) -> VECTOR2I:
        one = self._ends()[0]
        return vec(one) if one is not None else self.GetPosition()

    def GetEnd(self) -> VECTOR2I:
        one = self._ends()[1]
        return vec(one) if one is not None else self.GetPosition()

    def _set(self, which: str, p: Any) -> None:
        """An arc is stored as start, middle and end. pcbnew builds one from a centre and
        two ends, going clockwise on screen, so the three are kept until all are known."""
        if self.GetShape() != SHAPE_T_ARC:
            i = 1 if which == "end" else 0
            put(self._ends()[i], p)
            self._touch()
            return
        parts = getattr(self, "_arc_parts", {}) or {}
        if not parts and self._geometry().HasField("mid"):
            parts = {"start": self.GetStart(), "end": self.GetEnd(), "center": self.GetCenter()}
        parts[which] = VECTOR2I(p)
        self._arc_parts = parts
        for name in ("start", "end"):
            if name in parts:
                put(getattr(self._geometry(), name), parts[name])
        if len(parts) == 3:
            a, b, c = parts["start"], parts["end"], parts["center"]
            t0, t1 = math.atan2(a.y - c.y, a.x - c.x), math.atan2(b.y - c.y, b.x - c.x)
            t, r = t0 + ((t1 - t0) % math.tau) / 2, math.hypot(a.x - c.x, a.y - c.y)
            mid = VECTOR2I(round(c.x + r * math.cos(t)), round(c.y + r * math.sin(t)))
            put(self._geometry().mid, mid)
        self._touch()

    def SetStart(self, p: Any) -> None:
        self._set("start", p)

    def SetEnd(self, p: Any) -> None:
        self._set("end", p)

    def SetCenter(self, p: Any) -> None:
        self._set("center", p)

    def SetArcGeometry(self, start: Any, mid: Any, end: Any) -> None:
        self.SetShape(SHAPE_T_ARC)
        arc = self._geometry()
        put(arc.start, start)
        put(arc.mid, mid)
        put(arc.end, end)
        self._touch()

    def GetArcMid(self) -> VECTOR2I:
        return vec(self._geometry().mid)

    def GetCenter(self) -> VECTOR2I:
        kind, g = self._p.shape.WhichOneof("geometry"), self._geometry()
        if kind == "circle":
            return vec(g.center)
        if kind == "arc":
            c = arc_center(_pt(g.start), _pt(g.mid), _pt(g.end))
            if c:
                return VECTOR2I(round(c[0]), round(c[1]))
        return self.GetBoundingBox().GetCenter()

    def GetPosition(self) -> VECTOR2I:
        kind, g = self._p.shape.WhichOneof("geometry"), self._geometry()
        if kind == "polygon":
            paths = graphic_paths(self._p.shape)
            return VECTOR2I(*paths[0][0]) if paths else VECTOR2I()
        if kind in ("circle", "arc"):
            return self.GetCenter()
        return vec(g.top_left if kind == "rectangle" else g.start)

    def GetRadius(self) -> int:
        kind, g = self._p.shape.WhichOneof("geometry"), self._geometry()
        edge = g.radius_point if kind == "circle" else g.start
        c = self.GetCenter()
        return round(math.hypot(edge.x_nm - c.x, edge.y_nm - c.y))

    def SetRadius(self, radius: Any) -> None:
        c = self.GetCenter()
        put(self._geometry().radius_point, VECTOR2I(c.x + int(radius), c.y))
        self._touch()

    def GetPolyShape(self) -> SHAPE_POLY_SET:
        return poly_from_api(self._p.shape.polygon)

    def SetPolyShape(self, poly: SHAPE_POLY_SET) -> None:
        poly_to_api(poly, self._p.shape.polygon)
        self._touch()

    def SetPolyPoints(self, points: Iterable[Any]) -> None:
        self.SetPolyShape(SHAPE_POLY_SET([[[VECTOR2I(p) for p in points]]]))

    def GetLength(self) -> float:
        paths = graphic_paths(self._p.shape, 100)
        return sum(math.dist(a, b) for p in paths for a, b in zip(p, p[1:]))

    def _polygons(self, layer: int, grow: int, error: float) -> List[List[Point]]:
        return _graphic_polygons(self._p.shape, grow, error, solid=False)

    def _measure(self) -> BOX2I:
        points = [q for path in graphic_paths(self._p.shape, 100) for q in path]
        return BOX2I.of(points, (self.GetWidth() + 1) // 2)


# --- text ------------------------------------------------------------------------------

_H = {-1: enums.HA_LEFT, 0: enums.HA_CENTER, 1: enums.HA_RIGHT}
_V = {-1: enums.VA_TOP, 0: enums.VA_CENTER, 1: enums.VA_BOTTOM}


def new_text(layer: int, size: int = 1270000, thickness: int = 0) -> Any:
    p = pb.BoardText(layer=to_api(layer), locked=base.LS_UNLOCKED)
    p.id.value = KIID().AsString()
    p.text.position.SetInParent()
    a = p.text.attributes
    a.horizontal_alignment, a.vertical_alignment = _H[0], _V[0]
    a.line_spacing, a.visible = 1.0, True
    a.size.x_nm = a.size.y_nm = size
    a.stroke_width.value_nm = thickness
    return p


class PCB_TEXT(BOARD_ITEM):
    _message, _class, _type = pb.BoardText, "PCB_TEXT", PCB_TEXT_T

    def _new(self) -> Any:
        return new_text(F_Cu)

    @property
    def _text(self) -> Any:
        return self._p.text

    def GetText(self) -> str:
        return self._text.text

    def SetText(self, text: Any) -> None:
        self._text.text = str(text)
        self._touch()

    def GetShownText(self, *_: Any) -> str:
        return self._text.text

    def GetPosition(self) -> VECTOR2I:
        return vec(self._text.position)

    GetTextPos = GetPosition

    def SetPosition(self, p: Any) -> None:
        put(self._text.position, p)
        self._touch()

    SetTextPos = SetPosition

    def GetTextAngle(self) -> EDA_ANGLE:
        return EDA_ANGLE(self._text.attributes.angle.value_degrees)

    def GetTextAngleDegrees(self) -> float:
        return self._text.attributes.angle.value_degrees

    def SetTextAngle(self, angle: Any) -> None:
        self._text.attributes.angle.value_degrees = normalize180(degrees_of(angle))
        self._touch()

    SetTextAngleDegrees = SetTextAngle

    def GetTextSize(self) -> VECTOR2I:
        return vec(self._text.attributes.size)

    def SetTextSize(self, size: Any, *_: Any) -> None:
        put(self._text.attributes.size, size)
        self._touch()

    def GetTextThickness(self) -> int:
        return self._text.attributes.stroke_width.value_nm

    def SetTextThickness(self, width: Any) -> None:
        self._text.attributes.stroke_width.value_nm = int(width)
        self._touch()

    def IsVisible(self) -> bool:
        return self._text.attributes.visible

    def SetVisible(self, on: bool = True) -> None:
        self._text.attributes.visible = bool(on)
        self._touch()

    def GetHorizJustify(self) -> int:
        return _key(_H, self._text.attributes.horizontal_alignment, 0)

    def SetHorizJustify(self, value: int) -> None:
        self._text.attributes.horizontal_alignment = _H[int(value)]
        self._touch()

    def GetVertJustify(self) -> int:
        return _key(_V, self._text.attributes.vertical_alignment, 0)

    def SetVertJustify(self, value: int) -> None:
        self._text.attributes.vertical_alignment = _V[int(value)]
        self._touch()

    def GetAttributes(self) -> Any:
        copy = base.TextAttributes()
        copy.CopyFrom(self._text.attributes)
        return copy

    def SetAttributes(self, attributes: Any) -> None:
        self._text.attributes.CopyFrom(attributes)
        self._touch()


def _flag(name: str) -> Tuple[Any, Any]:
    def get(self: Any) -> bool:
        return bool(getattr(self._text.attributes, name))

    def set_(self: Any, on: bool = True) -> None:
        setattr(self._text.attributes, name, bool(on))
        self._touch()

    return get, set_


PCB_TEXT.IsBold, PCB_TEXT.SetBold = _flag("bold")  # type: ignore[attr-defined]
PCB_TEXT.IsItalic, PCB_TEXT.SetItalic = _flag("italic")  # type: ignore[attr-defined]
PCB_TEXT.IsMirrored, PCB_TEXT.SetMirrored = _flag("mirrored")  # type: ignore[attr-defined]
PCB_TEXT.IsKeepUpright, PCB_TEXT.SetKeepUpright = _flag("keep_upright")  # type: ignore


class PCB_FIELD(PCB_TEXT):
    """A footprint field. ``_f`` is the field's message, ``_p`` the text in it."""

    _class, _type = "PCB_FIELD", PCB_FIELD_T

    def __init__(self, owner: Any, field: Any) -> None:
        self._f = field
        super().__init__(owner, field.text)

    def GetName(self, *_: Any) -> str:
        return self._f.name

    GetCanonicalName = GetName

    def SetName(self, name: Any) -> None:
        self._f.name = str(name)
        self._touch()

    def IsVisible(self) -> bool:
        return self._f.visible

    def SetVisible(self, on: bool = True) -> None:
        self._f.visible = bool(on)
        self._touch()


class OTHER_ITEM(BOARD_ITEM):
    """An item kept as KiCad sent it: text boxes, dimensions, tables, images, barcodes."""

    def __init__(self, parent: Any, proto: Any) -> None:
        super().__init__(parent, proto)
        name = type(proto).__name__
        self._class = {"BoardTextBox": "PCB_TEXTBOX", "Dimension": "PCB_DIMENSION"}.get(
            name, "PCB_" + name.upper()
        )
        self._type = {"BoardTextBox": PCB_TEXTBOX_T, "Dimension": PCB_DIMENSION_T}.get(name, 0)
        if name == "BoardTextBox":
            self.GetText = lambda: self._p.textbox.text
            self.SetText = self._set_text

    def _set_text(self, text: Any) -> None:
        self._p.textbox.text = str(text)
        self._touch()

    def GetPosition(self) -> VECTOR2I:
        for name in ("position", "textbox"):
            if name in self._p.DESCRIPTOR.fields_by_name:
                value = getattr(self._p, name)
                return vec(value.top_left if name == "textbox" else value)
        return self._ask_box().GetPosition() if self._owner is not None else VECTOR2I()

    def _ask_box(self) -> BOX2I:
        board = self.GetBoard()
        return (board._box_of(self) if board is not None else None) or BOX2I()


# --- zones -----------------------------------------------------------------------------

_CONNECTIONS = {
    ZONE_CONNECTION_INHERITED: pb.ZCS_INHERITED,
    ZONE_CONNECTION_NONE: pb.ZCS_NONE,
    ZONE_CONNECTION_THERMAL: pb.ZCS_THERMAL,
    ZONE_CONNECTION_FULL: pb.ZCS_FULL,
    ZONE_CONNECTION_THT_THERMAL: pb.ZCS_PTH_THERMAL,
}


class ZONE(_Connected):
    _message, _class, _type = pb.Zone, "ZONE", PCB_ZONE_T

    def _new(self) -> Any:
        p = pb.Zone(type=pb.ZT_COPPER, locked=base.LS_UNLOCKED, layers=[to_api(F_Cu)])
        c = p.copper_settings
        c.connection.zone_connection = pb.ZCS_THERMAL
        c.connection.thermal_spokes.width.value_nm = 500000
        c.connection.thermal_spokes.gap.value_nm = 500000
        c.clearance.value_nm, c.min_thickness.value_nm = 500000, 250000
        c.island_mode, c.fill_mode = pb.IRM_ALWAYS, pb.ZFM_SOLID
        p.border.style, p.border.pitch.value_nm = pb.ZBS_DIAGONAL_EDGE, 500000
        return p

    def _net_message(self) -> Any:
        return self._p.copper_settings.net

    def Outline(self) -> SHAPE_POLY_SET:
        def changed() -> None:
            poly_to_api(poly, self._p.outline)
            self._p.filled = False
            del self._p.filled_polygons[:]
            self._touch()

        poly = poly_from_api(self._p.outline, changed)
        return poly

    def SetOutline(self, poly: SHAPE_POLY_SET) -> None:
        poly_to_api(poly, self._p.outline)
        self._touch()

    def GetNumCorners(self) -> int:
        return self.Outline().TotalVertices()

    def GetLayerSet(self) -> LSET:
        return LSET(from_api(x) for x in self._p.layers)

    def SetLayerSet(self, layers: Any) -> None:
        del self._p.layers[:]
        self._p.layers.extend(to_api(x) for x in LSET(layers))
        self._touch()

    def SetLayer(self, layer: int) -> None:
        self.SetLayerSet([layer])

    def GetLayer(self) -> int:
        return (self.GetLayerSet().CuStack() or self.GetLayerSet().Seq() or [-1])[0]

    def GetFirstLayer(self) -> int:
        return self.GetLayer()

    def GetPosition(self) -> VECTOR2I:
        polygons = self.Outline().polygons
        return polygons[0][0][0] if polygons and polygons[0][0] else VECTOR2I()

    def GetCenter(self) -> VECTOR2I:
        return self.GetBoundingBox().GetCenter()

    def GetZoneName(self) -> str:
        return self._p.name

    def SetZoneName(self, name: Any) -> None:
        self._p.name = str(name)
        self._touch()

    def GetAssignedPriority(self) -> int:
        return self._p.priority

    GetPriority = GetAssignedPriority

    def SetAssignedPriority(self, priority: int) -> None:
        self._p.priority = int(priority)
        self._touch()

    def GetMinThickness(self) -> int:
        return self._p.copper_settings.min_thickness.value_nm or 250000

    def SetMinThickness(self, width: Any) -> None:
        self._p.copper_settings.min_thickness.value_nm = int(width)
        self._touch()

    def GetLocalClearance(self) -> Optional[int]:
        return self._local_clearance()

    def _local_clearance(self) -> Optional[int]:
        c = self._p.copper_settings
        return c.clearance.value_nm if c.HasField("clearance") else None

    def SetLocalClearance(self, clearance: Any) -> None:
        self._p.copper_settings.clearance.value_nm = int(clearance or 0)
        self._touch()

    def GetPadConnection(self) -> int:
        c = self._p.copper_settings.connection.zone_connection
        return _key(_CONNECTIONS, c, ZONE_CONNECTION_THERMAL)

    def SetPadConnection(self, mode: int) -> None:
        self._p.copper_settings.connection.zone_connection = _CONNECTIONS[int(mode)]
        self._touch()

    def GetFillMode(self) -> int:
        hatched = self._p.copper_settings.fill_mode == pb.ZFM_HATCHED
        return ZONE_FILL_MODE_HATCH_PATTERN if hatched else ZONE_FILL_MODE_POLYGONS

    def SetFillMode(self, mode: int) -> None:
        hatch = int(mode) == ZONE_FILL_MODE_HATCH_PATTERN
        c = self._p.copper_settings
        c.fill_mode = pb.ZFM_HATCHED if hatch else pb.ZFM_SOLID
        if hatch and not c.hatch_settings.thickness.value_nm:
            # KiCad's own defaults: 1 mm lines with 1.5 mm gaps.
            c.hatch_settings.thickness.value_nm = max(1_000_000, self.GetMinThickness())
            c.hatch_settings.gap.value_nm = 1_500_000
        self._touch()

    # rule areas
    def GetIsRuleArea(self) -> bool:
        return self._p.type == pb.ZT_RULE_AREA

    IsRuleArea = GetIsRuleArea

    def SetIsRuleArea(self, on: bool) -> None:
        self._p.type = pb.ZT_RULE_AREA if on else pb.ZT_COPPER
        self._touch()

    def IsTeardropArea(self) -> bool:
        return self._p.type == pb.ZT_TEARDROP

    # fill
    def IsFilled(self) -> bool:
        return self._p.filled

    def SetIsFilled(self, on: bool) -> None:
        self._p.filled = bool(on)
        self._touch()

    def GetFilledPolysList(self, layer: int) -> SHAPE_POLY_SET:
        for one in self._p.filled_polygons:
            if from_api(one.layer) == layer:
                return poly_from_api(one.shapes)
        return SHAPE_POLY_SET()

    def HasFilledPolysForLayer(self, layer: int) -> bool:
        return any(from_api(x.layer) == layer for x in self._p.filled_polygons)

    def HitTestFilledArea(self, layer: int, p: Any, accuracy: int = 0) -> bool:
        if self.GetIsRuleArea():  # no fill; like pcbnew, its inside counts as filled
            return self.Outline().Contains(p, -1, int(accuracy))
        cache = self.__dict__.setdefault("_fills", {})
        if layer not in cache:
            poly = self.GetFilledPolysList(layer)
            cache[layer] = [(BOX2I.of(q[0]), SHAPE_POLY_SET([q])) for q in poly.polygons if q[0]]
        for box, poly in cache[layer]:
            near = box.copy().Inflate(int(accuracy))
            if near.Contains(p) and poly.Contains(p, -1, int(accuracy)):
                return True
        return False

    def _touch(self) -> None:
        self.__dict__.pop("_fills", None)
        super()._touch()

    def GetFilledArea(self) -> float:
        return sum(poly_from_api(x.shapes).Area() for x in self._p.filled_polygons)

    CalculateFilledArea = GetFilledArea

    def GetOutlineArea(self) -> float:
        return self.Outline().Area()

    def _polygons(self, layer: int, grow: int, error: float) -> List[List[Point]]:
        poly = self.GetFilledPolysList(layer)
        return [[(v.x, v.y) for v in p[0]] for p in poly.polygons]

    def _measure(self) -> BOX2I:
        return self.Outline().BBox()


def _keepout(field: str) -> Tuple[Any, Any]:
    def get(self: Any) -> bool:
        return self.GetIsRuleArea() and getattr(self._p.rule_area_settings, field)

    def set_(self: Any, on: bool) -> None:
        setattr(self._p.rule_area_settings, field, bool(on))
        self._touch()

    return get, set_


for _name, _field in (
    ("Tracks", "keepout_tracks"),
    ("Vias", "keepout_vias"),
    ("Pads", "keepout_pads"),
    ("Footprints", "keepout_footprints"),
    ("ZoneFills", "keepout_copper"),
    ("CopperPour", "keepout_copper"),
):
    _get, _set = _keepout(_field)
    setattr(ZONE, f"GetDoNotAllow{_name}", _get)
    setattr(ZONE, f"SetDoNotAllow{_name}", _set)


# --- groups ----------------------------------------------------------------------------


class PCB_GROUP(BOARD_ITEM):
    _message, _class, _type = pb.Group, "PCB_GROUP", PCB_GROUP_T

    def IsLocked(self) -> bool:
        return getattr(self._p, "locked", 0) == base.LS_LOCKED

    def GetName(self) -> str:
        return self._p.name

    def SetName(self, name: Any) -> None:
        self._p.name = str(name)
        self._touch()

    def AsEdaItem(self) -> "PCB_GROUP":
        return self

    def AddItem(self, item: Any) -> bool:
        if item._p.id.value not in self._ids():
            self._p.items.add().value = item._p.id.value
            self._touch()
        return True

    def RemoveItem(self, item: Any) -> None:
        keep = [x for x in self._ids() if x != item._p.id.value]
        del self._p.items[:]
        for one in keep:
            self._p.items.add().value = one
        self._touch()

    def _ids(self) -> List[str]:
        return [x.value for x in self._p.items]

    def GetItems(self) -> List[Any]:
        board, wanted = self.GetBoard(), set(self._ids())
        return [x for x in board._all_items() if x._p.id.value in wanted] if board else []

    def GetLayer(self) -> int:
        return -1

    def GetPosition(self) -> VECTOR2I:
        return self.GetBoundingBox().GetCenter()

    def _measure(self) -> BOX2I:
        boxes = [x.GetBoundingBox() for x in self.GetItems()]
        return BOX2I.of([p for b in boxes for p in (b.GetPosition(), b.GetEnd())])


# --- footprints ------------------------------------------------------------------------

_FIELDS = (
    ("Reference", "reference_field"),
    ("Value", "value_field"),
    ("Datasheet", "datasheet_field"),
    ("Description", "description_field"),
)
_ATTRIBUTE_BITS = (
    (FP_EXCLUDE_FROM_POS_FILES, "exclude_from_position_files"),
    (FP_EXCLUDE_FROM_BOM, "exclude_from_bill_of_materials"),
    (FP_BOARD_ONLY, "not_in_schematic"),
    (FP_DNP, "do_not_populate"),
    # No pcbnew value in use; they only keep these two when attributes are copied over.
    (1 << 20, "exempt_from_courtyard_requirement"),
    (1 << 21, "allow_soldermask_bridges"),
)


class FOOTPRINT(BOARD_ITEM):
    _message, _class, _type = pb.FootprintInstance, "FOOTPRINT", PCB_FOOTPRINT_T

    def _new(self) -> Any:
        p = pb.FootprintInstance(layer=to_api(F_Cu), locked=base.LS_UNLOCKED)
        p.position.SetInParent()
        p.orientation.SetInParent()
        p.attributes.mounting_style = pb.FMS_UNSPECIFIED
        for i, (name, key) in enumerate(_FIELDS):
            field = getattr(p, key)
            field.id.id, field.name = i, name
            field.text.CopyFrom(new_text(5 if not i else F_Fab, 1_000_000, 150_000))
            field.visible = i < 2
        return p

    # contents, unpacked on first use and packed again when sent
    def _children(self) -> List[Any]:
        kids = self.__dict__.get("_kids")
        if kids is None:
            kids = self._kids = [unpack(x, self) for x in self._p.definition.items]
            if self._zones_are_local():
                for kid in kids:
                    if isinstance(kid, ZONE):
                        self._zone_frame(kid._p, out=True)
        return kids

    def _zones_are_local(self) -> bool:
        """KiCad 11 gives the zones of a footprint in the footprint's own frame, and
        everything else in it, and every zone in KiCad 10, where it is on the board."""
        board = self.GetBoard()
        return board is not None and board._major >= 11

    def _zone_frame(self, zone: Any, out: bool) -> None:
        deg, (x, y) = self._p.orientation.value_degrees, _pt(self._p.position)
        if out:
            _turn(zone, deg, (0, 0))
            _shift(zone, x, y)
        else:
            _shift(zone, -x, -y)
            _turn(zone, -deg, (0, 0))

    def _packed(self) -> Any:
        kids = self.__dict__.get("_kids")
        if kids is not None:
            del self._p.definition.items[:]
            for kid in kids:
                message = kid._f if isinstance(kid, PCB_FIELD) else kid._p
                if isinstance(kid, ZONE) and self._zones_are_local():
                    message = pb.Zone()
                    message.CopyFrom(kid._p)
                    self._zone_frame(message, out=False)
                packed = self._p.definition.items.add()
                if isinstance(kid, _Unknown):
                    packed.CopyFrom(message)
                else:
                    packed.Pack(message)
        return self._p

    def _can_move(self) -> None:
        """Contents that cannot be read cannot be moved along, so refuse."""
        for kid in self._children():
            if isinstance(kid, _Unknown):
                name = kid._p.TypeName().rsplit(".", 1)[-1]
                raise ValueError(
                    f"{self.GetReference()} holds a {name}, which the installed kicad-python "
                    "cannot move; update it (pip install -U kicad-python)"
                )

    def _changed(self, _child: Any) -> None:
        self.__dict__.pop("_yards", None)
        self._touch()

    def _adopt(self, proto: Any) -> None:
        """Take the state KiCad sent back; objects for the contents are made anew."""
        self._p = proto
        self.__dict__.pop("_kids", None)
        self.__dict__.pop("_yards", None)
        self._box = None

    def Pads(self) -> List[PAD]:
        return [x for x in self._children() if isinstance(x, PAD)]

    def Zones(self) -> List[ZONE]:
        return [x for x in self._children() if isinstance(x, ZONE)]

    def GraphicalItems(self) -> List[Any]:
        skip = (PAD, ZONE, PCB_FIELD, PCB_GROUP, _Model)
        return [x for x in self._children() if not isinstance(x, skip)]

    def GetPadCount(self, *_: Any) -> int:
        return len(self.Pads())

    def FindPadByNumber(self, number: Any, *_: Any) -> Optional[PAD]:
        return next((p for p in self.Pads() if p.GetNumber() == str(number)), None)

    def Add(self, item: Any, *_: Any) -> None:
        item._owner = self
        self._children().append(item)
        self._touch()

    def Delete(self, item: Any) -> None:
        self._children().remove(item)
        item._owner = None
        self._touch()

    Remove = DeleteNative = RemoveNative = Delete

    # fields
    def GetFields(self) -> List[PCB_FIELD]:
        main = self.__dict__.get("_main")
        if main is None or main[0] is not self._p:
            fields = [PCB_FIELD(self, getattr(self._p, key)) for _n, key in _FIELDS]
            main = self._main = (self._p, fields)
        return main[1] + [x for x in self._children() if isinstance(x, PCB_FIELD)]

    def GetFieldByName(self, name: str) -> Optional[PCB_FIELD]:
        return next((f for f in self.GetFields() if f.GetName() == name), None)

    GetField = GetFieldByName

    def HasField(self, name: str) -> bool:
        return self.GetFieldByName(name) is not None

    HasFieldByName = HasField

    def GetFieldText(self, name: str) -> str:
        field = self.GetFieldByName(name)
        if field is None:
            raise KeyError(name)
        return field.GetText()

    def GetFieldsText(self) -> Dict[str, str]:
        return {f.GetName(): f.GetText() for f in self.GetFields()}

    def SetField(self, name: str, text: Any) -> None:
        field = self.GetFieldByName(name)
        if field is None:
            proto = pb.Field(name=str(name), visible=False)
            proto.text.CopyFrom(new_text(B_Fab if self.IsFlipped() else F_Fab, 1000000, 150000))
            proto.text.text.position.CopyFrom(self._p.position)
            proto.text.text.attributes.mirrored = self.IsFlipped()
            field = PCB_FIELD(self, proto)
            self._children().append(field)
        field.SetText(text)

    def Reference(self) -> PCB_FIELD:
        return self.GetFields()[0]

    def Value(self) -> PCB_FIELD:
        return self.GetFields()[1]

    def GetReference(self) -> str:
        return self._p.reference_field.text.text.text

    def SetReference(self, text: Any) -> None:
        self.Reference().SetText(text)

    def GetValue(self) -> str:
        return self._p.value_field.text.text.text

    def SetValue(self, text: Any) -> None:
        self.Value().SetText(text)

    # identity
    def GetFPID(self) -> LIB_ID:
        i = self._p.definition.id
        return LIB_ID(i.library_nickname, i.entry_name)

    def GetFPIDAsString(self) -> str:
        return self.GetFPID().GetUniStringLibId()

    def SetFPID(self, fpid: LIB_ID) -> None:
        i = self._p.definition.id
        i.library_nickname, i.entry_name = str(fpid.GetLibNickname()), str(fpid.GetLibItemName())
        self._touch()

    def GetLibDescription(self) -> str:
        return self._p.definition.attributes.description

    def GetPath(self) -> KIID_PATH:
        return KIID_PATH("/".join(x.value for x in self._p.symbol_path.path))

    def SetPath(self, path: Any) -> None:
        del self._p.symbol_path.path[:]
        for part in KIID_PATH(path).parts:
            self._p.symbol_path.path.add().value = part
        self._touch()

    def GetSheetname(self) -> str:
        return getattr(self._p, "symbol_sheet_name", "")

    def SetSheetname(self, name: Any) -> None:
        if "symbol_sheet_name" in self._p.DESCRIPTOR.fields_by_name:
            self._p.symbol_sheet_name = str(name)
            self._touch()

    def GetSheetfile(self) -> str:
        return getattr(self._p, "symbol_sheet_filename", "")

    def SetSheetfile(self, name: Any) -> None:
        if "symbol_sheet_filename" in self._p.DESCRIPTOR.fields_by_name:
            self._p.symbol_sheet_filename = str(name)
            self._touch()

    # attributes
    def GetAttributes(self) -> int:
        a = self._p.attributes
        bits = {pb.FMS_THROUGH_HOLE: FP_THROUGH_HOLE, pb.FMS_SMD: FP_SMD}.get(a.mounting_style, 0)
        for bit, name in _ATTRIBUTE_BITS:
            bits |= bit if getattr(a, name, False) else 0
        return bits

    def SetAttributes(self, bits: int) -> None:
        a, bits = self._p.attributes, int(bits)
        a.mounting_style = (
            pb.FMS_THROUGH_HOLE
            if bits & FP_THROUGH_HOLE
            else pb.FMS_SMD if bits & FP_SMD else pb.FMS_UNSPECIFIED
        )
        for bit, name in _ATTRIBUTE_BITS:
            if name in a.DESCRIPTOR.fields_by_name:
                setattr(a, name, bool(bits & bit))
        self._touch()

    def _bit(self, bit: int, on: Any = None) -> bool:
        bits = self.GetAttributes()
        if on is not None:
            self.SetAttributes(bits | bit if on else bits & ~bit)
        return bool(bits & bit)

    def IsExcludedFromBOM(self) -> bool:
        return self._bit(FP_EXCLUDE_FROM_BOM)

    def SetExcludedFromBOM(self, on: bool = True) -> None:
        self._bit(FP_EXCLUDE_FROM_BOM, on)

    def IsExcludedFromPosFiles(self) -> bool:
        return self._bit(FP_EXCLUDE_FROM_POS_FILES)

    def SetExcludedFromPosFiles(self, on: bool = True) -> None:
        self._bit(FP_EXCLUDE_FROM_POS_FILES, on)

    def IsBoardOnly(self) -> bool:
        return self._bit(FP_BOARD_ONLY)

    def SetBoardOnly(self, on: bool = True) -> None:
        self._bit(FP_BOARD_ONLY, on)

    def IsDNP(self, *_: Any) -> bool:
        return self._bit(FP_DNP)

    def SetDNP(self, on: bool = True) -> None:
        self._bit(FP_DNP, on)

    def _local_clearance(self) -> Optional[int]:
        o = self._p.overrides
        return o.copper_clearance.value_nm if o.HasField("copper_clearance") else None

    def SetLocalClearance(self, clearance: Any) -> None:
        self._p.overrides.copper_clearance.value_nm = int(clearance or 0)
        self._touch()

    # place
    def GetPosition(self) -> VECTOR2I:
        return vec(self._p.position)

    def _parts(self) -> Iterable[Any]:
        """The messages that move with the footprint."""
        self._can_move()
        yield from (getattr(self._p, key) for _n, key in _FIELDS)
        for kid in self._children():
            yield kid._f if isinstance(kid, PCB_FIELD) else kid._p

    def Move(self, by: Any) -> None:
        dx, dy = int(by.x), int(by.y)
        if not dx and not dy:
            return
        box, yards = self._box, self.__dict__.get("_yards")
        for part in self._parts():
            _shift(part, dx, dy)
        put(self._p.position, self.GetPosition() + VECTOR2I(dx, dy))
        for kid in self._children():
            kid._box = None
        self._touch()
        if box is not None:
            self._box = box.copy()
            self._box.Move(VECTOR2I(dx, dy))
        if yards is not None:
            for poly in yards.values():
                poly.Move(VECTOR2I(dx, dy))
            self._yards = yards

    def GetOrientation(self) -> EDA_ANGLE:
        return EDA_ANGLE(self._p.orientation.value_degrees)

    def GetOrientationDegrees(self) -> float:
        return self._p.orientation.value_degrees

    def SetOrientation(self, angle: Any) -> None:
        new = normalize180(degrees_of(angle))
        delta = normalize180(new - self._p.orientation.value_degrees)
        if delta:
            about = _pt(self._p.position)
            for part in self._parts():
                _turn(part, delta, about)
            self._p.orientation.value_degrees = new
            for kid in self._children():
                kid._box = None
            self.__dict__.pop("_yards", None)
            self._touch()

    SetOrientationDegrees = SetOrientation

    def Rotate(self, center: Any, angle: Any) -> None:
        deg, at = degrees_of(angle), self.GetPosition()
        x, y = rotate(at.x - center.x, at.y - center.y, deg)
        self.SetOrientation(self._p.orientation.value_degrees + deg)
        self.SetPosition(VECTOR2I(round(x + center.x), round(y + center.y)))

    def IsFlipped(self) -> bool:
        return self.GetLayer() == B_Cu

    def GetSide(self) -> int:
        return self.GetLayer()

    # shape
    def GetCourtyard(self, layer: int) -> SHAPE_POLY_SET:
        yards = self.__dict__.setdefault("_yards", {})
        if layer not in yards:
            paths = [
                path
                for item in self.GraphicalItems()
                if isinstance(item, PCB_SHAPE) and item.GetLayer() == layer
                for path in graphic_paths(item._p.shape)
                if path[0] != path[-1] or len(path) > 2
            ]
            yards[layer] = outline_polygons(paths)
        return yards[layer]

    def BuildCourtyardCaches(self, *_: Any) -> None:
        pass

    def GetFootprintRect(self) -> BOX2I:
        return self.GetBoundingBox(False)

    def GetBoundingBox(self, *args: Any) -> BOX2I:
        if args and args[0] is False:  # without text
            boxes = [x.GetBoundingBox() for x in self.Pads() + self.Zones()]
            boxes += [x.GetBoundingBox() for x in self.GraphicalItems() if _is_shape(x)]
            points = [p for b in boxes for p in (b.GetPosition(), b.GetEnd())]
            return BOX2I.of(points or [self.GetPosition()])
        return super().GetBoundingBox()

    def HitTest(self, p: Any, accuracy: int = 0) -> bool:
        return self.GetBoundingBox(False).Inflate(int(accuracy)).Contains(p)

    def Duplicate(self, *_: Any) -> "FOOTPRINT":
        self._packed()
        copy = super().Duplicate()
        for kid in copy._children():
            fresh_ids(kid._p)
        for _name_, key in _FIELDS:
            fresh_ids(getattr(copy._p, key).text)
        return copy


class _Model:
    """A footprint's 3D model: it has no place on the board, so it is only carried along."""

    _box = None

    def __init__(self, owner: Any, proto: Any) -> None:
        self._owner, self._p = owner, proto


class _Unknown(_Model):
    """An item newer than the installed kicad-python, kept as KiCad sent it."""


def _is_shape(item: Any) -> bool:
    return isinstance(item, PCB_SHAPE)


def Cast_to_FOOTPRINT(item: Any) -> FOOTPRINT:
    return item


# --- from the wire ---------------------------------------------------------------------

_CLASSES = {
    c._message.DESCRIPTOR.full_name: c
    for c in (PCB_TRACK, PCB_ARC, PCB_VIA, PAD, PCB_SHAPE, PCB_TEXT, ZONE, PCB_GROUP, FOOTPRINT)
}


def unpack(any_message: Any, owner: Any) -> Any:
    """The object for one item of a reply."""
    name = any_message.TypeName()
    if name == pb.Field.DESCRIPTOR.full_name:
        field = pb.Field()
        any_message.Unpack(field)
        return PCB_FIELD(owner, field)
    cls = _CLASSES.get(name)
    message = getattr(pb, name.rsplit(".", 1)[-1], None) if cls is None else cls._message
    if message is None:
        return _Unknown(owner, any_message)
    proto = message()
    any_message.Unpack(proto)
    if message is pb.Footprint3DModel:
        return _Model(owner, proto)
    return cls(owner, proto) if cls is not None else OTHER_ITEM(owner, proto)
