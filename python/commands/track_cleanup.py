"""Replace short track segments and square corners with longer runs and 45s.

The geometry lives in ``utils.track_simplify``. This module reads the pcbnew
board into it and writes the answer back.
"""

import logging
import math
from typing import Any, Dict, List, Optional, Sequence, Tuple

import pcbnew
from commands.analysis_geom import (
    NM_PER_MM,
    as_int,
    bbox_mm,
    canonical_layer_name,
    is_via,
    iter_board_items,
    no_board,
)
from utils.board_items import delete_board_item
from utils.layout_rules import net_matches
from utils.project_rules import ProjectRules
from utils.track_simplify import Item, Pt, Seg, Simplifier, dist, in_poly

logger = logging.getLogger("kicad_interface")

# Pad curves become polygons this exact, in nm. The polygon runs inside the true
# edge, because pcbnew gives Python no way to ask for the outside, so the same
# amount is added around it.
CURVE_ERROR = 1000

# Report at most this many leftovers; the counts are always complete.
MAX_LISTED = 20


def _mm(value: Any) -> float:
    return round(float(value) / NM_PER_MM, 6)


def _pt(position: Any) -> Pt:
    return (_mm(position.x), _mm(position.y))


def _vec(p: Pt) -> Any:
    return pcbnew.VECTOR2I(int(round(p[0] * NM_PER_MM)), int(round(p[1] * NM_PER_MM)))


def _uuid(item: Any) -> str:
    return str(item.m_Uuid.AsString())


def _via_width(via: Any, layer: int) -> int:
    """Via diameter on a layer. KiCad 9 and later want the layer named."""
    try:
        return int(via.GetWidth(layer))
    except TypeError:
        return int(via.GetWidth())


def _outlines(poly: Any) -> List[Tuple[Pt, ...]]:
    out = []
    for i in range(poly.OutlineCount()):
        line = poly.Outline(i)
        pts = tuple(_pt(line.CPoint(k)) for k in range(line.PointCount()))
        if len(pts) >= 3:
            out.append(pts)
    return out


def _pad_polygons(pad: Any, layer: int) -> List[Tuple[Pt, ...]]:
    poly = pcbnew.SHAPE_POLY_SET()
    pad.TransformShapeToPolygon(poly, layer, 0, CURVE_ERROR)
    return _outlines(poly)


def pad_center(where: Pt, pts: Sequence[Pt]) -> Optional[Pt]:
    """Where tracks should end on a pad: its position, or the middle of its
    copper when the position is not on this piece of it."""
    if in_poly(where, pts):
        return where
    xs, ys = [p[0] for p in pts], [p[1] for p in pts]
    middle = (round((min(xs) + max(xs)) / 2, 6), round((min(ys) + max(ys)) / 2, 6))
    return middle if in_poly(middle, pts) else None


def _bbox(item: Any) -> Tuple[Pt, ...]:
    box = item.GetBoundingBox()
    x0, y0 = _mm(box.GetLeft()), _mm(box.GetTop())
    x1, y1 = _mm(box.GetRight()), _mm(box.GetBottom())
    return ((x0, y0), (x1, y0), (x1, y1), (x0, y1))


def _arc_chords(arc: Any) -> List[Tuple[Pt, Pt]]:
    """A copper arc as short straight pieces, each within 2 um of the curve."""
    a, m, b = _pt(arc.GetStart()), _pt(arc.GetMid()), _pt(arc.GetEnd())
    d = 2 * (a[0] * (m[1] - b[1]) + m[0] * (b[1] - a[1]) + b[0] * (a[1] - m[1]))
    if abs(d) < 1e-9:
        return [(a, m), (m, b)]
    sq = [p[0] ** 2 + p[1] ** 2 for p in (a, m, b)]
    cx = (sq[0] * (m[1] - b[1]) + sq[1] * (b[1] - a[1]) + sq[2] * (a[1] - m[1])) / d
    cy = (sq[0] * (b[0] - m[0]) + sq[1] * (a[0] - b[0]) + sq[2] * (m[0] - a[0])) / d
    r = dist(a, (cx, cy))
    t0 = math.atan2(a[1] - cy, a[0] - cx)
    sweep = (math.atan2(b[1] - cy, b[0] - cx) - t0) % (2 * math.pi)
    if (math.atan2(m[1] - cy, m[0] - cx) - t0) % (2 * math.pi) > sweep:
        sweep -= 2 * math.pi
    steps = max(2, math.ceil(abs(sweep) / (2 * math.acos(max(0.0, 1 - 0.002 / max(r, 0.004))))))
    pts = [
        (cx + r * math.cos(t0 + sweep * i / steps), cy + r * math.sin(t0 + sweep * i / steps))
        for i in range(steps + 1)
    ]
    pts[0], pts[-1] = a, b
    return list(zip(pts, pts[1:]))


def _board_outline(board: Any) -> Any:
    """Board outline polygons. KiCad 10 added a required argument."""
    outline = pcbnew.SHAPE_POLY_SET()
    try:
        found = board.GetBoardPolygonOutlines(outline, False)
    except TypeError:
        found = board.GetBoardPolygonOutlines(outline)
    return outline if found else None


class TrackCleanupCommands:
    """Tidies routed tracks. Holds the board the interface last loaded."""

    def __init__(self, board: Any) -> None:
        self.board = board
        self._rules: Optional[Tuple[Any, ProjectRules]] = None

    def cleanup_short_tracks(self, params: Dict[str, Any]) -> Dict[str, Any]:
        """Merge short jogs and cut square corners without breaking a net.

        Args (all optional, millimetres): ``minLength`` (0.3), ``cutCorners``
        (true), ``padCenters`` (true: tracks end at pad centres),
        ``nets``, ``excludeNets``, ``boundingBox``, ``moveVias`` (true),
        ``maxViaShift`` (0.2), ``maxAngle`` (1.5 degrees), ``clearance``
        (raises the clearance read from the net classes), ``timeLimit``
        (60 s), ``dryRun`` (false).
        """
        if not self.board:
            return no_board()
        box = None
        if params.get("boundingBox") is not None:
            box, error = bbox_mm(params["boundingBox"])
            if error:
                return {"success": False, "message": error, "errorDetails": error}
        try:
            options: Dict[str, Any] = {
                "corners": bool(params.get("cutCorners", True)),
                "centers": bool(params.get("padCenters", True)),
                "min_length": float(params.get("minLength", 0.3)),
                "max_angle": float(params.get("maxAngle", 1.5)),
                "max_via_shift": (
                    float(params.get("maxViaShift", 0.2)) if params.get("moveVias", True) else 0.0
                ),
                "time_limit": float(params.get("timeLimit", 60.0)),
            }
            floor = float(params.get("clearance") or 0.0)
        except (TypeError, ValueError) as exc:
            return {
                "success": False,
                "message": "Options must be numbers",
                "errorDetails": str(exc),
            }
        if not 0 < options["min_length"] <= 2:
            return {
                "success": False,
                "message": "minLength must be between 0 and 2 mm",
                "errorDetails": "minLength is the shortest segment to leave in place",
            }
        try:
            return self._cleanup(params, options, floor, box)
        except Exception as exc:
            logger.exception("cleanup_short_tracks failed")
            return {
                "success": False,
                "message": "cleanup_short_tracks failed; the board was not saved",
                "errorDetails": str(exc),
            }

    # -- reading the board ---------------------------------------------

    def _clearance(self, item: Any, layer: int, floor: float) -> float:
        """The clearance an item asks for: its net class, and never below the board minimum.

        A board loaded without its project answers with KiCad's stock net
        class, so the class comes from the project file when there is one.
        """
        values = [floor]
        least = as_int(getattr(self.board.GetDesignSettings(), "m_MinClearance", None))
        if least is not None:
            values.append(_mm(least))
        read = []
        for ask in (
            lambda: item.GetOwnClearance(layer),
            lambda: item.GetEffectiveNetClass().GetClearance(),
        ):
            try:
                value = as_int(ask())
            except (AttributeError, TypeError):
                value = None
            read.append(None if value is None else _mm(value))
        own, stock = read
        rules = self._project_rules()
        try:
            stated = rules.clearance(str(item.GetNetname() or "")) if rules.found else None
        except AttributeError:
            stated = None
        if stated is not None:
            values += [stated, rules.min_clearance]
            if own is not None and (stock is None or abs(own - stock) > 1e-6):
                values.append(own)  # its own setting, not the net class
        else:
            values += [v for v in read if v is not None]
        return max(values)

    def _project_rules(self) -> ProjectRules:
        if self._rules is None or self._rules[0] is not self.board:
            self._rules = (self.board, ProjectRules(self.board))
        return self._rules[1]

    def around(self, near: Tuple[float, float, float, float]) -> Simplifier:
        """The copper in a rectangle (mm), ready to check a new track against."""
        segs, items, _objects, clear, _ids = self._read(0.0, near)
        for item in items:
            if item.net and item.kind == "pad":
                clear[item.net] = max(clear.get(item.net, 0.0), item.clearance)
        least = _mm(as_int(getattr(self.board.GetDesignSettings(), "m_MinClearance", 0)) or 0)
        return Simplifier(segs, items, lambda net: clear.get(net, least))

    def _read(
        self, floor: float, near: Optional[Tuple[float, float, float, float]] = None
    ) -> Tuple[List[Seg], List[Item], Dict[Any, Any], Dict[str, float], Dict[str, int]]:
        board = self.board
        settings = board.GetDesignSettings()
        names: Dict[int, str] = {}
        ids: Dict[str, int] = {}
        for layer in board.GetEnabledLayers().CuStack():
            names[layer] = canonical_layer_name(board, layer) or str(layer)
            ids[names[layer]] = layer
        everywhere = tuple(names.values())
        segs: List[Seg] = []
        items: List[Item] = []
        objects: Dict[Any, Any] = {}
        clear: Dict[str, float] = {}

        def far(item: Any) -> bool:
            if near is None:
                return False
            (x0, y0), _, (x1, y1), _ = _bbox(item)
            return x0 > near[2] or x1 < near[0] or y0 > near[3] or y1 < near[1]

        def add_graphic(item: Any) -> None:
            if far(item):
                return
            # Copper text and drawings: keep clear of the whole box around them.
            on = tuple(name for layer, name in names.items() if item.IsOnLayer(layer))
            if on:
                gap = max(floor, _mm(settings.m_MinClearance))
                items.append(Item(None, on, _bbox(item), 0.0, gap, "copper"))

        pads: List[Item] = []
        for footprint in iter_board_items(board, "GetFootprints"):
            for pad in footprint.Pads():
                if far(pad):
                    continue
                where = _pt(pad.GetPosition())
                if pad.GetAttribute() == pcbnew.PAD_ATTRIB_NPTH:
                    size = pad.GetDrillSize()
                    gap = max(_mm(settings.m_HoleClearance), floor)
                    items.append(
                        Item(None, everywhere, (where,), _mm(max(size.x, size.y)) / 2, gap, "hole")
                    )
                net = pad.GetNetname() or None
                for layer, name in names.items():
                    if not pad.IsOnLayer(layer):
                        continue
                    gap = self._clearance(pad, layer, floor)
                    for pts in _pad_polygons(pad, layer):
                        center = pad_center(where, pts)
                        pads.append(Item(net, (name,), pts, _mm(CURVE_ERROR), gap, "pad", center))
            for drawing in footprint.GraphicalItems():
                add_graphic(drawing)
        items += pads

        for track in iter_board_items(board, "GetTracks"):
            if far(track):
                continue
            net = track.GetNetname()
            key = _uuid(track)
            objects[key] = track
            if is_via(track):
                on = [(layer, name) for layer, name in names.items() if track.IsOnLayer(layer)]
                radius = max(_mm(_via_width(track, layer)) for layer, _ in on) / 2
                gap = self._clearance(track, on[0][0], floor)
                clear[net] = max(clear.get(net, 0.0), gap)
                at = _pt(track.GetPosition())
                in_pad = any(
                    pad.net == net and (in_poly(at, pad.pts) or dist(at, pad.center or at) < radius)
                    for pad in pads
                    if pad.net == net
                )
                items.append(
                    Item(
                        net,
                        tuple(name for _, name in on),
                        (at,),
                        radius,
                        gap,
                        "via",
                        id=key,
                        movable=not track.IsLocked() and not in_pad,
                    )
                )
                continue
            layer = track.GetLayer()
            gap = self._clearance(track, layer, floor)
            clear[net] = max(clear.get(net, 0.0), gap)
            if track.GetClass() == "PCB_ARC":
                half = _mm(track.GetWidth()) / 2
                for chord in _arc_chords(track):
                    items.append(Item(net, (names[layer],), chord, half, gap, "copper"))
                continue
            segs.append(
                Seg(
                    key,
                    net,
                    names[layer],
                    _pt(track.GetStart()),
                    _pt(track.GetEnd()),
                    _mm(track.GetWidth()),
                    bool(track.IsLocked()),
                )
            )

        for drawing in iter_board_items(board, "GetDrawings"):
            add_graphic(drawing)
        zones = list(iter_board_items(board, "Zones"))
        for footprint in iter_board_items(board, "GetFootprints"):
            zones += list(footprint.Zones())
        for zone in zones:
            if not zone.GetIsRuleArea() or not zone.GetDoNotAllowTracks():
                continue
            on_names = tuple(name for layer, name in names.items() if zone.IsOnLayer(layer))
            for pts in _outlines(zone.Outline()):
                items.append(Item(None, on_names, pts, 0.0, 0.0, "keepout"))
        outline = _board_outline(board)
        if outline is not None:
            edge = max(_mm(settings.m_CopperEdgeClearance), 0.0)
            rings = _outlines(outline)
            for i in range(outline.OutlineCount()):
                for k in range(outline.HoleCount(i)):
                    hole = outline.Hole(i, k)
                    rings.append(tuple(_pt(hole.CPoint(n)) for n in range(hole.PointCount())))
            for ring in rings:
                for i in range(len(ring)):
                    items.append(Item(None, everywhere, (ring[i - 1], ring[i]), 0.0, edge, "edge"))
        return segs, items, objects, clear, ids

    # -- the command ---------------------------------------------------

    def _cleanup(
        self,
        params: Dict[str, Any],
        options: Dict[str, Any],
        floor: float,
        box: Optional[Tuple[float, float, float, float]],
    ) -> Dict[str, Any]:
        segs, items, objects, clear, ids = self._read(floor)
        on_board = {s.net for s in segs}
        wanted = params.get("nets")
        unknown = [
            n for n in (wanted or []) + (params.get("excludeNets") or []) if n not in on_board
        ]
        if unknown:
            return {
                "success": False,
                "message": "Some nets have no tracks on this board",
                "errorDetails": "No tracks on: " + ", ".join(map(repr, unknown)),
            }
        nets = set(wanted or on_board) - set(params.get("excludeNets") or [])
        keep = params.get("keepNets") or []  # from the layout rules file
        nets = {n for n in nets if not any(net_matches(k, n) for k in keep)}
        if clear.get("") == 0.0:
            # a track without a net may have no net class to ask
            clear[""] = min([c for c in clear.values() if c > 0] or [0.0])
        lowest = min(clear.values(), default=0.0)
        if lowest <= 0:
            return {
                "success": False,
                "message": "Could not read a clearance for every net",
                "errorDetails": "Set the clearance in Board Setup, or pass clearance in millimetres",
            }

        work = Simplifier(
            segs, items, lambda net: clear.get(net, lowest), nets=nets, box=box, **options
        )
        result = work.run()
        dry_run = bool(params.get("dryRun", False))
        if not dry_run:
            self._write(result, objects, ids)

        left = [
            {
                "net": s.net,
                "layer": s.layer,
                "x": round(s.a[0], 3),
                "y": round(s.a[1], 3),
                "lengthMm": round(dist(s.a, s.b), 3),
            }
            for s in sorted(result["left"], key=lambda s: dist(s.a, s.b))
        ]
        square = [
            {"net": net, "layer": layer, "x": round(at[0], 3), "y": round(at[1], 3)}
            for net, layer, at in result["square"]
        ]
        summary = result["summary"]
        reply: Dict[str, Any] = {
            "success": True,
            "message": (
                f"{'Would leave' if dry_run else 'Left'} {summary['shortAfter']} of "
                f"{summary['shortBefore']} segments under {options['min_length']} mm and "
                f"{summary['squareCornersAfter']} of {summary['squareCornersBefore']} square "
                f"corners; {summary['segmentsBefore']} segments became "
                f"{summary['segmentsAfter']}"
            ),
            "summary": {**summary, "viasMoved": len(result["vias"])},
            "clearanceMm": {"min": lowest, "max": max(clear.values())},
            "movedVias": [
                {
                    "net": objects[key].GetNetname(),
                    "from": {"x": old[0], "y": old[1]},
                    "to": {"x": new[0], "y": new[1]},
                }
                for key, old, new in result["vias"][:MAX_LISTED]
            ],
            "stillShort": left[:MAX_LISTED],
            "stillSquare": square[:MAX_LISTED],
            "dryRun": dry_run,
        }
        notes = []
        if left:
            notes.append(
                "The rest sit between pads, vias, or junctions that leave no room for a longer segment."
            )
        if not dry_run and (result["nets"] or result["vias"]):
            notes.append("Copper zones are out of date: run refill_zones, then run_drc.")
        if result["timedOut"]:
            notes.append("Stopped at timeLimit; run it again to continue.")
        if result["restored"]:
            notes.append(
                "Left as they were to keep them connected: " + ", ".join(result["restored"])
            )
        missed = result.get("offCenter") or []
        if missed:
            reply["offCenterPads"] = [
                {"net": net, "layer": layer, "x": round(at[0], 3), "y": round(at[1], 3)}
                for net, layer, at in missed[:MAX_LISTED]
            ]
            notes.append("Some tracks have no room to reach the centre of a pad: offCenterPads.")
        if notes:
            reply["notes"] = notes
        return reply

    def _write(self, result: Dict[str, Any], objects: Dict[Any, Any], ids: Dict[str, int]) -> None:
        changed = False
        for net, change in result["nets"].items():
            template = None
            for seg in change["change"]:
                track = objects[seg.id]
                template = template or track
                track.SetStart(_vec(seg.a))
                track.SetEnd(_vec(seg.b))
                track.SetWidth(int(round(seg.width * NM_PER_MM)))
                changed = True
            for seg in change["add"]:
                track = pcbnew.PCB_TRACK(self.board)
                track.SetStart(_vec(seg.a))
                track.SetEnd(_vec(seg.b))
                track.SetWidth(int(round(seg.width * NM_PER_MM)))
                track.SetLayer(ids[seg.layer])
                track.SetNet(self.board.FindNet(net))
                self.board.Add(track)
                changed = True
            for key in change["remove"]:
                delete_board_item(self.board, objects.pop(key))
                changed = True
        for key, _old, new in result["vias"]:
            objects[key].SetPosition(_vec(new))
            changed = True
        if changed:
            self.board.BuildConnectivity()
            self.board.SetModified()
