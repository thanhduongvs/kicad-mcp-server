"""Give the parts on a board room, and watch the spacing of single moves.

The search lives in ``utils.place_spread``. This module reads the pcbnew board
into it and moves the footprints.
"""

import logging
import re
from typing import Any, Dict, List, Optional, Sequence, Set, Tuple

import pcbnew
from commands.routing import pad_is_drilled as _drilled
from commands.track_cleanup import _board_outline, _outlines
from utils.board_items import delete_board_item
from utils.layout_rules import net_matches
from utils.place_spread import Keepout, Part, Spreader, gap
from utils.placement_rules import default_grid, default_spacing

logger = logging.getLogger("kicad_interface")

# Two-pad parts that stay put unless they are named in ``refs``: connectors,
# switches, antennas, mounting and test hardware, microphones, speakers.
KEEP = re.compile(r"^(ANT|AE|J|P|CN|CON|X|SW|S|BT|BAT|H|MH|MK|MIC|LS|SP|FID|TP)\d", re.I)

Box = Tuple[float, float, float, float]


def _mm(value: Any) -> float:
    return round(float(value) / 1_000_000, 6)


def _flipped(fp: Any) -> bool:
    read = getattr(fp, "IsFlipped", None)
    return callable(read) and read() is True


def _pad_box(pad: Any) -> Box:
    box = pad.GetBoundingBox()
    return (_mm(box.GetLeft()), _mm(box.GetTop()), _mm(box.GetRight()), _mm(box.GetBottom()))


class PlacementSpreadCommands:
    """Mixin for ComponentCommands, which provides ``board`` and
    ``_footprint_courtyard_bbox``."""

    board: Any

    # -- reading the board ---------------------------------------------

    def _courtyard_sides(self, fp: Any) -> str:
        """Sides a footprint has a courtyard on, or its own side if it has none."""
        out = ""
        for side, layer in (("F", pcbnew.F_CrtYd), ("B", pcbnew.B_CrtYd)):
            try:
                if int(fp.GetCourtyard(layer).OutlineCount()) > 0:
                    out += side
            except (AttributeError, TypeError, ValueError):
                continue
        return out or ("B" if _flipped(fp) else "F")

    def _spread_part(self, fp: Any, movable: bool) -> Optional[Part]:
        """A footprint as the search sees it, in the frame it has now."""
        box = self._footprint_courtyard_bbox(fp, None)  # type: ignore[attr-defined]
        if box is None:
            return None
        at = fp.GetPosition()
        x, y = _mm(at.x), _mm(at.y)

        def local(b: Box) -> Box:
            return (b[0] - x, b[1] - y, b[2] - x, b[3] - y)

        pads, through = [], []
        for pad in fp.Pads():
            net = pad.GetNetname()
            where = pad.GetPosition()
            if net:
                pads.append((str(net), _mm(where.x) - x, _mm(where.y) - y))
            if _drilled(pad):
                through.append(local(_pad_box(pad)))
        if len(self._courtyard_sides(fp)) > 1:
            through.append(local(box))
        side = "B" if _flipped(fp) else "F"
        # angles are measured from the orientation the part has now
        return Part(fp.GetReference(), side, x, y, 0.0, local(box), pads, movable, through)

    def _thermal_areas(self, fp: Any) -> List[Keepout]:
        """The other side of a large IC's ground pad, where its vias come out."""
        pads = [p for p in fp.Pads()]
        if len(pads) < 8:
            return []
        boxes = [_pad_box(p) for p in pads]
        x0, y0 = min(b[0] for b in boxes), min(b[1] for b in boxes)
        x1, y1 = max(b[2] for b in boxes), max(b[3] for b in boxes)
        middle = [
            b
            for p, b in zip(pads, boxes)
            if not _drilled(p)
            and min(b[2] - b[0], b[3] - b[1]) >= 1.4
            and abs(b[0] + b[2] - x0 - x1) < 0.6 * (x1 - x0)
            and abs(b[1] + b[3] - y0 - y1) < 0.6 * (y1 - y0)
        ]
        if not middle:
            return []
        area = [
            (min(b[0] for b in middle), min(b[1] for b in middle)),
            (max(b[2] for b in middle), max(b[3] for b in middle)),
        ]
        return [Keepout("F" if _flipped(fp) else "B", area, 0.2)]

    def _placement_keepouts(self, footprints: Sequence[Any]) -> List[Keepout]:
        zones = [(z, "board") for z in self.board.Zones()]
        out: List[Keepout] = []
        for fp in footprints:
            zones += [(z, fp.GetReference()) for z in fp.Zones()]
        for zone, _owner in zones:
            if not zone.GetIsRuleArea():
                continue
            if not (zone.GetDoNotAllowTracks() or zone.GetDoNotAllowFootprints()):
                continue
            sides = "".join(
                s for s, layer in (("F", pcbnew.F_Cu), ("B", pcbnew.B_Cu)) if zone.IsOnLayer(layer)
            )
            out += [Keepout(sides, pts, 0.1) for pts in _outlines(zone.Outline()) if sides]
        return out

    def _spread_outline(self) -> Tuple[List[List[Tuple[float, float]]], List[Keepout]]:
        """Board outlines, and cut-outs inside them as areas to keep clear."""
        poly = _board_outline(self.board)
        if poly is None:
            return [], []
        holes = []
        for i in range(poly.OutlineCount()):
            for k in range(poly.HoleCount(i)):
                hole = poly.Hole(i, k)
                pts = [
                    (_mm(hole.CPoint(n).x), _mm(hole.CPoint(n).y)) for n in range(hole.PointCount())
                ]
                holes.append(Keepout("FB", pts, 0.5))
        return [list(o) for o in _outlines(poly)], holes

    @staticmethod
    def _spread_by_default(fp: Any, max_pads: int) -> bool:
        """Small surface-mount parts that are not a connector, switch, or the like."""
        pads = list(fp.Pads())
        return (
            0 < len(pads) <= max_pads
            and not any(_drilled(p) for p in pads)
            and not KEEP.match(str(fp.GetReference()))
        )

    # -- spacing of one part -------------------------------------------

    def _spacing_warnings(self, refs: Sequence[str]) -> List[Dict[str, Any]]:
        """Neighbours on the same side closer than the house spacing."""
        try:
            wanted = default_spacing()
            boxes = {}
            for fp in self.board.GetFootprints():
                box = self._footprint_courtyard_bbox(fp, None)  # type: ignore[attr-defined]
                if box is not None:
                    boxes[str(fp.GetReference())] = (box, self._courtyard_sides(fp))
            out, seen = [], set()
            for ref in refs:
                if ref not in boxes:
                    continue
                box, sides = boxes[ref]
                for other, (b, s) in boxes.items():
                    if other == ref or (other, ref) in seen or not set(s) & set(sides):
                        continue
                    seen.add((ref, other))
                    d = gap(box, b)
                    if d < wanted - 1e-6:
                        out.append({"a": ref, "b": other, "gapMm": round(d, 3)})
            return sorted(out, key=lambda o: o["gapMm"])[:10]
        except Exception as exc:
            logger.debug(f"Spacing check skipped: {exc}")
            return []

    def _with_placement_notes(
        self, reply: Dict[str, Any], refs: Sequence[str], asked: Optional[Dict[str, Any]] = None
    ) -> Dict[str, Any]:
        """Add what a caller should know: the position was rounded, a neighbour is close."""
        if asked:
            reply["snappedFrom"] = {"x": asked["x"], "y": asked["y"]}
        close = self._spacing_warnings(refs)
        if close:
            reply["closerThanSpacing"] = close
            reply["spacingMm"] = default_spacing()
        return reply

    # -- the command ---------------------------------------------------

    def spread_components(self, params: Dict[str, Any]) -> Dict[str, Any]:
        """Loosen a crowded placement without losing its arrangement.

        Args (all optional): ``refs`` (default: two-pad surface-mount parts
        that are not connectors, switches, antennas, ...), ``fixed``, ``side``
        ("F.Cu" or "B.Cu"), ``spacing`` (mm), ``grid`` (mm), ``edgeClearance``
        (0.5 mm), ``boundingBox``, ``rotate`` (true), ``maxMove`` (mm),
        ``effort`` (300 rounds), ``removeTracks`` (false), ``apply`` (false).
        """
        if not self.board:
            return {
                "success": False,
                "message": "No board is loaded",
                "errorDetails": "Load or create a board first",
            }
        try:
            spacing = float(params.get("spacing", default_spacing()))
            grid = float(params.get("grid", default_grid() or 0.1))
            edge = float(params.get("edgeClearance", 0.5))
            effort = int(params.get("effort", 300))
            reach = float(params.get("maxMove", 8.0))
            bounds = None
            if params.get("boundingBox"):
                b = params["boundingBox"]
                k = {"mil": 0.0254, "inch": 25.4}.get(b.get("unit", "mm"), 1.0)
                xs, ys = sorted((b["x1"] * k, b["x2"] * k)), sorted((b["y1"] * k, b["y2"] * k))
                bounds = (xs[0], ys[0], xs[1], ys[1])
        except (KeyError, TypeError, ValueError) as exc:
            return {
                "success": False,
                "message": "Invalid options",
                "errorDetails": f"{type(exc).__name__}: {exc}",
            }
        if not (0 < grid <= 2.54 and 0 < spacing <= 20):
            return {
                "success": False,
                "message": "grid must be above 0 to 2.54 mm, spacing above 0 to 20 mm",
                "errorDetails": f"grid={grid}, spacing={spacing}",
            }
        side = params.get("side")
        if side not in (None, "F.Cu", "B.Cu"):
            return {
                "success": False,
                "message": "Invalid side",
                "errorDetails": "side must be F.Cu or B.Cu",
            }
        try:
            return self._spread(
                params,
                side,
                dict(
                    spacing=spacing,
                    grid=grid,
                    edge=edge,
                    bounds=bounds,
                    rounds=max(0, effort),
                    reach=reach,
                    rotations=(0, 90, 180, 270) if params.get("rotate", True) else (0,),
                ),
            )
        except Exception as exc:
            logger.exception("spread_components failed")
            return {
                "success": False,
                "message": "spread_components failed; the board was not saved",
                "errorDetails": str(exc),
            }

    def _spread(
        self, params: Dict[str, Any], side: Optional[str], options: Dict[str, Any]
    ) -> Dict[str, Any]:
        footprints = list(self.board.GetFootprints())
        by_ref = {str(fp.GetReference()): fp for fp in footprints}
        wanted = params.get("refs")
        fixed = set(params.get("fixed") or [])
        unknown = sorted((set(wanted or []) | fixed) - set(by_ref))
        if unknown:
            return {
                "success": False,
                "message": "Component not found",
                "errorDetails": f"Could not find component(s): {', '.join(unknown)}",
            }
        fixed |= set(params.get("fixedByRules") or [])
        keep = params.get("keepNets") or []  # from the layout rules file
        routed = {str(t.GetNetname()) for t in self.board.GetTracks()} if keep else set()
        kept = {n for n in routed if any(net_matches(k, n) for k in keep)}
        movers: Set[str] = set()
        for ref, fp in by_ref.items():
            if ref in fixed or fp.IsLocked():
                continue
            if kept and any(str(p.GetNetname()) in kept for p in fp.Pads()):
                continue
            if side and _flipped(fp) != (side == "B.Cu"):
                continue
            if ref in wanted if wanted is not None else self._spread_by_default(fp, 2):
                movers.add(ref)
        if options["bounds"]:
            x0, y0, x1, y1 = options["bounds"]
            for ref in sorted(movers):
                at = by_ref[ref].GetPosition()
                if not (x0 <= _mm(at.x) <= x1 and y0 <= _mm(at.y) <= y1):
                    movers.discard(ref)
        if not movers:
            return {
                "success": False,
                "message": "No component to move",
                "errorDetails": "Every match is locked, fixed, or on the other side. Name "
                "connectors and ICs in refs: by default only two-pad parts move",
            }
        parts = [self._spread_part(fp, ref in movers) for ref, fp in by_ref.items()]
        outline, keepouts = self._spread_outline()
        keepouts += self._placement_keepouts([by_ref[r] for r in by_ref if r not in movers])
        for ref, fp in by_ref.items():
            if ref not in movers:
                keepouts += self._thermal_areas(fp)
        work = Spreader([p for p in parts if p], outline, keepouts, **options)
        result = work.run()

        moves = {}
        for ref, (x, y, turn) in result["poses"].items():
            fp = by_ref[ref]
            at = fp.GetPosition()
            if abs(_mm(at.x) - x) > 1e-6 or abs(_mm(at.y) - y) > 1e-6 or turn:
                moves[ref] = (x, y, turn)
        nets = {str(p.GetNetname()) for r in moves for p in by_ref[r].Pads()} - {""}
        tracks = [t for t in self.board.GetTracks() if t.GetNetname() in nets and not t.IsLocked()]
        apply = bool(params.get("apply", False))
        remove = bool(params.get("removeTracks", False))
        if apply and tracks and not remove:
            return {
                "success": False,
                "message": "The parts to move are already routed",
                "errorDetails": f"{len(tracks)} tracks and vias belong to their nets and would no "
                "longer reach them. Pass removeTracks=true to delete those and route again, or "
                "spread the parts before routing",
            }
        if apply:
            for track in tracks:
                delete_board_item(self.board, track)
            for ref, (x, y, turn) in moves.items():
                fp = by_ref[ref]
                fp.SetPosition(pcbnew.VECTOR2I(int(round(x * 1e6)), int(round(y * 1e6))))
                if turn:
                    fp.SetOrientationDegrees((fp.GetOrientationDegrees() + turn) % 360)
            self.board.BuildConnectivity()
            self.board.SetModified()

        before, after = result["before"], result["after"]
        reply: Dict[str, Any] = {
            "success": True,
            "message": (
                f"{'Moved' if apply else 'Would move'} {len(moves)} of {len(movers)} parts; "
                f"pairs closer than {options['spacing']} mm: {before['pairsUnderSpacing']} "
                f"before, {after['pairsUnderSpacing']} after"
            ),
            "applied": apply,
            "dryRun": not apply,
            "spacingMm": options["spacing"],
            "gridMm": options["grid"],
            "before": before,
            "after": after,
            "moves": {
                ref: {
                    "x": x,
                    "y": y,
                    "rotation": round(
                        (
                            by_ref[ref].GetOrientationDegrees()
                            if apply
                            else (by_ref[ref].GetOrientationDegrees() + turn) % 360
                        ),
                        3,
                    ),
                }
                for ref, (x, y, turn) in sorted(moves.items())
            },
            "stillClose": [{"a": a, "b": b, "gapMm": g} for a, b, g in result["tight"][:20]],
        }
        notes = []
        if result["tight"]:
            notes.append(
                "Some pairs found no more room: allow more parts to move with refs, or lower spacing."
            )
        if tracks and not apply:
            notes.append(
                f"{len(tracks)} tracks and vias join these parts; applying needs removeTracks=true."
            )
        if apply:
            notes.append("Next: route (autoroute), then refill_zones and run_drc.")
        if result["timedOut"]:
            notes.append("Stopped at the time limit; the result is valid but could be better.")
        if notes:
            reply["notes"] = notes
        return reply
