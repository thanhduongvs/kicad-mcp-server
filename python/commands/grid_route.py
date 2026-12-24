"""route_board: route a whole board with the built-in grid router.

This module turns the pcbnew board into a list of shapes, lets
``native/grid_router.c`` find the tracks, checks every one of them against the
board again, and adds them. Tracks that are already there are kept and built
upon, so critical nets can be routed and locked first.
"""

import logging
import math
import os
import re
import subprocess
import tempfile
import time
from collections import defaultdict
from typing import Any, Dict, Iterable, List, NamedTuple, Optional, Sequence, Tuple

from commands.analysis_geom import is_via, iter_board_items, no_board
from commands.track_cleanup import (
    CURVE_ERROR,
    _arc_chords,
    _bbox,
    _board_outline,
    _mm,
    _outlines,
    _pad_polygons,
    _pt,
    _vec,
    _via_width,
    pad_center,
)
from kicad_api import pcb
from utils.board_items import delete_board_item
from utils.layout_rules import net_matches
from utils.native_tool import native_tool
from utils.place_spread import is_ground
from utils.project_rules import ProjectRules
from utils.subprocess_flags import windows_no_console_flags
from utils.track_simplify import EPS, Item, Pt, Seg, Simplifier, _shape_gap, dist, in_poly

logger = logging.getLogger("kicad_interface")

# grids to try, and the cells over all layers up to which each one is used
GRIDS = ((0.05, 5e6), (0.1, 16e6))
CELL_BYTES = 60
PAD, VIA_PAD, TRACK, BLOCK, EDGE, HOLE, NO_VIA, NO_TRACK = range(8)


class Shape(NamedTuple):
    net: str  # "" for none
    layers: int  # bit mask over the copper layers
    r: float
    clearance: float
    kind: int
    drill: float
    pts: Tuple[Pt, ...]
    center: Optional[Pt] = None  # of a pad: where its tracks end


class Found(NamedTuple):
    """What the router answered, in mm."""

    tracks: List[Tuple[str, int, float, List[Pt]]]  # net, layer, width, points
    vias: List[Tuple[str, Pt]]
    open: Dict[str, int]
    log: str


def natural_width(rules: ProjectRules, net: str, widths: Dict[str, float], least: float) -> float:
    """Track width for a net: asked for, else its net class, never below the minimum."""
    asked = widths.get(net, widths.get(net.rsplit("/", 1)[-1]))
    if asked is None:
        asked = next((w for n, w in widths.items() if net_matches(n, net)), None)
    return max(asked or rules.value(net, "track_width") or 0.2, least)


def select_nets(
    wanted: Optional[Iterable[str]], nets: Iterable[str]
) -> Tuple[List[str], List[str]]:
    """Nets named in full, by their last part, or with ``*``; and names that match none."""
    nets = list(nets)
    if wanted is None:
        return nets, []
    out, unknown = [], []
    for name in wanted:
        hits = [n for n in nets if net_matches(name, n)]
        if not hits:
            unknown.append(name)
        out += [n for n in hits if n not in out]
    return out, unknown


class GridRouteCommands:
    """Routes with the built-in router. Holds the board the interface last loaded."""

    def __init__(self, board: Any) -> None:
        self.board = board

    # -- reading the board ---------------------------------------------

    def _layers(self) -> List[int]:
        return list(self.board.GetEnabledLayers().CuStack())

    def _shapes(self, rules: ProjectRules, via: float) -> List[Shape]:
        board = self.board
        layers = self._layers()
        every = (1 << len(layers)) - 1
        least = rules.min_clearance
        out: List[Shape] = []

        def gap_of(item: Any, layer: int, net: str) -> float:
            stated = rules.clearance(net)
            try:
                own = _mm(item.GetOwnClearance(layer))
                stock = _mm(item.GetEffectiveNetClass().GetClearance())
            except (AttributeError, TypeError, ValueError):
                return max(stated or 0.2, least)
            if stated is not None and abs(own - stock) < 1e-6:
                own = stated  # no clearance of its own: the project decides
            return max(own, least)

        def graphic(item: Any) -> None:
            mask = sum(1 << i for i, layer in enumerate(layers) if item.IsOnLayer(layer))
            if mask:
                out.append(Shape("", mask, 0.0, max(least, 0.1), BLOCK, 0.0, _bbox(item)))

        for footprint in iter_board_items(board, "GetFootprints"):
            for pad in footprint.Pads():
                where = _pt(pad.GetPosition())
                size = pad.GetDrillSize()
                drill = _mm(max(size.x, size.y))
                if pad.GetAttribute() == pcb.PAD_ATTRIB_NPTH:
                    # its pad counts as copper too when it is larger than the hole
                    wide = _mm(max(pad.GetSize().x, pad.GetSize().y, size.x, size.y)) / 2
                    gap = max(rules.hole_clearance, least, rules.clearance("") or 0.0)
                    out.append(Shape("", every, wide, gap, HOLE, drill, (where,)))
                    continue
                net = str(pad.GetNetname() or "")
                on = [i for i, layer in enumerate(layers) if pad.IsOnLayer(layer)]
                if not on:
                    continue
                if drill > 0:
                    on = list(range(len(layers)))
                gap = gap_of(pad, layers[on[0]], net)
                for pts in _pad_polygons(pad, layers[on[0]]):
                    w = max(p[0] for p in pts) - min(p[0] for p in pts)
                    h = max(p[1] for p in pts) - min(p[1] for p in pts)
                    roomy = drill == 0 and min(w, h) >= 2 * via
                    out.append(
                        Shape(
                            net,
                            sum(1 << i for i in on),
                            _mm(CURVE_ERROR),
                            gap,
                            VIA_PAD if roomy and net else PAD,
                            drill,
                            pts,
                            pad_center(where, pts),
                        )
                    )
            for drawing in footprint.GraphicalItems():
                graphic(drawing)
            for zone in footprint.Zones():
                out += self._rule_area(zone, layers)
        for track in iter_board_items(board, "GetTracks"):
            net = str(track.GetNetname() or "")
            if is_via(track):
                r = _mm(_via_width(track, layers[0])) / 2
                gap = gap_of(track, layers[0], net)
                at = _pt(track.GetPosition())
                out.append(Shape(net, every, r, gap, TRACK, _mm(track.GetDrillValue()), (at,)))
                continue
            layer = track.GetLayer()
            if layer not in layers:
                continue
            gap = gap_of(track, layer, net)
            half = _mm(track.GetWidth()) / 2
            lines = (
                _arc_chords(track)
                if track.GetClass() == "PCB_ARC"
                else [(_pt(track.GetStart()), _pt(track.GetEnd()))]
            )
            for line in lines:
                mask = 1 << layers.index(layer)
                out.append(Shape(net, mask, half, gap, TRACK, 0.0, tuple(line)))
        for drawing in iter_board_items(board, "GetDrawings"):
            graphic(drawing)
        for zone in iter_board_items(board, "Zones"):
            out += self._rule_area(zone, layers)
        for ring in self._rings():
            for a, b in zip(ring, ring[1:] + ring[:1]):
                out.append(Shape("", every, 0.0, rules.edge_clearance, EDGE, 0.0, (a, b)))
        return out

    @staticmethod
    def _rule_area(zone: Any, layers: Sequence[int]) -> List[Shape]:
        if not zone.GetIsRuleArea():
            return []
        tracks, vias = zone.GetDoNotAllowTracks(), zone.GetDoNotAllowVias()
        mask = sum(1 << i for i, layer in enumerate(layers) if zone.IsOnLayer(layer))
        if not mask or not (tracks or vias):
            return []
        kind = BLOCK if tracks and vias else NO_TRACK if tracks else NO_VIA
        return [Shape("", mask, 0.0, 0.0, kind, 0.0, pts) for pts in _outlines(zone.Outline())]

    def _rings(self) -> List[List[Pt]]:
        """Board outlines and the cut-outs inside them."""
        poly = _board_outline(self.board)
        if poly is None:
            return []
        rings = [list(o) for o in _outlines(poly)]
        for i in range(poly.OutlineCount()):
            for k in range(poly.HoleCount(i)):
                hole = poly.Hole(i, k)
                rings.append([_pt(hole.CPoint(n)) for n in range(hole.PointCount())])
        return rings

    def _planes(self, layers: Sequence[int]) -> Dict[int, str]:
        """Inner layers that are one net's plane: layer index -> net."""
        rings = self._rings()
        if not rings:
            return {}
        board_area = abs(_area(rings[0]))
        out = {}
        for zone in iter_board_items(self.board, "Zones"):
            if zone.GetIsRuleArea() or not zone.GetNetname():
                continue
            size = sum(abs(_area(p)) for p in _outlines(zone.Outline()))
            for i, layer in enumerate(layers):
                if 0 < i < len(layers) - 1 and zone.IsOnLayer(layer) and size > 0.5 * board_area:
                    out[i] = str(zone.GetNetname())
        return out

    # -- thermal vias --------------------------------------------------

    def _thermal_vias(self, shapes: List[Shape], via: float, clearance: float) -> List[Shape]:
        """Vias in the large ground pads of ICs that have none yet."""
        every = (1 << len(self._layers())) - 1
        out: List[Shape] = []
        for footprint in iter_board_items(self.board, "GetFootprints"):
            pads = list(footprint.Pads())
            if len(pads) < 8:
                continue
            for pad in pads:
                net = str(pad.GetNetname() or "")
                size = pad.GetDrillSize()
                if not is_ground(net) or size.x > 0:
                    continue
                (x0, y0), _, (x1, y1), _ = _bbox(pad)
                if min(x1 - x0, y1 - y0) < max(2 * via, 1.0):
                    continue
                own = footprint.GetPosition()
                if dist(((x0 + x1) / 2, (y0 + y1) / 2), _pt(own)) > 0.45 * _span(pads):
                    continue  # a shield or mounting tab, not a pad under the chip
                nx, ny = (max(1, min(4, int((d - via) / 1.2) + 1)) for d in (x1 - x0, y1 - y0))
                for i in range(nx):
                    for j in range(ny):
                        at = (
                            round((x0 + x1) / 2 + (i - (nx - 1) / 2) * 1.2, 4),
                            round((y0 + y1) / 2 + (j - (ny - 1) / 2) * 1.2, 4),
                        )
                        if all(_clear_of(s, at, net, via / 2, clearance) for s in shapes + out):
                            out.append(Shape(net, every, via / 2, clearance, TRACK, via / 2, (at,)))
        return out

    # -- the router ----------------------------------------------------

    def _solve(
        self,
        shapes: List[Shape],
        nets: List[str],
        options: Dict[str, Any],
        planes: Dict[int, str],
        seconds: float,
        tries: int,
    ) -> Found:
        rules: ProjectRules = options["rules"]
        layers = self._layers()
        ids = {n: i + 1 for i, n in enumerate(sorted({s.net for s in shapes if s.net}))}
        rings = self._rings()
        pts = [p for r in rings for p in r] or [p for s in shapes for p in s.pts]
        x0, y0 = min(p[0] for p in pts), min(p[1] for p in pts)
        x1, y1 = max(p[0] for p in pts), max(p[1] for p in pts)
        grid = options["grid"]
        if not grid:
            area = (x1 - x0) * (y1 - y0) * len(layers)
            grid = next((g for g, most in GRIDS if area / g**2 <= most), 0.2)
        x0, y0 = math.floor(x0 / grid + EPS) * grid, math.floor(y0 / grid + EPS) * grid
        w, h = int(math.ceil((x1 - x0) / grid)) + 1, int(math.ceil((y1 - y0) / grid)) + 1

        groups = {n: _groups([s for s in shapes if s.net == n]) for n in nets}
        # a net that its plane already reaches everywhere needs nothing
        on_plane = {n: sum(1 << i for i, p in planes.items() if p == n) for n in nets}
        todo = [n for n in nets if len(groups[n][1]) > 1 or (on_plane[n] and groups[n][1])]
        if not todo:
            return Found([], [], {}, "nothing to route")
        classes: Dict[Tuple[str, float, float], int] = {}

        def class_of(kind: str, size: float, clear: float) -> int:
            return classes.setdefault((kind, round(size, 6), round(clear, 6)), len(classes))

        lines = []
        for n in todo:
            clear = max(rules.clearance(n) or options["clearance"], options["clearance"])
            width = natural_width(rules, n, options["widths"], options["neck"])
            lines.append(
                f"{ids[n]} {class_of('t', width, clear)} {class_of('t', options['neck'], clear)} "
                f"{class_of('v', options['via'], clear)} {len(groups[n][1])} {on_plane[n]} "
                f"{0.3 if n in options['first'] else 1}"
            )
        if len(classes) > 12:
            raise ValueError("More than 12 combinations of track width and clearance")
        member = {}
        for n in todo:
            for s, g in zip(*groups[n][:1], groups[n][2]):
                member[id(s)] = g
        soft = [
            (i, *box, 17)
            for i in range(len(layers))
            for side, box in options["quiet"]
            if i != side and i not in planes
        ]
        head = [
            f"{x0:.6f} {y0:.6f} {grid} {w} {h} {len(layers)} {len(classes)} {len(todo)} "
            f"{len(shapes)} {len(soft)} {1 if rings else 0} {options['drill']} {rules.hole_to_hole}",
            " ".join("0" if i in planes else "1" for i in range(len(layers))),
        ]
        head += [f"{size / 2:.6f} {clear:.6f}" for (_k, size, clear) in classes]
        body = [
            f"{ids.get(s.net, -1)} {member.get(id(s), -1)} {s.layers} {s.r:.6f} {s.clearance:.6f} "
            f"{s.kind} {s.drill:.4f} {_middle(s)} {len(s.pts)} "
            + " ".join(f"{x:.6f} {y:.6f}" for x, y in s.pts)
            for s in shapes
        ]
        tail = [" ".join(str(v) for v in s) for s in soft]
        if rings:
            tail.append(f"{len(rings[0])} " + " ".join(f"{x:.6f} {y:.6f}" for x, y in rings[0]))

        program = options["program"]
        with tempfile.TemporaryDirectory(prefix="grid_route_") as tmp:
            problem = os.path.join(tmp, "problem.txt")
            with open(problem, "w", encoding="ascii", newline="\n") as handle:
                handle.write("\n".join(head + lines + body + tail) + "\n")
            cells = w * h * len(layers)
            workers = max(1, min(tries, _free_memory() // (cells * CELL_BYTES)))
            best = self._run(program, problem, tmp, seconds, workers, grid, cells)
        if best is None:
            raise RuntimeError("The router gave no result; see the server log")
        return _parse(best[1], {v: k for k, v in ids.items()}, best[2])

    @staticmethod
    def _run(
        program: str,
        problem: str,
        tmp: str,
        seconds: float,
        workers: int,
        grid: float,
        cells: int,
    ) -> Optional[Tuple[Tuple[int, float], str, str]]:
        """Several attempts side by side, each from another seed.

        Which seed untangles a dense board is luck, so a run that ends with open
        nets is followed by a fresh one until one is complete or time is up.
        """
        deadline = time.monotonic() + seconds
        # a large board needs all the time for one attempt
        each = seconds if seconds <= 90 or cells > 6e6 else max(90.0, 0.45 * seconds)
        best: Optional[Tuple[Tuple[int, float], str, str]] = None
        jobs: Dict[int, Any] = {}
        seed, complete = 0, False
        try:
            while True:
                left = deadline - time.monotonic()
                while (
                    len(jobs) < workers and not complete and (seed < workers or left > 0.2 * each)
                ):
                    seed += 1
                    result = os.path.join(tmp, f"result{seed}.txt")
                    args = [program, problem, result, str(seed), f"{min(each, left):.0f}"]
                    jobs[seed] = subprocess.Popen(
                        args + ["100000", "6"],
                        stdout=subprocess.PIPE,
                        stderr=subprocess.DEVNULL,
                        stdin=subprocess.DEVNULL,
                        text=True,
                        creationflags=windows_no_console_flags(),
                    )
                if not jobs or complete:
                    return best
                if left < -2 * seconds - 120:
                    logger.warning("grid_router: still running long after its time, stopped")
                    return best
                time.sleep(0.2)
                for number in [n for n, job in jobs.items() if job.poll() is not None]:
                    job = jobs.pop(number)
                    out = job.communicate()[0].strip()
                    got = {k: int(v) for k, v in re.findall(r"(\w+) (\d+)", out)}
                    if job.returncode != 0 or "open" not in got:
                        logger.warning(f"grid_router seed {number}: exit code {job.returncode}")
                        continue
                    logger.info(f"grid_router seed {number}: {out}")
                    # what is walled in on every side stays open whatever the seed
                    complete = complete or got["open"] <= got["walled"]
                    score = (got["open"], got["cells"] * grid + 3.0 * got["vias"])
                    if best is None or score < best[0]:
                        path = os.path.join(tmp, f"result{number}.txt")
                        with open(path, encoding="ascii") as handle:
                            best = (score, handle.read(), out)
        finally:
            for job in jobs.values():
                job.kill()
                job.communicate()

    # -- the command ---------------------------------------------------

    def route_board(self, params: Dict[str, Any]) -> Dict[str, Any]:
        """Route the nets that are not connected yet.

        Args (all optional, millimetres): ``nets``, ``excludeNets``, ``first``
        (critical nets: the others make way for them), ``widths`` ({net or pattern: width}),
        ``neckWidth``, ``clearance``, ``viaDiameter``, ``viaDrill``, ``grid``,
        ``thermalVias`` (true), ``removeTracks`` (false: keep what is there),
        ``timeLimit`` (seconds, 240), ``tries``, ``dryRun`` (false).
        """
        if not self.board:
            return no_board()
        program, problem = native_tool("grid_router")
        if program is None:
            return {
                "success": False,
                "message": "The built-in router is not available",
                "errorDetails": problem + ". autoroute (Freerouting) works without it.",
            }
        try:
            return self._route(params, program)
        except (TypeError, ValueError) as exc:
            return {"success": False, "message": "Invalid options", "errorDetails": str(exc)}
        except Exception as exc:
            logger.exception("route_board failed")
            return {
                "success": False,
                "message": "route_board failed; the board was not saved",
                "errorDetails": str(exc),
            }

    def _route(self, params: Dict[str, Any], program: str) -> Dict[str, Any]:
        begun = time.monotonic()
        rules = ProjectRules(self.board)
        default = rules.classes.get("Default", {})
        neck = float(
            params.get("neckWidth") or rules.min_track or default.get("track_width") or 0.15
        )
        via = float(params.get("viaDiameter") or default.get("via_diameter") or 0.6)
        drill = float(params.get("viaDrill") or default.get("via_drill") or via / 2)
        clearance = float(params.get("clearance") or rules.min_clearance or 0.0)
        widths = {str(k): float(v) for k, v in (params.get("widths") or {}).items()}
        if via - drill < 0.1 or via < rules.min_via - EPS or drill < rules.min_drill - EPS:
            raise ValueError(
                f"via {via}/{drill} mm is below the board minimums "
                f"({rules.min_via}/{rules.min_drill} mm) or has no copper ring"
            )
        options: Dict[str, Any] = {
            "rules": rules,
            "neck": neck,
            "via": via,
            "drill": drill,
            "clearance": clearance,
            "widths": widths,
            "grid": float(params.get("grid") or 0),
            "program": program,
        }
        names = sorted({str(p.GetNetname()) for f in self.board.GetFootprints() for p in f.Pads()})
        names = [n for n in names if n and not n.startswith("unconnected-")]
        nets, unknown = select_nets(params.get("nets"), names)
        skip, unknown2 = select_nets(params.get("excludeNets") or [], names)
        first, unknown3 = select_nets(params.get("first") or [], names)
        if unknown + unknown2 + unknown3:
            return {
                "success": False,
                "message": "Net not found",
                "errorDetails": "No net matches: " + ", ".join(unknown + unknown2 + unknown3),
            }
        keep = params.get("keepNets") or []  # from the layout rules file
        nets = [n for n in nets if n not in skip and not any(net_matches(k, n) for k in keep)]
        if not nets:
            return {
                "success": False,
                "message": "No net to route",
                "errorDetails": "Every net is excluded or kept by the layout rules file",
            }
        dry = bool(params.get("dryRun", False))
        removed = [
            t
            for t in self.board.GetTracks()
            if params.get("removeTracks") and not t.IsLocked() and str(t.GetNetname()) in nets
        ]
        gone = {(str(t.GetNetname()), _pt(t.GetStart()), _pt(t.GetEnd())) for t in removed}
        shapes = self._shapes(rules, via)
        if gone:
            shapes = [s for s in shapes if not _is_removed(s, gone)]
        added: List[Shape] = []
        if params.get("thermalVias", True):
            added = [
                s
                for s in self._thermal_vias(shapes, via, rules.clearance("GND") or clearance)
                if s.net in nets
            ]
            added = [s._replace(drill=drill) for s in added]
            shapes += added
        options["quiet"] = self._quiet_areas()
        options["first"] = set(first)
        planes = self._planes(self._layers())
        seconds = float(params.get("timeLimit", 240))
        cores = os.cpu_count() or 2
        tries = int(params.get("tries") or min(6, max(1, cores - 1)))

        tracks: List[Tuple[str, int, float, List[Pt]]] = []
        vias: List[Tuple[str, Pt]] = [(s.net, s.pts[0]) for s in added]
        open_nets: Dict[str, int] = {}
        found = self._solve(shapes, nets, options, planes, seconds, tries)
        logger.info(f"route_board: {found.log}")
        every = (1 << len(self._layers())) - 1
        if found.tracks:
            new = _as_shapes(found, options, rules, every)
            found = _to_centers(found, shapes, new, rules, clearance, neck)
        tracks += found.tracks
        vias += found.vias
        open_nets.update(found.open)
        shapes += _as_shapes(found, options, rules, every)
        tracks += _stubs(tracks, shapes, neck)
        wrong = _violations(shapes, rules, clearance)
        length = sum(dist(a, b) for _n, _l, _w, p in tracks for a, b in zip(p, p[1:]))
        reply: Dict[str, Any] = {
            "success": True,
            "dryRun": dry,
            "message": (
                f"{'Would route' if dry else 'Routed'} {len(nets) - len(open_nets)} of "
                f"{len(nets)} nets: {length:.0f} mm of track, {len(vias)} vias"
            ),
            "boardPath": str(self.board.GetFileName()),
            "summary": {
                "nets": len(nets),
                "openNets": len(open_nets),
                "trackMm": round(length, 1),
                "vias": len(vias),
                "thermalVias": len(added),
                "clearanceErrors": len(wrong),
                "removedTracks": len(removed),
                "seconds": round(time.monotonic() - begun),
            },
            "openNets": [{"net": n, "missing": c} for n, c in sorted(open_nets.items())],
            "clearanceErrors": wrong[:10],
            "rules": {
                "neckMm": neck,
                "viaMm": via,
                "drillMm": drill,
                "from": rules.path or "board",
            },
        }
        notes = []
        if wrong and not dry:
            return {
                "success": False,
                "message": "The result broke a clearance, so the board was left as it was",
                "errorDetails": "; ".join(wrong[:10]),
            }
        if open_nets:
            passes = int((re.findall(r"passes (\d+)", found.log) or [100])[0])
            if passes < 60:  # a large board: each pass over it takes long
                notes.append(
                    f"The search stopped after {passes} passes over the board and needs 60 to "
                    f"200: call again with timeLimit {max(600, int(seconds * 100 / max(1, passes)))}"
                    " or so."
                )
            else:
                notes.append(
                    "Some nets found no way: raise timeLimit, spread the parts around them "
                    "(spread_components), or lower a width."
                )
        if not dry:
            for track in removed:
                delete_board_item(self.board, track)
            self._add(tracks, vias, via, drill)
            notes.append("Next: cleanup_short_tracks, refill_zones, run_drc.")
        if notes:
            reply["notes"] = notes
        return reply

    def _quiet_areas(self) -> List[Tuple[int, Tuple[float, float, float, float]]]:
        """Areas under large ICs, where ground on the other side should stay whole."""
        out = []
        last = len(self._layers()) - 1
        for footprint in iter_board_items(self.board, "GetFootprints"):
            if len(list(footprint.Pads())) < 32:
                continue
            xs, ys = [], []
            for pad in footprint.Pads():
                at = _pt(pad.GetPosition())
                xs.append(at[0])
                ys.append(at[1])
            side = last if footprint.IsFlipped() is True else 0
            out.append((side, (min(xs), min(ys), max(xs), max(ys))))
        return out

    def _add(
        self,
        tracks: List[Tuple[str, int, float, List[Pt]]],
        vias: List[Tuple[str, Pt]],
        via: float,
        drill: float,
    ) -> None:
        layers = self._layers()
        for net, layer, width, pts in tracks:
            for a, b in zip(pts, pts[1:]):
                track = pcb.PCB_TRACK(self.board)
                track.SetStart(_vec(a))
                track.SetEnd(_vec(b))
                track.SetWidth(int(round(width * 1e6)))
                track.SetLayer(layers[layer])
                track.SetNet(self.board.FindNet(net))
                self.board.Add(track)
        for net, at in vias:
            item = pcb.PCB_VIA(self.board)
            item.SetPosition(_vec(at))
            item.SetWidth(int(round(via * 1e6)))
            item.SetDrill(int(round(drill * 1e6)))
            item.SetLayerPair(layers[0], layers[-1])
            item.SetNet(self.board.FindNet(net))
            self.board.Add(item)
        self.board.BuildConnectivity()
        self.board.SetModified()


# -- helpers ---------------------------------------------------------------


def _free_memory() -> int:
    """Half of the memory of this computer, which is what the attempts may take together."""
    try:
        return int(os.sysconf("SC_PAGE_SIZE") * os.sysconf("SC_PHYS_PAGES")) // 2
    except (AttributeError, OSError, ValueError):
        return 4 << 30


def _area(ring: Sequence[Pt]) -> float:
    return 0.5 * sum(
        ring[i - 1][0] * ring[i][1] - ring[i][0] * ring[i - 1][1] for i in range(len(ring))
    )


def _span(pads: Sequence[Any]) -> float:
    at = [_pt(p.GetPosition()) for p in pads]
    xs, ys = [p[0] for p in at], [p[1] for p in at]
    return min(max(xs) - min(xs), max(ys) - min(ys)) or 1.0


def _clear_of(s: Shape, at: Pt, net: str, r: float, clearance: float) -> bool:
    if s.kind == EDGE or s.kind == NO_TRACK:
        return True
    if s.drill and dist(at, s.pts[0]) < 0.6 and len(s.pts) == 1:
        return False
    if s.net == net and s.kind != HOLE:
        return True
    return _shape_gap((at,), s.pts) >= r + s.r + max(clearance, s.clearance)


def _is_removed(s: Shape, gone: Any) -> bool:
    if s.kind != TRACK:
        return False
    a, b = s.pts[0], s.pts[-1]
    return (s.net, a, b) in gone or (s.net, b, a) in gone


def _groups(shapes: List[Shape]) -> Tuple[List[Shape], List[int], List[int]]:
    """Shapes of one net that touch: the shapes, group sizes, and each one's group.

    Loose pieces of track that reach no pad get group -1: nothing has to be
    joined to them.
    """
    parent = list(range(len(shapes)))

    def top(i: int) -> int:
        while parent[i] != i:
            parent[i] = parent[parent[i]]
            i = parent[i]
        return i

    boxes = [
        (
            min(p[0] for p in s.pts) - s.r,
            min(p[1] for p in s.pts) - s.r,
            max(p[0] for p in s.pts) + s.r,
            max(p[1] for p in s.pts) + s.r,
        )
        for s in shapes
    ]
    for i, s in enumerate(shapes):
        for j in range(i):
            a, b, t = boxes[i], boxes[j], shapes[j]
            if not s.layers & t.layers or top(i) == top(j):
                continue
            if a[0] > b[2] or b[0] > a[2] or a[1] > b[3] or b[1] > a[3]:
                continue
            if _shape_gap(s.pts, t.pts) <= s.r + t.r - 0.001:
                parent[top(i)] = top(j)
    with_pad = {top(i) for i, s in enumerate(shapes) if s.kind in (PAD, VIA_PAD)}
    number: Dict[int, int] = {}
    group = []
    for i in range(len(shapes)):
        k = top(i)
        group.append(number.setdefault(k, len(number)) if k in with_pad else -1)
    sizes = [group.count(g) for g in range(len(number))]
    return shapes, sizes, group


def _parse(text: str, names: Dict[int, str], log: str) -> Found:
    tracks: List[Tuple[str, int, float, List[Pt]]] = []
    vias: List[Tuple[str, Pt]] = []
    open_nets: Dict[str, int] = {}
    net = ""
    for line in text.splitlines():
        kind, *rest = line.split()
        if kind == "N":
            net = names[int(rest[0])]
            if int(rest[3]):
                open_nets[net] = int(rest[3])
        elif kind == "V":
            at = (float(rest[0]), float(rest[1]))
            if (net, at) not in vias:
                vias.append((net, at))
        else:
            v = [float(x) for x in rest[3:]]
            pts = list(zip(v[::2], v[1::2]))
            tracks.append((net, int(rest[0]), round(2 * float(rest[1]), 6), pts))
    return Found(tracks, vias, open_nets, log)


def _as_shapes(
    found: Found, options: Dict[str, Any], rules: ProjectRules, every: int
) -> List[Shape]:
    out = []
    for net, layer, width, pts in found.tracks:
        gap = max(rules.clearance(net) or 0, options["clearance"])
        for a, b in zip(pts, pts[1:]):
            out.append(Shape(net, 1 << layer, width / 2, gap, TRACK, 0.0, (a, b)))
    for net, at in found.vias:
        gap = max(rules.clearance(net) or 0, options["clearance"])
        out.append(Shape(net, every, options["via"] / 2, gap, TRACK, options["drill"], (at,)))
    return out


def _middle(s: Shape) -> str:
    """The centre of a shape, for the router."""
    xs, ys = [p[0] for p in s.pts], [p[1] for p in s.pts]
    x, y = s.center or ((min(xs) + max(xs)) / 2, (min(ys) + max(ys)) / 2)
    return f"{x:.6f} {y:.6f}"


def _to_centers(
    found: Found,
    shapes: List[Shape],
    new: List[Shape],
    rules: ProjectRules,
    clearance: float,
    neck: float,
) -> Found:
    """Lead the new tracks from the router's grid to the exact centre of their pads."""
    segs, work = _checker(shapes + new, rules, clearance, len(shapes), neck)
    work.center_ends(sorted({n for n, *_ in found.tracks}))
    tracks = [
        (s.net, int(s.layer), s.width, [s.a, s.b])
        for net in sorted({g.net for g in segs if not g.fixed})
        for s in work.segs[net]
        if not s.fixed
    ]
    return found._replace(tracks=tracks)


def _stubs(
    tracks: List[Tuple[str, int, float, List[Pt]]], shapes: List[Shape], width: float
) -> List[Tuple[str, int, float, List[Pt]]]:
    """Short ends for pads so small that no grid point lies on them."""
    pads = defaultdict(list)
    for s in shapes:
        if s.kind in (PAD, VIA_PAD) and s.net:
            pads[s.net].append(s)
    out = []
    for net, layer, _w, pts in tracks:
        for end in (pts[0], pts[-1]):
            for s in pads[net]:
                if not s.layers >> layer & 1:
                    continue
                gap = _shape_gap((end,), s.pts)
                if gap <= s.r:
                    break
                if gap < 0.15:
                    n = len(s.pts)
                    mid = (sum(p[0] for p in s.pts) / n, sum(p[1] for p in s.pts) / n)
                    if not in_poly(end, s.pts):
                        out.append((net, layer, width, [end, mid]))
                    break
    return out


def _checker(
    shapes: List[Shape],
    rules: ProjectRules,
    clearance: float,
    fixed: int = 0,
    neck: Optional[float] = None,
) -> Tuple[List[Seg], Simplifier]:
    """The shapes as ``track_simplify`` knows them; the first ``fixed`` stay as they are."""
    segs, items = [], []
    count = max(s.layers.bit_length() for s in shapes)
    for k, s in enumerate(shapes):
        on = tuple(str(i) for i in range(count) if s.layers >> i & 1)
        if s.kind == TRACK and len(s.pts) == 2:
            segs.append(Seg(k, s.net, on[0], s.pts[0], s.pts[1], 2 * s.r, k < fixed))
        elif s.kind in (PAD, VIA_PAD, TRACK):
            kind = "via" if s.kind == TRACK else "pad"
            items.append(Item(s.net or None, on, s.pts, s.r, s.clearance, kind, s.center))
        elif s.kind != NO_VIA:
            items.append(Item(None, on, s.pts, s.r, s.clearance, "edge"))
    work = Simplifier(
        segs,
        items,
        lambda net: max(rules.clearance(net) or clearance, clearance),
        nets=[],
        reach=0.15,
        neck=neck,
    )
    return segs, work


def _violations(shapes: List[Shape], rules: ProjectRules, clearance: float) -> List[str]:
    """Check the copper once more, independently of the router's grid."""
    segs, work = _checker(shapes, rules, clearance)
    out = []
    for g in segs:
        hit = work.in_the_way(g.net, g.layer, g.width - 2e-4, (g.a, g.b))
        if hit and g.net:
            out.append(f"{g.net} at ({g.a[0]:.2f}, {g.a[1]:.2f}) near {', '.join(hit)}")
    for i in work.items:
        if i.kind == "via" and len(i.pts) == 1 and i.net:
            for layer in i.layers:
                hit = work.in_the_way(i.net, layer, 2 * i.r - 2e-4, (i.pts[0], i.pts[0]))
                if hit:
                    out.append(f"via {i.net} at {i.pts[0]} near {', '.join(hit)}")
                    break
    return out


__all__ = ["GridRouteCommands", "select_nets", "natural_width"]
