"""calculate_impedance and check_impedance: widths for a target, and what the board has."""

import logging
from collections import defaultdict
from statistics import median
from typing import Any, Dict, List, NamedTuple, Optional, Sequence, Tuple

from commands.analysis_geom import canonical_layer_name, is_via, iter_board_items, no_board
from commands.stackup import StackupCommands
from commands.track_cleanup import _arc_chords, _mm, _pad_polygons, _pt, _vec, _via_width
from utils.impedance import Section, impedance, width_for
from utils.layout_rules import LayoutRules, net_matches
from utils.net_path import Line, NetPath, Pad, Via, Way, ends_of, find_pairs, gaps, samples
from utils.place_spread import is_ground
from utils.track_simplify import Pt, dist

logger = logging.getLogger("kicad_interface")

LIGHT = 299.792458  # mm per ns
COPPER, FR4 = 0.035, 4.5
TOLERANCE = 10.0  # percent
WHOLE = 0.8  # share of a track that has to have a pour facing it


class Build(NamedTuple):
    """Copper layers from front to back, and what lies between them."""

    layers: List[int]
    names: List[str]
    copper: List[float]
    dielectric: List[Tuple[float, float]]  # thickness, er; one fewer than the layers
    assumed: str


def _bad(details: str) -> Dict[str, Any]:
    return {"success": False, "message": "Invalid options", "errorDetails": details}


class ImpedanceCommands:
    """Impedance and length checks. Holds the board the interface last loaded."""

    def __init__(self, board: Any) -> None:
        self.board = board

    # -- reading the board ---------------------------------------------

    def _build(self) -> Build:
        layers = list(self.board.GetEnabledLayers().CuStack())
        names = [canonical_layer_name(self.board, i) or str(i) for i in layers]
        n = len(layers)
        reply = StackupCommands(self.board).get_stackup({})
        rows = reply.get("layers") or [] if reply.get("success") else []
        copper: List[float] = []
        between: List[Tuple[float, float]] = []
        thick, weighted, ready = 0.0, 0.0, False
        for row in rows:
            if row.get("type") == "copper":
                if copper:
                    between.append((thick, weighted / thick if thick else FR4))
                copper.append(float(row.get("thicknessMm") or COPPER))
                thick, weighted, ready = 0.0, 0.0, True
            elif row.get("type") == "dielectric" and ready:
                d = float(row.get("thicknessMm") or 0.0)
                thick += d
                weighted += d * float(row.get("epsilonR") or FR4)
        if len(copper) == n and len(between) == n - 1 and all(d > 0 for d, _ in between):
            return Build(layers, names, copper, between, "")
        whole = 1.6
        try:
            whole = _mm(self.board.GetDesignSettings().GetBoardThickness()) or whole
        except AttributeError:
            pass
        each = (whole - n * COPPER) / max(1, n - 1)
        return Build(
            layers,
            names,
            [COPPER] * n,
            [(each, FR4)] * (n - 1),
            f"The board has no usable stackup: {whole} mm thick, evenly spaced layers, "
            f"{COPPER * 1000:.0f} um copper and er {FR4} were assumed. Set the stackup in Board "
            "Setup, or with set_stackup_layer, for real numbers.",
        )

    def _pours(self, layer: int) -> List[Any]:
        return [
            z
            for z in iter_board_items(self.board, "Zones")
            if not z.GetIsRuleArea() and z.GetNetname() and z.IsOnLayer(layer)
        ]

    @staticmethod
    def _in_pour(zone: Any, layer: int, at: Pt, reach: float = 0.0) -> bool:
        """Whether a point is in (or within ``reach`` mm of) the copper of a zone."""
        if zone.IsFilled():
            return bool(zone.HitTestFilledArea(layer, _vec(at), int(reach * 1e6)))
        return reach == 0.0 and bool(zone.Outline().Contains(_vec(at)))

    def _covered(self, layer: int, points: Sequence[Pt]) -> List[bool]:
        pours = self._pours(layer)
        return [any(self._in_pour(z, layer, p) for z in pours) for p in points]

    def _reference(
        self, build: Build, index: int, points: Sequence[Pt], step: int
    ) -> Optional[Dict[str, Any]]:
        """The nearest layer above (-1) or below (+1) with a pour along most of the track.

        When no layer has that, the one with the most copper there.
        """
        height, weighted = 0.0, 0.0
        best: Optional[Dict[str, Any]] = None
        i = index
        while 0 <= i + step < len(build.layers):
            d, er = build.dielectric[i if step > 0 else i - 1]
            height += d
            weighted += d * er
            i += step
            hits = self._covered(build.layers[i], points)
            share = sum(hits) / len(hits) if hits else 0.0
            if share > (best["share"] if best else 0.0):
                best = {
                    "layer": build.names[i],
                    "height": height,
                    "er": weighted / height,
                    "share": share,
                    "bare": [p for p, hit in zip(points, hits) if not hit],
                }
            if share >= WHOLE:
                return best
            height += build.copper[i]  # a layer without a plane counts as dielectric
            weighted += build.copper[i] * er
        return best

    def _side_gap(self, layer: int, points: Sequence[Tuple[Line, Pt]]) -> Optional[float]:
        """Usual distance from the edge of a track to ground copper on its own layer."""
        pours = [z for z in self._pours(layer) if is_ground(str(z.GetNetname())) and z.IsFilled()]
        if not pours:
            return None
        found = []
        for line, at in points[:: max(1, len(points) // 60)]:
            lo, hi = line.width / 2, line.width / 2 + 3.0
            if not any(self._in_pour(z, layer, at, hi) for z in pours):
                found.append(99.0)
                continue
            while hi - lo > 0.004:
                mid = (lo + hi) / 2
                if any(self._in_pour(z, layer, at, mid) for z in pours):
                    hi = mid
                else:
                    lo = mid
            found.append(hi - line.width / 2)
        usual = median(found)
        return usual if 0.02 < usual < 3.0 else None

    def _section(
        self,
        build: Build,
        layer: int,
        points: Sequence[Tuple[Line, Pt]],
        width: float,
        gap: Optional[float],
    ) -> Tuple[Optional[Section], Dict[str, Any], List[str]]:
        """Cross-section at a track, how it was found, and what to warn about."""
        index = build.layers.index(layer)
        places = [p for _s, p in points]
        warnings = []
        below = self._reference(build, index, places, 1) if index < len(build.layers) - 1 else None
        above = self._reference(build, index, places, -1) if index > 0 else None
        outer = index in (0, len(build.layers) - 1)
        found = [p for p in (below, above) if p]
        planes = [p for p in found if p["share"] >= WHOLE] or found[:1]
        if not planes:
            return None, {}, ["No copper pour lies over or under this track: no defined impedance"]
        for plane in planes:
            if plane["share"] < 0.97:
                at = plane["bare"][0]
                warnings.append(
                    f"{(1 - plane['share']) * 100:.0f}% of the track has no copper facing it on "
                    f"{plane['layer']}, first at ({at[0]:.2f}, {at[1]:.2f}): the value holds "
                    "only where there is copper"
                )
        near = min(planes, key=lambda p: p["height"])
        side = self._side_gap(layer, points)
        second = None
        er = near["er"]
        if not outer and len(planes) == 2:
            far = max(planes, key=lambda p: p["height"])
            second = far["height"]
            er = (near["er"] * near["height"] + far["er"] * second) / (near["height"] + second)
        elif not outer:
            warnings.append("Only one plane next to this inner layer: worked out as an outer layer")
        section = Section(width, build.copper[index], near["height"], er, gap, side, second)
        how = {
            "referencePlanes": [p["layer"] for p in planes],
            "planePercent": round(100 * min(p["share"] for p in planes)),
            "heightMm": round(near["height"], 4),
            "epsilonR": round(er, 3),
            "copperMm": build.copper[index],
            "groundBesideMm": None if side is None else round(side, 3),
        }
        return section, how, warnings

    # -- copper of a net -----------------------------------------------

    def _copper(self, net: str, layers: Sequence[int]) -> Tuple[List[Line], List[Via], List[Pad]]:
        lines: List[Line] = []
        vias: List[Via] = []
        pads: List[Pad] = []
        for item in iter_board_items(self.board, "GetTracks"):
            if str(item.GetNetname()) != net:
                continue
            if is_via(item):
                vias.append(Via(_pt(item.GetPosition()), _mm(_via_width(item, layers[0])) / 2))
                continue
            width = _mm(item.GetWidth())
            ends = (
                _arc_chords(item)
                if item.GetClass() == "PCB_ARC"
                else [(_pt(item.GetStart()), _pt(item.GetEnd()))]
            )
            lines += [Line(item.GetLayer(), a, b, width) for a, b in ends if a != b]
        for footprint in iter_board_items(self.board, "GetFootprints"):
            for pad in footprint.Pads():
                if str(pad.GetNetname()) != net:
                    continue
                on = tuple(i for i in layers if pad.IsOnLayer(i))
                if on:
                    shapes = tuple(tuple(p) for p in _pad_polygons(pad, on[0]))
                    ref = str(footprint.GetReference())
                    pads.append(Pad(ref, str(pad.GetNumber()), on, shapes))
        return lines, vias, pads

    # -- judging -------------------------------------------------------

    @staticmethod
    def _judge(
        ohm: float, er_eff: float, length: float, ask: Dict[str, Any], section: Section
    ) -> Dict[str, Any]:
        out: Dict[str, Any] = {"ohm": round(ohm, 1), "epsilonEff": round(er_eff, 2)}
        delay = er_eff**0.5 / LIGHT  # ns per mm
        out["delayPs"] = round(length * delay * 1000, 1)
        ghz = ask.get("frequencyGHz")
        if ghz:
            out["wavelengths"] = round(length * delay * ghz, 3)
        target = ask.get("impedance")
        if target:
            spread = float(ask.get("tolerance") or TOLERANCE)
            off = (ohm - target) / target * 100
            out.update(target=target, offPercent=round(off, 1), ok=abs(off) <= spread)
            if not out["ok"]:
                best = width_for(target, section)
                out["widthForTargetMm"] = None if best is None else round(best, 3)
        return out

    def _single(self, net: str, ask: Dict[str, Any], build: Build) -> Dict[str, Any]:
        lines, vias, _pads = self._copper(net, build.layers)
        entry: Dict[str, Any] = {"net": net}
        total = sum(dist(s.a, s.b) for s in lines)
        if not lines:
            return {**entry, "ok": False, "warnings": ["No tracks on this net"]}
        entry.update(lengthMm=round(total, 2), vias=len(vias))
        groups: Dict[Tuple[int, float], List[Line]] = defaultdict(list)
        for s in lines:
            groups[(s.layer, round(s.width, 4))].append(s)
        parts, warnings = [], []
        for (layer, width), own in sorted(
            groups.items(), key=lambda g: -sum(dist(s.a, s.b) for s in g[1])
        ):
            length = sum(dist(s.a, s.b) for s in own)
            if parts and length < max(0.5, 0.05 * total):
                continue
            section, how, notes = self._section(build, layer, samples(own), width, None)
            warnings += [n for n in notes if n not in warnings]
            part = {
                "layer": build.names[build.layers.index(layer)],
                "widthMm": width,
                "lengthMm": round(length, 2),
                **how,
            }
            if section:
                result = impedance(section)
                part.update(self._judge(result.ohm, result.er_eff, length, ask, section))
                part["ok"] = part.get("ok", True) and how["planePercent"] >= 100 * WHOLE
            else:
                part["ok"] = False
            parts.append(part)
        entry["parts"] = parts
        entry["ok"] = all(p.get("ok", True) for p in parts)
        if warnings:
            entry["warnings"] = warnings
        return entry

    def _pair(self, ask: Dict[str, Any], build: Build) -> Dict[str, Any]:
        names = (ask["positive"], ask["negative"])
        p, n = (self._copper(x, build.layers) for x in names)
        entry: Dict[str, Any] = {
            "pair": ask.get("name") or " / ".join(names),
            "positive": names[0],
            "negative": names[1],
        }
        empty = [x for x, c in zip(names, (p, n)) if not c[0]]
        if empty:
            return {**entry, "ok": False, "warnings": ["No tracks on " + ", ".join(empty)]}
        warnings: List[str] = []
        graphs = [NetPath(*c, layers=build.layers) for c in (p, n)]
        ends = ends_of(p[2], n[2])
        ways = self._ways(graphs, ends)
        if not ways:
            warnings.append("No two parts are joined by both nets, so lengths cannot be compared")
            whole = [Way(sum(dist(s.a, s.b) for s in c[0]), len(c[1]), tuple(c[0])) for c in (p, n)]
            entry.update(positiveMm=round(whole[0].length, 2), negativeMm=round(whole[1].length, 2))
            main = whole[0]
        else:
            start, end, wp, wn = max(ways, key=lambda w: w[2].length)
            skew = wp.length - wn.length
            entry.update(
                between=f"{start} to {end}",
                positiveMm=round(wp.length, 3),
                negativeMm=round(wn.length, 3),
                skewMm=round(skew, 3),
                vias=[wp.vias, wn.vias],
            )
            most = ask.get("maxSkew")
            if most is not None:
                entry.update(maxSkewMm=most, skewOk=abs(skew) <= most)
            if wp.vias != wn.vias:
                warnings.append("The two tracks have a different number of vias")
            main = wp
        self._pair_impedance(entry, ask, build, main, n[0], warnings)
        entry["ok"] = entry.get("skewOk", True) and entry.get("impedance", {}).get("ok", True)
        if warnings:
            entry["warnings"] = warnings
        return entry

    @staticmethod
    def _ways(graphs: List[NetPath], ends: List[str]) -> List[Tuple[str, str, Way, Way]]:
        out = []
        for i, a in enumerate(ends):
            for b in ends[i + 1 :]:
                found = []
                for g in graphs:
                    of = {r: [k for k, q in enumerate(g.pads) if q.ref == r] for r in (a, b)}
                    found.append(g.way(of[a], of[b]))
                if found[0] and found[1]:
                    out.append((a, b, found[0], found[1]))
        return out

    def _pair_impedance(
        self,
        entry: Dict[str, Any],
        ask: Dict[str, Any],
        build: Build,
        way: Way,
        other: List[Line],
        warnings: List[str],
    ) -> None:
        along = gaps(way, other)
        groups: Dict[Tuple[int, float], List[Tuple[Line, Pt, Optional[float]]]] = defaultdict(list)
        for item in along:
            groups[(item[0].layer, round(item[0].width, 4))].append(item)
        (layer, width), own = max(groups.items(), key=lambda g: len(g[1]))
        index = build.layers.index(layer)
        near = [g for _s, _p, g in own if g is not None and g > 0]
        entry.update(layer=build.names[index], widthMm=width)
        close = min(near) if near else None
        usual = ask.get("gap") or (None if close is None else max(close, 0.05))
        together = [g for g in near if usual and g <= 2 * usual + 0.05]
        share = len(together) / len(along) if along else 0.0
        entry["coupledPercent"] = round(100 * share)
        if share < 0.8:
            apart = next(
                (p for _s, p, g in along if g is None or not usual or g > 2 * usual + 0.05)
            )
            warnings.append(
                f"The tracks run side by side for only {share * 100:.0f}% of the way; they part "
                f"at ({apart[0]:.2f}, {apart[1]:.2f})"
            )
        if not together:
            return
        gap = median(together)
        entry["gapMm"] = round(gap, 3)
        points = [(s, p) for s, p, _g in own]
        section, how, notes = self._section(build, layer, points, width, gap)
        warnings += [x for x in notes if x not in warnings]
        if section is None:
            entry["impedance"] = {"ok": False}
            return
        result = impedance(section)
        entry["impedance"] = {
            "differential": True,
            **how,
            **self._judge(result.ohm, result.er_eff, way.length, ask, section),
        }
        if how["planePercent"] < 100 * WHOLE:
            entry["impedance"]["ok"] = False

    # -- commands ------------------------------------------------------

    def check_impedance(self, params: Dict[str, Any], rules: LayoutRules) -> Dict[str, Any]:
        """Length, skew, coupling and impedance of the tracks on the board.

        Without ``nets`` and ``pairs`` the layout rules file says what to
        check; without that, every net pair that is one by name.
        """
        if not self.board:
            return no_board()
        names = sorted({str(t.GetNetname()) for t in self.board.GetTracks()} - {""})
        every = sorted({str(n) for n in self.board.GetNetInfo().NetsByName().keys()} - {""})
        common: Dict[str, Any] = {
            k: params[k]
            for k in ("impedance", "tolerance", "frequencyGHz", "maxSkew")
            if k in params
        }
        singles: List[Dict[str, Any]] = []
        pairs: List[Dict[str, Any]] = []
        source = "parameters"
        if params.get("nets") or params.get("pairs"):
            if params.get("nets"):
                singles = [{"nets": list(params["nets"]), **common}]
            pairs = [{**common, **p} for p in params.get("pairs") or []]
        elif rules.pairs or rules.impedance:
            singles, pairs, source = rules.impedance, rules.pairs, "layout rules file"
        else:
            pairs = [{"positive": p, "negative": n, **common} for p, n in find_pairs(names)]
            source = "net names"
        build = self._build()
        checked: List[Dict[str, Any]] = []
        for ask in pairs:
            full = {}
            for side in ("positive", "negative"):
                hits = [n for n in every if net_matches(str(ask.get(side) or ""), n)]
                if len(hits) != 1:
                    return _bad(f"pairs.{side}: {ask.get(side)!r} matches {len(hits)} nets")
                full[side] = hits[0]
            checked.append(self._pair({**ask, **full}, build))
        for ask in singles:
            for pattern in ask["nets"]:
                hits = [n for n in every if net_matches(pattern, n)]
                if not hits:
                    return _bad(f"nets: no net matches {pattern!r}")
                checked += [self._single(n, ask, build) for n in hits]
        failed = [c for c in checked if not c["ok"]]
        reply: Dict[str, Any] = {
            "success": True,
            "message": (
                f"{len(checked) - len(failed)} of {len(checked)} within their limits"
                if checked
                else "Nothing to check: name nets or pairs, or list them in the layout rules"
            ),
            "source": source,
            "checked": checked,
        }
        notes = ["Solder mask is not counted; it lowers an outer track by about 1 to 3 ohms."]
        if build.assumed:
            notes.append(build.assumed)
        if any(not z.IsFilled() for z in iter_board_items(self.board, "Zones") if z.GetNetname()):
            notes.append("Some zones are not filled: run refill_zones first for a true picture.")
        if any(
            "wavelengths" in p
            for c in checked
            for p in c.get("parts", []) + [c.get("impedance", {})]
        ):
            notes.append(
                "wavelengths is the length of the track in wavelengths: below about 0.05 a wrong "
                "impedance changes little."
            )
        reply["notes"] = notes
        return reply

    def calculate_impedance(self, params: Dict[str, Any]) -> Dict[str, Any]:
        """Impedance for a width, or the width for an impedance, on this stackup."""
        if not self.board and not params.get("heightMm"):
            return no_board()
        build = self._build() if self.board else None
        layer = str(params.get("layer") or "F.Cu")
        notes = ["Solder mask is not counted; it lowers an outer track by about 1 to 3 ohms."]
        height, er = params.get("heightMm"), params.get("epsilonR")
        copper, above = params.get("copperMm"), params.get("heightAboveMm")
        if build:
            if layer not in build.names:
                return _bad(f"layer: {layer} is not a copper layer ({', '.join(build.names)})")
            i, last = build.names.index(layer), len(build.names) - 1
            copper = copper or build.copper[i]
            if height is None:
                if last == 0:
                    return _bad("heightMm: a one-layer board has no reference plane")
                below = build.dielectric[i] if i < last else build.dielectric[i - 1]
                height = below[0]
                er = er or below[1]
                if 0 < i < last:
                    other = build.dielectric[i - 1]
                    above = above or other[0]
                    er = params.get("epsilonR") or (
                        (below[0] * below[1] + other[0] * other[1]) / (below[0] + other[0])
                    )
                notes.append(
                    "The next copper layer"
                    + ("s are" if 0 < i < last else " is")
                    + " taken to be whole planes under the track."
                )
                if build.assumed:
                    notes.append(build.assumed)
        width, target = params.get("width"), params.get("target")
        if (width is None) == (target is None):
            return _bad("give either width, for its impedance, or target, for the width")
        section = Section(
            float(width or 0.2),
            float(COPPER if copper is None else copper),
            float(height),
            float(er or FR4),
            params.get("gap"),
            params.get("groundGap"),
            above,
        )
        try:
            if target is not None:
                found = width_for(float(target), section)
                if found is None:
                    return {
                        "success": False,
                        "message": f"No width from 0.02 to 10 mm gives {target} ohms here",
                        "errorDetails": "Change the gap, the distance to ground beside the track, "
                        "or the stackup",
                    }
                section = section._replace(width=found)
            result = impedance(section)
        except (TypeError, ValueError) as exc:
            return _bad(str(exc))
        reply = {
            "success": True,
            "message": f"{section.width:.3f} mm on {layer}: {result.ohm:.1f} ohms"
            + (" differential" if section.gap else ""),
            "widthMm": round(section.width, 4),
            "ohm": round(result.ohm, 2),
            "differential": bool(section.gap),
            "epsilonEff": round(result.er_eff, 3),
            "delayPsPerMm": round(result.er_eff**0.5 / LIGHT * 1000, 3),
            "section": {
                "heightMm": round(section.height, 4),
                "epsilonR": round(section.er, 3),
                "copperMm": section.thickness,
                "gapMm": section.gap,
                "groundGapMm": section.coplanar,
                "heightAboveMm": section.above,
            },
            "notes": notes,
        }
        if result.common_ohm is not None:
            reply["commonOhm"] = round(result.common_ohm, 2)
        return reply


__all__ = ["ImpedanceCommands"]
