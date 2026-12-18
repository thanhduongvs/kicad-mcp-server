"""Choose how a new track bends, by looking at the copper already on the board."""

import logging
from typing import Any, Dict, List, Sequence, Tuple

from commands.track_cleanup import TrackCleanupCommands
from utils.track_bends import beside, bends
from utils.track_simplify import TOUCH, Pt, Simplifier, dist, seg_shape

logger = logging.getLogger("kicad_interface")

# Copper farther than this from the new track, in mm, is not read.
MARGIN = 3.0


def _square_at(work: Simplifier, net: str, layer: str, path: Sequence[Pt]) -> List[Tuple[Pt, int]]:
    """Ends where the path would meet a track of its net at 90 degrees or more.

    Each comes with 1 for a square corner, 2 for a sharper one. A corner on a
    pad or a via does not count: the copper there hides it.
    """
    out = []
    for end, then in ((path[0], path[1]), (path[-1], path[-2])):
        if any(
            layer in i.layers and seg_shape(end, end, i.pts) <= i.r + TOUCH
            for i in work.net_items.get(net, [])
        ):
            continue
        for s in work.segs.get(net, []):
            if s.layer != layer or min(dist(end, s.a), dist(end, s.b)) > TOUCH:
                continue
            far = s.b if dist(end, s.a) <= TOUCH else s.a
            turn = work.turn(far, end, then)
            if turn < work.SQUARE:
                out.append((end, 2 if turn < -work.SQUARE else 1))
                break
    return out


def choose_path(
    board: Any,
    start: Pt,
    end: Pt,
    layer: str,
    width: float,
    tracks: Sequence[Tuple[str, float]],
    shape: str = "auto",
) -> Dict[str, Any]:
    """The best path from start to end, in mm.

    ``tracks`` lists the net of each track to draw and how far it runs beside
    the path: one at 0 for a single track, two for a differential pair. A path
    that clears the other nets wins, then one that meets the track it continues
    without a square corner, then the order of ``bends``. Returns ``shape``,
    ``paths`` (one per track) and ``warnings``.
    """
    options = [
        (name, [beside(path, off) if off else path for _net, off in tracks])
        for name, path in bends(start, end, shape)
    ]
    name, paths = options[0]
    warnings: List[str] = []
    try:
        reach = MARGIN + width + max(abs(off) for _net, off in tracks)
        near = (
            min(start[0], end[0]) - reach,
            min(start[1], end[1]) - reach,
            max(start[0], end[0]) + reach,
            max(start[1], end[1]) + reach,
        )
        work = TrackCleanupCommands(board).around(near)
        ranked = []
        for order, (option, drawn) in enumerate(options):
            blocked: List[str] = []
            square: List[Tuple[Pt, int]] = []
            for (net, _off), path in zip(tracks, drawn):
                blocked += work.in_the_way(net, layer, width, path)
                square += _square_at(work, net, layer, path)
            blocked = sorted(set(blocked))
            worse = sum(n for _at, n in square)
            if option == "direct" and len(options) > 1:
                worse += 5  # an odd angle: only when the others are blocked
            ranked.append((len(blocked), worse, order, option, drawn, blocked, square))
        _n, _w, _o, name, paths, blocked, square = min(ranked, key=lambda r: r[:3])
        if blocked:
            warnings.append("Too close to other copper: " + ", ".join(blocked))
        if square:
            at = ", ".join(f"({x:.3f}, {y:.3f})" for (x, y), _n in square)
            warnings.append(
                f"Meets the track already there at a square corner at {at}; "
                "cleanup_short_tracks cuts it"
            )
    except Exception as exc:
        # The track is still worth drawing; only the choice of shape is blind.
        logger.warning(f"Could not check the new track against the board: {exc}")
        warnings = ["Not checked against the other copper on the board; run run_drc"]
    return {"shape": name, "paths": paths, "warnings": warnings}
