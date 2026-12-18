"""Ways to draw a track between two points with 45 degree turns.

Plain geometry in millimetres; it does not import pcbnew. Used by route_trace,
route_pad_to_pad and route_differential_pair, over SWIG and over IPC.
"""

import math
from typing import List, Optional, Sequence, Tuple

Pt = Tuple[float, float]

# "auto" picks the first of the others that clears the copper on the board.
SHAPES = ("auto", "straight_first", "diagonal_first", "both_ends", "direct")

# No bend is made that would leave a segment shorter than this, in mm. It is
# also the length under which cleanup_short_tracks calls a segment short.
LEAST = 0.3


def shape_error(shape: object) -> Optional[dict]:
    """Error payload for an unknown shape, or None when it is valid."""
    if shape in SHAPES:
        return None
    return {
        "success": False,
        "message": "Invalid shape",
        "errorDetails": f"shape must be one of {', '.join(SHAPES)}, got {shape!r}",
    }


def bends(a: Pt, b: Pt, shape: str = "auto", least: float = LEAST) -> List[Tuple[str, List[Pt]]]:
    """Named paths from a to b, in order of preference.

    Points already in line at a multiple of 45 degrees, or so nearly in line
    that a bend would need a segment shorter than ``least``, give one straight
    segment. "auto" gives every shape, with the direct line last; any other
    shape gives that shape alone.
    """
    dx, dy = b[0] - a[0], b[1] - a[1]
    diagonal = min(abs(dx), abs(dy))
    straight = max(abs(dx), abs(dy)) - diagonal
    direct = ("direct", [a, b])
    if shape == "direct" or diagonal * math.sqrt(2) < least or straight < least:
        return [direct]
    sx, sy = math.copysign(1.0, dx), math.copysign(1.0, dy)
    run = (sx, 0.0) if abs(dx) > abs(dy) else (0.0, sy)

    def step(p: Pt, along: Pt, by: float) -> Pt:
        return (round(p[0] + along[0] * by, 6), round(p[1] + along[1] * by, 6))

    out = [
        ("straight_first", [a, step(a, run, straight), b]),
        ("diagonal_first", [a, step(a, (sx, sy), diagonal), b]),
    ]
    if straight / 2 >= least:
        first = step(a, run, straight / 2)
        out.append(("both_ends", [a, first, step(first, (sx, sy), diagonal), b]))
    if shape != "auto":
        return [o for o in out if o[0] == shape] or out[:1]
    return out + [direct]


def beside(path: Sequence[Pt], offset: float) -> List[Pt]:
    """The path moved sideways by ``offset`` with its corners mitred.

    Positive is to the right when looking along the path on a board, where y
    runs down.
    """
    normals = []
    for p, q in zip(path, path[1:]):
        d = math.hypot(q[0] - p[0], q[1] - p[1])
        normals.append((-(q[1] - p[1]) / d, (q[0] - p[0]) / d))
    out = []
    for i, p in enumerate(path):
        u, v = normals[max(0, i - 1)], normals[min(i, len(normals) - 1)]
        # the mitre: both segments stay exactly ``offset`` away
        k = offset / (1.0 + u[0] * v[0] + u[1] * v[1])
        out.append((round(p[0] + (u[0] + v[0]) * k, 6), round(p[1] + (u[1] + v[1]) * k, 6)))
    return out
