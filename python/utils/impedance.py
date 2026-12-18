"""Impedance of tracks from their cross-section.

The charge on the copper is found by the method of moments: every face of every
conductor is cut into strips of constant charge, and the potential at the
middle of each strip has to come out right. Outer layers use the exact field of
a line charge in air above a dielectric on a plane (an image series), so copper
thickness and coplanar ground need no correction formulas. Inner layers use the
field between two planes.

Lengths may be in any unit, as long as it is the same one. Solder mask is not
part of the model: it lowers an outer track by about 1 to 3 ohms.
"""

import math
from functools import lru_cache
from typing import Callable, List, NamedTuple, Optional, Sequence, Tuple

ETA = 376.730313668  # impedance of free space, ohms
IMAGES = 400


class Section(NamedTuple):
    """A track, or the two tracks of a pair, as seen end-on."""

    width: float
    thickness: float
    height: float  # dielectric between the copper and its plane
    er: float
    gap: Optional[float] = None  # between the two tracks of a pair
    coplanar: Optional[float] = None  # to ground copper beside the track
    above: Optional[float] = None  # inner layers: dielectric up to the second plane


class Strip(NamedTuple):
    x0: float
    y0: float
    x1: float
    y1: float


class Result(NamedTuple):
    ohm: float  # of a single track, or differential for a pair
    er_eff: float
    common_ohm: Optional[float] = None  # both tracks of a pair driven together


# -- geometry --------------------------------------------------------------


def _graded(a: float, b: float, n: int) -> List[float]:
    """Points from a to b, closer together at both ends, where the charge piles up."""
    return [a + (b - a) * (1 - math.cos(math.pi * i / n)) / 2 for i in range(n + 1)]


def _half_graded(a: float, b: float, n: int) -> List[float]:
    """Points from a to b, closer together at b only."""
    return [a + (b - a) * math.sin(math.pi * i / (2 * n)) for i in range(n + 1)]


def _growing(a: float, b: float, first: float) -> List[float]:
    """Points from a to b in steps that grow by a third: fine at a, coarse far away."""
    out, step = [a], first
    while out[-1] + 1.7 * step < b:
        out.append(out[-1] + step)
        step *= 1.35
    return out + [b]


def _ground(x0: float, x1: float, y0: float, t: float, near: float, n: int) -> List[Strip]:
    """Ground copper beside a track: its charge sits along the edge that faces the track."""
    xs = _growing(x0, x1, near / (n * n) * 2)
    out = [Strip(a, y0, b, y0) for a, b in zip(xs, xs[1:])]
    if t <= 0:
        return out
    ys = _graded(y0, y0 + t, max(4, n // 2))
    out += [Strip(a, y0 + t, b, y0 + t) for a, b in zip(xs, xs[1:])]
    return out + [Strip(x0, a, x0, b) for a, b in zip(ys, ys[1:])]


def _box(x0: float, x1: float, y0: float, t: float, n: int, from_axis: bool) -> List[Strip]:
    """Faces of a rectangular conductor. One that starts on the axis has no left side."""
    xs = _half_graded(x0, x1, n) if from_axis else _graded(x0, x1, n)
    out = [Strip(a, y0, b, y0) for a, b in zip(xs, xs[1:])]
    if t <= 0:
        return out
    out += [Strip(a, y0 + t, b, y0 + t) for a, b in zip(xs, xs[1:])]
    ys = _graded(y0, y0 + t, max(4, min(n, int(n * t / max(x1 - x0, 1e-12)) + 4)))
    sides = [x1] if from_axis else [x0, x1]
    return out + [Strip(x, a, x, b) for x in sides for a, b in zip(ys, ys[1:])]


# -- potentials ------------------------------------------------------------


def _log_integral(u: float, d: float) -> float:
    """Antiderivative of ln(u^2 + d^2)."""
    if u == 0 and d == 0:
        return 0.0
    out = u * math.log(u * u + d * d) - 2 * u
    return out + (2 * d * math.atan(u / d) if d else 0.0)


def _line(s: Strip, x: float, y: float, mirror: bool, shift: float) -> float:
    """Integral of ln(r^2) over a strip, seen from (x, y).

    ``mirror`` takes the strip at height -(y' + shift) instead of y'.
    """
    ya, yb = (-(s.y0 + shift), -(s.y1 + shift)) if mirror else (s.y0, s.y1)
    long = (s.x1 - s.x0) + (s.y1 - s.y0)
    dx, dy = (s.x0 + s.x1) / 2 - x, (ya + yb) / 2 - y
    far = dx * dx + dy * dy
    if far > 100 * long * long:  # from this far the strip is a point
        return long * math.log(far)
    if s.y0 == s.y1:
        return _log_integral(s.x1 - x, y - ya) - _log_integral(s.x0 - x, y - ya)
    lo, hi = min(ya, yb), max(ya, yb)
    return _log_integral(hi - y, x - s.x0) - _log_integral(lo - y, x - s.x0)


def _outer(er: float, h: float) -> Callable[[Strip, float, float], float]:
    """Potential (times 4 pi eps0) of a strip in air above a dielectric on a plane."""
    k = (er - 1) / (er + 1)
    terms = [(2 / (er + 1)) * (-k) ** n for n in range(IMAGES) if k**n > 1e-6]

    def potential(s: Strip, x: float, y: float) -> float:
        out = -_line(s, x, y, False, 0.0) + _line(s, x, y, True, 0.0)
        last = _line(s, x, y, True, 0.0)
        for n, weight in enumerate(terms):
            following = _line(s, x, y, True, 2 * (n + 1) * h)
            out += weight * (following - last)
            last = following
        return out

    return potential


_GAUSS = (
    (-0.9061798459386640, 0.2369268850561891),
    (-0.5384693101056831, 0.4786286704993665),
    (0.0, 0.5688888888888889),
    (0.5384693101056831, 0.4786286704993665),
    (0.9061798459386640, 0.2369268850561891),
)


def _inner(b: float) -> Callable[[Strip, float, float], float]:
    """Potential (times 4 pi eps) of a strip between planes at 0 and b."""
    p = math.pi / b

    def smooth(x: float, y: float, xs: float, ys: float) -> float:
        c = math.cosh(p * (x - xs))
        near = c - math.cos(p * (y - ys))
        r2 = (x - xs) ** 2 + (y - ys) ** 2
        ratio = near / r2 if r2 > 1e-12 * b * b else p * p / 2
        return math.log((c - math.cos(p * (y + ys))) / ratio)

    def potential(s: Strip, x: float, y: float) -> float:
        half = math.hypot(s.x1 - s.x0, s.y1 - s.y0) / 2
        out = 0.0
        for at, weight in _GAUSS:
            xs = (s.x0 + s.x1) / 2 + at * (s.x1 - s.x0) / 2
            ys = (s.y0 + s.y1) / 2 + at * (s.y1 - s.y0) / 2
            out += weight * half * smooth(x, y, xs, ys)
        return out - _line(s, x, y, False, 0.0)

    return potential


def _solve(matrix: List[List[float]], right: List[float]) -> List[float]:
    """Gaussian elimination with partial pivoting."""
    n = len(right)
    rows = [row[:] + [r] for row, r in zip(matrix, right)]
    for i in range(n):
        pivot = max(range(i, n), key=lambda r: abs(rows[r][i]))
        rows[i], rows[pivot] = rows[pivot], rows[i]
        top = rows[i]
        for r in range(i + 1, n):
            row = rows[r]
            f = row[i] / top[i]
            if f:
                for c in range(i, n + 1):
                    row[c] -= f * top[c]
    out = [0.0] * n
    for i in range(n - 1, -1, -1):
        out[i] = (rows[i][n] - sum(rows[i][c] * out[c] for c in range(i + 1, n))) / rows[i][i]
    return out


def _capacitance(
    strips: Sequence[Strip],
    live: int,
    potential: Callable[[Strip, float, float], float],
    sign: int,
) -> float:
    """Charge (over eps) on the first ``live`` strips at 1 V, the rest at 0 V.

    Only the right half is modelled; the left half carries the same charge
    (sign 1) or the opposite (sign -1).
    """
    middles = [((s.x0 + s.x1) / 2, (s.y0 + s.y1) / 2) for s in strips]
    matrix = [[potential(s, x, y) + sign * potential(s, -x, y) for s in strips] for x, y in middles]
    charge = _solve(matrix, [1.0 if i < live else 0.0 for i in range(len(strips))])
    lengths = [math.hypot(s.x1 - s.x0, s.y1 - s.y0) for s in strips]
    return 4 * math.pi * sum(q * d for q, d in zip(charge[:live], lengths))


# -- answers ---------------------------------------------------------------


def _modes(section: Section, sign: int, n: int) -> Tuple[float, float]:
    """(C / eps0, C / eps0 without dielectric) of the right-hand conductor."""
    s = section
    inner = s.above is not None
    start = 0.0 if s.gap is None else s.gap / 2
    edge = start + (s.width / 2 if s.gap is None else s.width)
    base = s.height if inner else 0.0
    strips = _box(start, edge, base, s.thickness, n, s.gap is None)
    live = len(strips)
    if s.coplanar is not None:
        span = 10 * (s.height + s.coplanar) + s.width
        near = min(s.coplanar, s.width)
        at = edge + s.coplanar
        strips += _ground(at, at + span, base, s.thickness, near, n)
    if inner:
        assert s.above is not None
        field = _inner(s.height + s.thickness + s.above)
        air = _capacitance(strips, live, field, sign)
        return s.er * air, air
    full = _capacitance(strips, live, _outer(s.er, s.height), sign)
    return full, _capacitance(strips, live, _outer(1.0, s.height), sign)


@lru_cache(maxsize=512)
def impedance(section: Section, n: int = 14) -> Result:
    """Impedance of a track, or the differential impedance of a pair."""
    for name in ("width", "height", "er"):
        if getattr(section, name) <= 0:
            raise ValueError(f"{name} must be above 0")
    if section.thickness < 0:
        raise ValueError("thickness must not be negative")
    for name in ("gap", "coplanar", "above"):
        value = getattr(section, name)
        if value is not None and value <= 0:
            raise ValueError(f"{name} must be above 0")
    if section.gap is None:
        c, c0 = _modes(section, 1, n)
        # half of the track was modelled, so it holds half of the charge
        return Result(ETA / (2 * math.sqrt(c * c0)), c / c0)
    c, c0 = _modes(section, -1, n)
    e, e0 = _modes(section, 1, n)
    return Result(2 * ETA / math.sqrt(c * c0), c / c0, ETA / math.sqrt(e * e0) / 2)


def width_for(
    target: float, section: Section, least: float = 0.02, most: float = 10.0
) -> Optional[float]:
    """The width that gives ``target`` ohms, or None when no width in the range does.

    For a pair the gap stays as it is and only the width changes.
    """

    def ohm(width: float) -> float:
        return impedance(section._replace(width=width), 7).ohm

    lo, hi = math.log(least), math.log(most)
    at_lo, at_hi = ohm(least) - target, ohm(most) - target
    if at_lo < 0 or at_hi > 0:
        return None
    width = least
    for _ in range(40):  # false position on the logarithm of the width
        if at_lo == at_hi:
            break
        x = hi - at_hi * (hi - lo) / (at_hi - at_lo)
        width = math.exp(x)
        off = ohm(width) - target
        if abs(off) < 0.01 * target / 100:
            break
        if off > 0:
            lo, at_lo, at_hi = x, off, at_hi / 2
        else:
            hi, at_hi, at_lo = x, off, at_lo / 2
    return width


__all__ = ["Result", "Section", "impedance", "width_for"]
