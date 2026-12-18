"""House rules for where parts go: a round grid and room between courtyards.

Both can be changed for a whole installation with environment variables, and
for one call with the ``grid`` and ``spacing`` parameters.
"""

import os
from typing import Any, Dict, Optional, Tuple


def _env(name: str, default: float) -> float:
    try:
        value = float(os.environ.get(name, ""))
    except ValueError:
        return default
    return value if value >= 0 else default


def default_grid() -> float:
    """Grid for part positions in mm (KICAD_PLACEMENT_GRID_MM, 0.1); 0 is off."""
    return _env("KICAD_PLACEMENT_GRID_MM", 0.1)


def default_spacing() -> float:
    """Room between courtyards in mm (KICAD_PLACEMENT_SPACING_MM, 1.0)."""
    return _env("KICAD_PLACEMENT_SPACING_MM", 1.0)


def snap_mm(value: float, grid: float) -> float:
    """The nearest multiple of the grid, without binary noise such as 40.900000000000006."""
    return round(round(value / grid) * grid, 6) if grid > 0 else value


def snap_position(
    position: Dict[str, Any], grid: Optional[float] = None
) -> Tuple[Dict[str, Any], Optional[Dict[str, Any]]]:
    """A position on the grid, and the one that was asked for when they differ.

    Positions in mil or inch are left alone unless a grid is given: a grid in
    millimetres would spoil them. ``grid`` 0 keeps any position exactly.
    """
    unit = position.get("unit", "mm")
    scale = {"mm": 1.0, "mil": 0.0254}.get(unit, 25.4)
    if grid is None:
        grid = default_grid() if unit == "mm" else 0.0
    if grid <= 0:
        return position, None
    x, y = (snap_mm(float(position[k]) * scale, float(grid)) for k in ("x", "y"))
    if abs(x - position["x"] * scale) < 1e-6 and abs(y - position["y"] * scale) < 1e-6:
        return position, None
    return {**position, "x": round(x / scale, 6), "y": round(y / scale, 6)}, position
