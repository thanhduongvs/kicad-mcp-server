"""finish_layout: everything that follows placement, in one call.

Route, clean up, pour, stitch, pour again, check, and compare with the start.
Each step is an ordinary command sent through the interface, so the board is
saved after every one and the layout rules file applies to all of them.
"""

import json
import logging
import os
import shutil
import time
from typing import Any, Callable, Dict, List, Optional

from commands.analysis_geom import is_via, iter_board_items, no_board
from utils.place_spread import is_ground

logger = logging.getLogger("kicad_interface")

Run = Callable[[str, Dict[str, Any]], Dict[str, Any]]
STEPS = ("route", "cleanup", "stitching", "drc")
ROUTERS = ("auto", "builtin", "freerouting")
REPORT_SUFFIX = ".finish-report.json"


def _copper(board: Any) -> Dict[str, Any]:
    length, vias, tracks = 0.0, 0, 0
    for item in iter_board_items(board, "GetTracks"):
        if is_via(item):
            vias += 1
        else:
            tracks += 1
            length += item.GetLength() / 1e6
    return {"tracks": tracks, "trackMm": round(length, 1), "vias": vias}


def _ground_layers(board: Any) -> int:
    """How many copper layers carry a ground pour."""
    layers = set()
    for zone in iter_board_items(board, "Zones"):
        if not zone.GetIsRuleArea() and is_ground(str(zone.GetNetname() or "")):
            layers |= {int(layer) for layer in zone.GetLayerSet().CuStack()}
    return len(layers)


def finish_layout(run: Run, board: Callable[[], Any], params: Dict[str, Any]) -> Dict[str, Any]:
    """Run the chain through ``run``, the interface's own dispatcher.

    ``boardPath`` has already been loaded by the dispatcher when it names
    another board than the one ``board`` returns.
    """
    loaded = board()
    if not loaded:
        return no_board()
    path = str(loaded.GetFileName() or "")
    if not path or not os.path.isfile(path):
        return {
            "success": False,
            "message": "The board has no file",
            "errorDetails": f"Save it first ({params.get('boardPath') or 'no path'}): the checks "
            "read the board from disk",
        }
    if params.get("lastReport"):
        return last_report(path)
    skip = set(params.get("skip") or [])
    options: Dict[str, Any] = {
        "skip": skip,
        "router": params.get("router") or "auto",
        "nets": params.get("nets"),
        "removeTracks": bool(params.get("removeTracks", False)),
        "timeLimit": float(params.get("timeLimit") or 240),
        "dryRun": bool(params.get("dryRun", False)),
    }
    if skip - set(STEPS) or options["router"] not in ROUTERS:
        return {
            "success": False,
            "message": "Invalid options",
            "errorDetails": f"skip takes {', '.join(STEPS)}; router takes {', '.join(ROUTERS)}",
        }
    return FinishLayout(run, board, options).run(path)


class FinishLayout:
    """One run of the chain."""

    def __init__(self, run: Run, board: Callable[[], Any], options: Dict[str, Any]) -> None:
        self._run = run
        self._board = board
        self.options = options
        self.steps: List[Dict[str, Any]] = []
        self.notes: List[str] = []

    def _step(self, name: str, command: str, params: Dict[str, Any]) -> Dict[str, Any]:
        begun = time.monotonic()
        reply = self._run(command, params)
        entry: Dict[str, Any] = {
            "step": name,
            "command": command,
            "ok": bool(reply.get("success")),
            "seconds": round(time.monotonic() - begun, 1),
            "message": reply.get("message", ""),
        }
        if not entry["ok"]:
            entry["errorDetails"] = reply.get("errorDetails", "")
        unsaved = reply.get("autoSave")
        if isinstance(unsaved, dict) and unsaved.get("warning"):
            entry["ok"] = False
            entry["errorDetails"] = unsaved["warning"]
        self.steps.append(entry)
        logger.info(f"finish_layout {name}: {entry['message']}")
        return {**reply, "success": entry["ok"]}

    def _check(self, name: str) -> Optional[Dict[str, Any]]:
        reply = self._step(name, "run_drc", {})
        if not reply["success"]:
            return None
        summary = reply.get("summary") or {}
        types = dict(summary.get("by_type") or {})
        return {
            "errors": (summary.get("by_severity") or {}).get("error", 0),
            "warnings": (summary.get("by_severity") or {}).get("warning", 0),
            "unconnected": types.get("unconnected_items", 0),
            "byType": types,
            "violationsFile": reply.get("violationsFile"),
        }

    def _route(self, dry: bool) -> bool:
        options = {k: self.options[k] for k in ("removeTracks", "timeLimit")}
        if self.options["nets"]:
            options["nets"] = self.options["nets"]
        router = self.options["router"]
        if router in ("auto", "builtin"):
            reply = self._step("route", "route_board", {**options, "dryRun": dry})
            if reply["success"]:
                missing = [n["net"] for n in reply.get("openNets") or []]
                if missing:
                    self.notes.append(
                        "Not fully routed: " + ", ".join(missing) + ". A longer timeLimit or more "
                        "room around their parts (spread_components) usually helps."
                    )
                return True
            if router == "builtin" or "not available" not in str(reply.get("message")):
                return False
        if dry:
            self.notes.append("Freerouting has no preview; it would route the board here.")
            return True
        seconds = int(self.options["timeLimit"])
        return bool(self._step("route", "autoroute", {"timeout": seconds})["success"])

    def run(self, path: str) -> Dict[str, Any]:
        skip = self.options["skip"]
        begun = time.monotonic()
        dry = self.options["dryRun"]
        before: Dict[str, Any] = {"copper": _copper(self._board())}
        if "drc" not in skip:
            before["drc"] = self._check("check before")
        backup = None if dry else _backup(path)
        done = self._chain(skip, dry)
        after: Dict[str, Any] = {"copper": _copper(self._board())}
        if "drc" not in skip and not dry:
            after["drc"] = self._check("check after")
        report: Dict[str, Any] = {
            "success": done,
            "dryRun": dry,
            "message": _headline(done, dry, before, after, self.steps),
            "board": path,
            "before": before,
            "after": None if dry else after,
            "steps": self.steps,
            "seconds": round(time.monotonic() - begun),
            "backup": backup,
        }
        worse = {} if dry else _new_errors(before.get("drc"), after.get("drc"))
        if worse:
            report["newViolations"] = worse
            self.notes.append(
                "There are more violations of some types than before: see newViolations and "
                "get_drc_violations."
            )
        if worse.get("starved_thermal"):
            self.notes.append(
                "starved_thermal: tracks leave a pad too few spokes to its pour. Move a track or a "
                "via next to the pad, or give the pad a solid connection."
            )
        if backup:
            self.notes.append(f"The board as it was before this run: {backup}")
        report["notes"] = self.notes
        if not dry:
            _write_report(path, report)
        return report

    def _chain(self, skip: Any, dry: bool) -> bool:
        if "route" not in skip and not self._route(dry):
            return False
        if "cleanup" not in skip:
            tidy = {"dryRun": dry, "timeLimit": 180}
            has_tracks = any(True for _ in iter_board_items(self._board(), "GetTracks"))
            if not has_tracks:
                self.notes.append("No tracks to clean up.")
            elif not self._step("cleanup", "cleanup_short_tracks", tidy)["success"]:
                return False
        if dry:
            self.notes.append(
                "A preview stops here: zones, stitching and the check need the tracks."
            )
            return True
        if not any(not z.GetIsRuleArea() for z in iter_board_items(self._board(), "Zones")):
            self.notes.append("The board has no copper zones, so nothing was poured or stitched.")
            return True
        if not self._step("zones", "refill_zones", {})["success"]:
            return False
        if "stitching" in skip:
            return True
        if _ground_layers(self._board()) < 2:
            self.notes.append("Ground is poured on fewer than two layers: no stitching vias.")
            return True
        options = {"strategies": ["in_zones"], "verifyWithDrc": True}
        reply = self._step("stitching", "add_gnd_stitching_vias", options)
        if reply["success"]:
            self.steps[-1]["message"] = f"{len(reply.get('placed') or [])} vias added"
        else:
            self.notes.append("Stitching vias were left out; the rest of the chain went on.")
            return True
        return bool(self._step("zones again", "refill_zones", {})["success"])


def _backup(path: str) -> Optional[str]:
    folder = os.path.join(os.path.dirname(path), ".mcp-backups")
    stem = os.path.splitext(os.path.basename(path))[0]
    target = os.path.join(
        folder, f"{stem}.before-finish.{time.strftime('%Y%m%d-%H%M%S')}.kicad_pcb"
    )
    try:
        os.makedirs(folder, exist_ok=True)
        shutil.copy2(path, target)
    except OSError as exc:
        logger.warning(f"finish_layout: no backup: {exc}")
        return None
    return target


def _new_errors(
    before: Optional[Dict[str, Any]], after: Optional[Dict[str, Any]]
) -> Dict[str, Dict[str, int]]:
    if not before or not after:
        return {}
    old, new = before["byType"], after["byType"]
    return {
        kind: {"before": old.get(kind, 0), "after": count}
        for kind, count in sorted(new.items())
        if count > old.get(kind, 0)
    }


def _headline(
    done: bool,
    dry: bool,
    before: Dict[str, Any],
    after: Dict[str, Any],
    steps: List[Dict[str, Any]],
) -> str:
    if not done:
        failed = next((s for s in steps if not s["ok"]), None)
        return f"Stopped at {failed['step']}: {failed['message']}" if failed else "Stopped"
    if dry:
        return "Preview only; the board was not changed"
    text = f"{after['copper']['trackMm']} mm of track, {after['copper']['vias']} vias"
    old, new = before.get("drc"), after.get("drc")
    if old and new:
        text += (
            f"; unconnected {old['unconnected']} -> {new['unconnected']}, "
            f"errors {old['errors']} -> {new['errors']}, "
            f"warnings {old['warnings']} -> {new['warnings']}"
        )
    return text


def _write_report(path: str, report: Dict[str, Any]) -> None:
    target = os.path.splitext(path)[0] + REPORT_SUFFIX
    try:
        with open(target, "w", encoding="utf-8", newline="\n") as handle:
            json.dump(report, handle, indent=2, ensure_ascii=False)
    except OSError as exc:
        logger.warning(f"finish_layout: report not written: {exc}")
        return
    report["reportFile"] = target


def last_report(path: str) -> Dict[str, Any]:
    """The report of the last run, for a caller whose connection gave up waiting."""
    target = os.path.splitext(path)[0] + REPORT_SUFFIX
    try:
        with open(target, encoding="utf-8") as handle:
            report = json.load(handle)
    except (OSError, ValueError) as exc:
        return {
            "success": False,
            "message": "No finish_layout report for this board",
            "errorDetails": str(exc),
        }
    return {
        **report,
        "reportFile": target,
        "written": time.strftime("%Y-%m-%d %H:%M:%S", time.localtime(os.path.getmtime(target))),
    }


__all__ = ["STEPS", "finish_layout", "last_report"]
