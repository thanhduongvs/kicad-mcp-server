"""Run KiCad 11's headless IPC server (``kicad-cli api-server``) for one board.

The server works on a private copy of the board and its project. It would otherwise
hold KiCad's lock file in the user's folder and rewrite the ``.kicad_pro`` on every
save; with a copy, only the board file the caller saves is ever written.
"""

from __future__ import annotations

import logging
import os
import shutil
import subprocess
import sys
import tempfile
import time
import weakref
from functools import lru_cache
from pathlib import Path
from typing import Any, Optional

from kipy.proto.board.board_types_pb2 import Via
from utils.kicad_cli import resolve_kicad_cli
from utils.subprocess_flags import windows_no_console_flags

logger = logging.getLogger("kicad_interface")

READY_TIMEOUT_S = 30.0
REQUEST_TIMEOUT_MS = 180_000
# Files next to the board that change what KiCad answers (rules, net classes, fills).
PROJECT_FILES = (".kicad_pro", ".kicad_dru")

# Runs the server and ends it when this process goes away, however it goes away: the
# pipe on stdin closes with us. A plain child would outlive a killed MCP server.
_KEEPER = (
    "import subprocess,sys,threading\n"
    "p=subprocess.Popen(sys.argv[1:],stdin=subprocess.DEVNULL)\n"
    "threading.Thread(target=lambda:(sys.stdin.read(),p.terminate()),daemon=True).start()\n"
    "sys.exit(p.wait())\n"
)


class ServerError(RuntimeError):
    """The headless KiCad server could not be started or has stopped."""


@lru_cache(maxsize=4)
def _cli_major(cli: str) -> int:
    try:
        out = subprocess.run(
            [cli, "version"],
            capture_output=True,
            text=True,
            timeout=30,
            stdin=subprocess.DEVNULL,
            creationflags=windows_no_console_flags(),
        ).stdout
        return int(out.strip().split(".")[0])
    except (OSError, ValueError, subprocess.SubprocessError) as exc:
        logger.debug(f"Could not read the version of {cli}: {exc}")
        return 0


def headless_cli() -> Optional[str]:
    """The kicad-cli that can serve boards without a window (KiCad 11 or later), or None."""
    cli = resolve_kicad_cli()
    if not cli or _cli_major(cli) < 11:
        return None
    if "is_free" not in Via.DESCRIPTOR.fields_by_name:
        # It would drop that flag, and KiCad then moves a lone via to the net it touches.
        logger.error("KiCad %s needs kicad-python 0.9.3 or later", _cli_major(cli))
        return None
    return cli


def _stop(process: Any, folder: str) -> None:
    try:
        process.stdin.close()
        process.wait(timeout=5)
    except Exception:
        process.kill()
    shutil.rmtree(folder, ignore_errors=True)


class HeadlessServer:
    """One ``kicad-cli api-server`` with a board in a private folder."""

    def __init__(self, cli: str, name: str) -> None:
        self.cli = cli
        self.folder = Path(tempfile.mkdtemp(prefix="kicad-mcp-"))
        self.board_file = self.folder / name
        self.kicad: Any = None
        self._stopper: Any = None

    def start(self) -> Any:
        """Start on ``board_file`` and return the kipy connection."""
        from kipy import KiCad

        # Socket paths are limited to about 100 characters, so it gets its own short folder
        # name; Windows named pipes take the same text.
        socket = str(self.folder / "s")
        Path(socket).unlink(missing_ok=True)
        command = [self.cli, "api-server", "--socket", socket, str(self.board_file)]
        process = subprocess.Popen(
            [sys.executable, "-c", _KEEPER, *command],
            stdin=subprocess.PIPE,
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
            creationflags=windows_no_console_flags(),
        )
        self._stopper = weakref.finalize(self, _stop, process, str(self.folder))
        self._process = process
        end, error = time.monotonic() + READY_TIMEOUT_S, "no answer"
        while time.monotonic() < end and process.poll() is None:
            try:
                kicad = KiCad(socket_path=f"ipc://{socket}", timeout_ms=REQUEST_TIMEOUT_MS)
                if kicad.get_open_documents(3):  # DOCTYPE_PCB: the board is loaded too
                    self.kicad = kicad
                    return kicad
                error = "the board is not open in the server"
            except Exception as exc:  # not listening yet
                error = str(exc)
            time.sleep(0.03)
        self.stop()
        raise ServerError(f"KiCad's headless server did not open {self.board_file.name}: {error}")

    @property
    def alive(self) -> bool:
        return self.kicad is not None and self._process.poll() is None

    def restart(self) -> Any:
        """Start again on the same folder, so a changed project file is read."""
        if self._stopper is not None and self._stopper.detach():
            self._process.stdin.close()
            try:
                self._process.wait(timeout=5)
            except subprocess.TimeoutExpired:
                self._process.kill()
        for lock in self.folder.glob("~*.lck"):
            lock.unlink(missing_ok=True)
        return self.start()

    def stop(self) -> None:
        self.kicad = None
        if self._stopper is not None:
            self._stopper()

    def take_project(self, board_path: str) -> None:
        """Copy the project files of ``board_path`` next to the private board."""
        for suffix in PROJECT_FILES:
            source = Path(board_path).with_suffix(suffix)
            target = self.board_file.with_suffix(suffix)
            if source.is_file():
                shutil.copyfile(source, target)
            else:
                target.unlink(missing_ok=True)


def project_stamp(board_path: str) -> Any:
    """Changes when a project file next to the board changes."""
    stamp = []
    for suffix in PROJECT_FILES:
        try:
            info = os.stat(Path(board_path).with_suffix(suffix))
            stamp.append((info.st_mtime_ns, info.st_size))
        except OSError:
            stamp.append(None)
    return tuple(stamp)
