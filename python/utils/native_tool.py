"""Compile the small C programs in ``python/native`` on first use."""

import hashlib
import logging
import os
import shutil
import subprocess
import tempfile
from pathlib import Path
from typing import Optional, Tuple

from utils.subprocess_flags import windows_no_console_flags

logger = logging.getLogger("kicad_interface")

SOURCES = Path(__file__).resolve().parent.parent / "native"


def _cache_dir() -> Path:
    return Path(os.environ.get("KICAD_MCP_CACHE", Path.home() / ".kicad-mcp")) / "bin"


def native_tool(name: str) -> Tuple[Optional[str], str]:
    """Path of the compiled program, or None and what the user can do about it.

    The binary is named after the hash of its source, so an updated source is
    compiled again and an old binary is never run by mistake.
    """
    source = SOURCES / f"{name}.c"
    try:
        digest = hashlib.sha256(source.read_bytes()).hexdigest()[:12]
    except OSError as exc:
        return None, f"{source.name} is missing from the installation: {exc}"
    target = _cache_dir() / f"{name}-{digest}{'.exe' if os.name == 'nt' else ''}"
    if target.is_file() and os.access(target, os.X_OK):
        return str(target), ""
    compiler = next((c for c in ("cc", "gcc", "clang") if shutil.which(c)), None)
    if compiler is None:
        return None, "No C compiler found. On Ubuntu: sudo apt install gcc"
    try:
        target.parent.mkdir(parents=True, exist_ok=True)
        with tempfile.TemporaryDirectory(dir=target.parent) as tmp:
            built = Path(tmp) / target.name
            for flags in (["-O3", "-march=native"], ["-O2"]):
                run = subprocess.run(
                    [compiler, *flags, "-o", str(built), str(source), "-lm"],
                    capture_output=True,
                    text=True,
                    stdin=subprocess.DEVNULL,
                    timeout=120,
                    creationflags=windows_no_console_flags(),
                )
                if run.returncode == 0:
                    os.replace(built, target)
                    logger.info(f"Compiled {source.name} with {compiler}")
                    return str(target), ""
    except (OSError, subprocess.SubprocessError) as exc:
        return None, f"Could not compile {source.name}: {exc}"
    return None, f"Could not compile {source.name}: {run.stderr.strip()[:600]}"
