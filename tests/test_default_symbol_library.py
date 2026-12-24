"""create_symbol without a libraryPath writes to KICAD_SYMBOL_LIBRARY."""

import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "python"))

from commands.symbol_creator import (  # noqa: E402
    SYMBOL_LIBRARY_ENV,
    SymbolCreator,
    default_symbol_library,
)

LIB = """(kicad_symbol_lib
\t(version 20251024)
\t(generator "test")
\t(generator_version "10.0")
\t(symbol "OLD"
\t\t(property "Reference" "U" (at 0 0 0))
\t)
)
"""
PIN = {"name": "VCC", "number": "1", "type": "power_in", "at": {"x": 0, "y": 0, "angle": 0}}


@pytest.fixture
def lib(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> Path:
    path = tmp_path / "symbol.kicad_sym"
    path.write_text(LIB, encoding="utf-8")
    monkeypatch.setenv(SYMBOL_LIBRARY_ENV, str(path))
    return path


def test_default_library_is_used(lib: Path) -> None:
    result = SymbolCreator().create_symbol(library_path="", name="NEW", pins=[PIN])
    assert result["success"] and result["library_path"] == str(lib)
    text = lib.read_text(encoding="utf-8")
    assert '(symbol "OLD"' in text and '(symbol "NEW"' in text


def test_explicit_path_wins(lib: Path, tmp_path: Path) -> None:
    other = tmp_path / "other.kicad_sym"
    assert SymbolCreator().create_symbol(library_path=str(other), name="NEW")["success"]
    assert '(symbol "NEW"' in other.read_text(encoding="utf-8")
    assert lib.read_text(encoding="utf-8") == LIB


def test_existing_symbol_is_not_replaced(lib: Path) -> None:
    assert not SymbolCreator().create_symbol(library_path="", name="OLD")["success"]
    assert lib.read_text(encoding="utf-8") == LIB


def test_dotenv_is_read_and_environment_wins(
    lib: Path, tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    other = tmp_path / "from_env_file.kicad_sym"
    other.write_text(LIB, encoding="utf-8")
    env = tmp_path / ".env"
    env.write_text(f"{SYMBOL_LIBRARY_ENV}={other}\n", encoding="utf-8")
    assert default_symbol_library(env) == lib
    monkeypatch.delenv(SYMBOL_LIBRARY_ENV)
    assert default_symbol_library(env) == other


def test_unset_or_missing_library_is_an_error(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    monkeypatch.delenv(SYMBOL_LIBRARY_ENV, raising=False)
    with pytest.raises(ValueError, match="not set"):
        default_symbol_library(tmp_path / "none.env")
    missing = tmp_path / "typo.kicad_sym"
    monkeypatch.setenv(SYMBOL_LIBRARY_ENV, str(missing))
    with pytest.raises(ValueError, match="existing"):
        SymbolCreator().create_symbol(library_path="", name="NEW")
    assert not missing.exists()
