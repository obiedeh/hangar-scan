"""Tracked prose must not hold home directories, LAN addresses or names of
coding assistants, must not carry em dashes, and must not hold handoff notes.

The rules come from the repository's engineering rules: evidence names a board
(``jetson-agx-thor``, ``rtx-5090-workstation``), never a hostname; commands
are written against ``~``; session handoff notes live outside the repository.
Measured records (JSON, CSV, JSONL) are not rewritten and are not scanned.
"""

from __future__ import annotations

import re
import subprocess
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
PROSE_SUFFIXES = {".md", ".html", ".rst", ".txt", ".log"}
MARKDOWN_SUFFIXES = {".md"}

HOME_PATHS = re.compile(r"/home/[a-z][a-z0-9_-]*/")
LAN_ADDRESSES = re.compile(r"\b(192\.168|172\.(1[6-9]|2[0-9]|3[01]))\.\d{1,3}\.\d{1,3}\b")
ASSISTANT_NAMES = re.compile(
    r"\b(claude|codex|chatgpt|anthropic|co-authored-by)\b|generated with|claude-session",
    re.IGNORECASE,
)
EM_DASH = "—"
HANDOFF_NAMES = re.compile(r"(^|/)(HANDOFF[^/]*\.md|handoff-[^/]*\.md)$")


def _tracked() -> list[Path]:
    try:
        out = subprocess.run(
            ["git", "ls-files", "-z"], cwd=ROOT, check=True, capture_output=True
        )
    except (OSError, subprocess.CalledProcessError):
        pytest.skip("not a git checkout")
    return [ROOT / p for p in out.stdout.decode().split("\0") if p]


def _prose() -> list[Path]:
    return [p for p in _tracked() if p.suffix.lower() in PROSE_SUFFIXES]


def _offenders(pattern: re.Pattern[str], files: list[Path]) -> list[str]:
    hits: list[str] = []
    for path in files:
        try:
            text = path.read_text(encoding="utf-8", errors="replace")
        except OSError:
            continue
        for number, line in enumerate(text.splitlines(), start=1):
            if pattern.search(line):
                hits.append(f"{path.relative_to(ROOT)}:{number}: {line.strip()[:120]}")
    return hits



def test_prose_has_no_home_directories():
    assert _offenders(HOME_PATHS, _prose()) == []


def test_prose_has_no_lan_addresses():
    assert _offenders(LAN_ADDRESSES, _prose()) == []


def test_prose_has_no_assistant_attribution():
    assert _offenders(ASSISTANT_NAMES, _prose()) == []


def test_markdown_has_no_em_dashes():
    files = [p for p in _tracked() if p.suffix.lower() in MARKDOWN_SUFFIXES]
    assert _offenders(re.compile(EM_DASH), files) == []


def test_no_handoff_notes_are_tracked():
    tracked = [str(p.relative_to(ROOT)) for p in _tracked()]
    assert [p for p in tracked if HANDOFF_NAMES.search(p)] == []
