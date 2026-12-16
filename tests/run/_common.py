"""Shared plumbing for ``tests/run/`` IDE-click-run launchers."""

from __future__ import annotations

import os
import subprocess
import sys
from pathlib import Path

from tests.run.levels import CHECKS

REPO_ROOT = Path(__file__).resolve().parents[2]


def repo_env(*, headless_pygame: bool = False) -> dict[str, str]:
    env = {**os.environ, "PYTHONPATH": str(REPO_ROOT)}
    if headless_pygame:
        env["SDL_VIDEODRIVER"] = "dummy"
    return env


def run_command(cmd: list[str], *, headless_pygame: bool = False) -> int:
    print(f"[minilink] cwd={REPO_ROOT}")
    print(f"[minilink] {' '.join(cmd)}")
    return subprocess.call(
        cmd, cwd=REPO_ROOT, env=repo_env(headless_pygame=headless_pygame)
    )


def run_pytest(
    extra_args: list[str] | None = None,
    *,
    marker: str | None = None,
    headless_pygame: bool = False,
) -> int:
    cmd = [sys.executable, "-m", "pytest"]
    if marker:
        cmd.extend(["-m", marker])
    if extra_args:
        cmd.extend(extra_args)
    return run_command(cmd, headless_pygame=headless_pygame)


def run_ruff_check() -> int:
    return run_command([sys.executable, "-m", "ruff", "check", "."])


def run_ruff_format_check() -> int:
    return run_command([sys.executable, "-m", "ruff", "format", "--check", "."])


def run_regression(*, against: str | None = None) -> int:
    """The levels' scenarios check; ``against`` a commit, the change against it as in CI."""
    scenarios = next(check for check in CHECKS if check.name == "scenarios")
    cmd = [sys.executable, *scenarios.command[1:]]
    if against:
        cmd.extend(["--against", against])
    return run_command(cmd)


def run_demo_check_script(relative_path: str, args: list[str] | None = None) -> int:
    cmd = [sys.executable, str(REPO_ROOT / relative_path), *(args or [])]
    return run_command(cmd)
