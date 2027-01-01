"""The demo runners of ``tests/demo_checks``, run as a user would: each must exit 0."""

import subprocess
import sys
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[2]


@pytest.mark.parametrize(
    "command",
    [
        ("run_catalog_checks.py", "--fast"),
        ("run_flagship_graphics.py",),
        pytest.param(("run_flagship_demos.py",), marks=pytest.mark.slow),
    ],
    ids=["catalog", "graphics", "flagship demos"],
)
def test_a_demo_runner_passes(command):
    script, *options = command

    result = subprocess.run(
        [sys.executable, str(REPO / "tests/demo_checks" / script), *options],
        cwd=REPO,
        capture_output=True,
        text=True,
    )

    assert result.returncode == 0, result.stdout[-3000:] + result.stderr[-3000:]
