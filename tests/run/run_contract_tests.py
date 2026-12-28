"""Contract tests — library API and behavior (pytest).

**Human (IDE):** open this file and click **Run** — no terminal needed.

One package only: put its folder in ``EXTRA_ARGS``.
"""

from __future__ import annotations

import sys
from pathlib import Path

_ROOT = Path(__file__).resolve().parents[2]
_CHECKS = Path(__file__).resolve().parent
for path in (_ROOT, _CHECKS):
    if str(path) not in sys.path:
        sys.path.insert(0, str(path))

import _common  # noqa: E402

# --- optional IDE toggles (defaults are fine for daily use) ---
HEADLESS_PYGAME = False  # True → SDL_VIDEODRIVER=dummy for pygame tests
MARKER = None  # e.g. "not jax" for the tests of the NumPy side
EXTRA_ARGS: list[str] = []  # e.g. ["tests/planning"] for one package


def main() -> int:
    return _common.run_pytest(
        EXTRA_ARGS or None,
        marker=MARKER,
        headless_pygame=HEADLESS_PYGAME,
    )


if __name__ == "__main__":
    raise SystemExit(main())
