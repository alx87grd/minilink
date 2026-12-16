"""Regression gates: the benchmark scenarios at tiny, their values and their times. Open and Run.

Pass or fail against the committed values (``benchmarks/values.json``) and, with
``AGAINST``, the warm times against another commit. Run after compile, Simulator,
trajectory optimization, MPC or value-iteration changes.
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

# None: the times against this host's baseline; "dev": against dev, as CI does
AGAINST = None


def main() -> int:
    return _common.run_regression(against=AGAINST)


if __name__ == "__main__":
    raise SystemExit(main())
