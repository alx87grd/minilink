"""Run a script with the integrated prototype activated first: ``python activate_run.py <script> [args...]``.

The script's own ``sys.argv`` is ``[script, args...]``; it runs as ``__main__`` from its folder's path.
"""

import runpy
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / "cleanroom" / "integrated"))

import integrated.activate  # noqa: E402

integrated.activate.install()

script = sys.argv[1]
sys.argv = sys.argv[1:]
sys.path.insert(0, str(Path(script).resolve().parent))
runpy.run_path(script, run_name="__main__")
