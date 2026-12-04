"""A pytest plugin that activates the integrated prototype before any test module imports minilink.

    pytest -p integrated_plugin ...   (this folder on PYTHONPATH)
"""

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "integrated"))

import integrated.activate  # noqa: E402

integrated.activate.install()
