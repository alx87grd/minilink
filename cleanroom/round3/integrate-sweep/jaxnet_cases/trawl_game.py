"""jaxnet's demos/trawl_game.py, run as its test runs it (tests/headless.py: run_demo, tf=0.5), unchanged."""

import os
import sys

sys.path.insert(0, os.path.join(os.environ["EXPORTS"], "jaxnet", "tests"))
from headless import run_demo  # noqa: E402

globals().update(run_demo("trawl_game", tf=0.5, inputs={'thrust': 25.0}))
