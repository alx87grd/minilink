"""jaxnet's demos/trawl.py, run as its test runs it (tests/headless.py: run_demo, tf=0.1), unchanged."""

import os
import sys

sys.path.insert(0, os.path.join(os.environ["EXPORTS"], "jaxnet", "tests"))
from headless import run_demo  # noqa: E402

globals().update(run_demo("trawl", tf=0.1, inputs=None))
