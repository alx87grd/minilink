"""jaxnet's demos/femnet_static.py, run as its test runs it (tests/headless.py: run_demo, tf=None), unchanged."""

import os
import sys

sys.path.insert(0, os.path.join(os.environ["EXPORTS"], "jaxnet", "tests"))
from headless import run_demo  # noqa: E402

globals().update(run_demo("femnet_static", tf=None, inputs=None))
