"""jaxnet's demos/femnet_dynamic.py, run as its test runs it (tests/headless.py: run_demo, tf=1.0), unchanged."""

import os
import sys

sys.path.insert(0, os.path.join(os.environ["EXPORTS"], "jaxnet", "tests"))
from headless import run_demo  # noqa: E402

globals().update(run_demo("femnet_dynamic", tf=1.0, inputs=None))
