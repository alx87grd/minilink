"""The medium level: the fast level, then the scenarios at tiny, the flagship examples, the tutorial notebooks and the docs: a few minutes. Open and Run."""

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))

from tests.run.__main__ import main  # noqa: E402

# The commit the scenarios' times are compared with; None compares them with this host's baseline
AGAINST = None

if __name__ == "__main__":
    sys.exit(main(["medium"] + (["--against", AGAINST] if AGAINST else [])))
