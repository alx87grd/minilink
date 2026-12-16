"""The long level: the medium level, then the slow tests, the scenarios at full with a saved report, every example and every notebook: an hour or more. Open and Run."""

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))

from tests.run.__main__ import main  # noqa: E402

if __name__ == "__main__":
    sys.exit(main(["long"]))
