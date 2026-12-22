"""The fast level: lint, format, the tests without the slow ones: about a minute. Open and Run."""

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))

from tests.run.__main__ import main  # noqa: E402

if __name__ == "__main__":
    sys.exit(main(["fast"]))
