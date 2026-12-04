"""Profile one case on either side: the 25 functions of the largest cumulative time.

    MINILINK_HEADLESS=1 MPLBACKEND=Agg PYTHONPATH=$PWD:$EXPORTS/jaxnet \
        python cleanroom/round3/integrate-sweep/profile_case.py <script> [--integrated]
"""

import cProfile
import io
import os
import pstats
import runpy
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]


def main():
    path = Path(sys.argv[1]).resolve()
    if "--integrated" in sys.argv:
        sys.path.insert(0, str(ROOT / "cleanroom" / "integrated"))
        import integrated.activate as activate

        activate.install()
    os.chdir(path.parent)
    sys.path.insert(0, str(path.parent))
    profile = cProfile.Profile()
    profile.enable()
    runpy.run_path(str(path), run_name="__main__")
    profile.disable()
    out = io.StringIO()
    pstats.Stats(profile, stream=out).sort_stats("cumulative").print_stats(25)
    print("\n".join(line[:180] for line in out.getvalue().splitlines()))


if __name__ == "__main__":
    main()
