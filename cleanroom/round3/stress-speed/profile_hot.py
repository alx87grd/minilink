"""Profile one bench of bench_hot.py, or one script, on either side: where the time goes.

    MINILINK_HEADLESS=1 MPLBACKEND=Agg PYTHONPATH=$PWD taskset -c 2,3 \
        python cleanroom/round3/stress-speed/profile_hot.py <bench name | script path> [--integrated] [--warm]

A bench is profiled on its cold call (``--warm``: one call after the cold one); a script (a path
ending in .py or .ipynb, run as stage C3's run_case.py runs it) as a whole. Prints the 30 functions
of the largest cumulative time and the 30 of the largest own time, the path shortened to the
package; the output goes to profiles/<name>.<side>.txt.
"""

import cProfile
import io
import pstats
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import bench_hot  # noqa: E402 - activates the side asked

OUT = HERE / "profiles"


def main():
    target = sys.argv[1]
    side = "integrated" if bench_hot.INTEGRATED else "today"
    profile = cProfile.Profile()
    if target.endswith((".py", ".ipynb")):
        sys.path.insert(0, str(HERE.parent / "integrate-sweep"))
        import run_case

        run_case.headless_live_sessions()
        path = Path(target).resolve()
        name = path.stem
        profile.enable()
        if path.suffix == ".ipynb":
            run_case.run_notebook(path, {"__name__": "__main__", "__file__": str(path)})
        else:
            import os
            import runpy

            os.chdir(path.parent)
            sys.path.insert(0, str(path.parent))
            runpy.run_path(str(path), run_name="__main__")
        profile.disable()
    else:
        name = target + (".warm" if "--warm" in sys.argv else "")
        run, _, _ = bench_hot.BENCHES[target]()
        if "--warm" in sys.argv:
            run()
        profile.enable()
        run()
        profile.disable()

    text = io.StringIO()
    stats = pstats.Stats(profile, stream=text)
    stats.sort_stats("cumulative").print_stats(30)
    stats.sort_stats("tottime").print_stats(30)
    lines = [shorten(line) for line in text.getvalue().splitlines()]
    OUT.mkdir(exist_ok=True)
    (OUT / f"{name}.{side}.txt").write_text("\n".join(lines) + "\n")
    print("\n".join(lines[:80]))


def shorten(line):
    for marker in ("/site-packages/", "/r3-stress-speed/", "/lib/python3.13/"):
        if marker in line:
            head, _, tail = line.partition(" ")
            line = line.replace(line[line.find("/"):line.find(marker) + len(marker)], "")
    return line[:200]


if __name__ == "__main__":
    main()
