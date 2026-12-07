"""
An A/B timing of the long algorithms on two trees, the two sides alternated.

Each case of ``core_capture.py`` runs in a fresh process, twice: the first call is the cold
time (imports aside, JAX compilation included), the second the warm time. The rounds
alternate the two trees, the order flipped each round, and the report gives each side's
median and the ratio branch / base.

    MINILINK_HEADLESS=1 python benchmarks/manual/core_speed.py \
        --base ../base --branch . --rounds 5 --cases trajopt value_iteration
"""

import argparse
import json
import os
import statistics
import subprocess
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent


def time_one(name):
    """Run one case twice in this process: ``{"cold": s, "warm": s}``."""
    import warnings

    warnings.filterwarnings("ignore")
    sys.path.insert(0, str(HERE))
    import core_capture

    from minilink.core.backends import configure_jax

    configure_jax(enable_x64=True)
    times = {}
    for label in ("cold", "warm"):
        start = time.perf_counter()
        core_capture.CASES[name]()
        times[label] = time.perf_counter() - start
    print("TIMES " + json.dumps(times), flush=True)


def run_side(root, name):
    env = dict(os.environ, PYTHONPATH=str(Path(root).resolve()), MINILINK_HEADLESS="1")
    env.setdefault("MPLBACKEND", "Agg")
    done = subprocess.run(
        [sys.executable, __file__, "--one", name],
        env=env,
        cwd="/tmp",
        capture_output=True,
        text=True,
        check=False,
    )
    for line in done.stdout.splitlines():
        if line.startswith("TIMES "):
            return json.loads(line[6:])
    raise RuntimeError(f"{name} on {root} failed:\n{done.stderr[-2000:]}")


def ab(base, branch, names, rounds):
    report = {}
    for name in names:
        samples = {"base": [], "branch": []}
        for k in range(rounds):
            order = (("base", base), ("branch", branch))
            for side, root in order if k % 2 == 0 else order[::-1]:
                samples[side].append(run_side(root, name))
        row = {}
        for label in ("cold", "warm"):
            b = statistics.median(s[label] for s in samples["base"])
            r = statistics.median(s[label] for s in samples["branch"])
            row[label] = {"base": b, "branch": r, "ratio": r / b}
        report[name] = row
        print(
            f"{name:20s} cold {row['cold']['base']:8.2f} -> {row['cold']['branch']:8.2f} s "
            f"({row['cold']['ratio']:5.3f})   warm {row['warm']['base']:8.2f} -> "
            f"{row['warm']['branch']:8.2f} s ({row['warm']['ratio']:5.3f})",
            flush=True,
        )
    return report


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[1])
    parser.add_argument("--base")
    parser.add_argument("--branch", default=".")
    parser.add_argument("--cases", nargs="*")
    parser.add_argument("--rounds", type=int, default=5)
    parser.add_argument("--json")
    parser.add_argument("--one")
    args = parser.parse_args()
    if args.one:
        time_one(args.one)
    else:
        sys.path.insert(0, str(HERE))
        import core_capture

        names = args.cases or list(core_capture.CASES)
        result = ab(args.base, args.branch, names, args.rounds)
        if args.json:
            Path(args.json).write_text(json.dumps(result, indent=1))
