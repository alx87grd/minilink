"""Run a level of checks: ``python -m tests.run fast|medium|long``, or one CI job's.

python -m tests.run fast                    lint, format, the tests (about a minute)
python -m tests.run medium --against dev    and the scenarios against dev, the examples,
                                            the notebooks, the docs
python -m tests.run long                    and the slow tests, the full scenarios,
                                            every example and notebook
python -m tests.run --job fast-basic --ci   exactly one CI job's checks
"""

from __future__ import annotations

import argparse
import os
import subprocess
import sys
import time
from pathlib import Path

from tests.run.levels import LEVELS, checks_of, ci_jobs

REPO_ROOT = Path(__file__).resolve().parents[2]


def main(argv=None):
    args = parser().parse_args(argv)
    if (args.level is None) == (args.job is None):
        print("give a level (fast, medium, long) or --job, not both")
        return 2
    if args.job is not None and args.job not in ci_jobs():
        print(f"no job {args.job!r}; the jobs: {', '.join(ci_jobs())}")
        return 2

    checks = checks_of(args.level, args.job)
    results = []
    for check in checks:
        code, seconds = run(check, args)
        results.append((check.name, code, seconds))
        if code != 0 and not args.keep_going:
            break

    print_summary(results, len(checks))
    return 0 if all(code == 0 for _, code, _ in results) else 1


def run(check, args):
    """Run one check from the repository's root, headless; return its exit code and time."""
    command = list(check.command)
    if command[0] == "python":
        command[0] = sys.executable
    if args.ci:
        command += [os.path.expandvars(a) for a in check.ci_extra]
    if check.against and args.against:
        command += ["--against", args.against]

    env = {
        **os.environ,
        "PYTHONPATH": str(REPO_ROOT),
        "MINILINK_HEADLESS": "1",
        "MPLBACKEND": "Agg",
        "SDL_VIDEODRIVER": "dummy",
        **check.env,
    }
    print(f"\n[{check.level}] {check.name}: {' '.join(command)}", flush=True)
    start = time.perf_counter()
    code = subprocess.call(command, cwd=REPO_ROOT, env=env)
    return code, time.perf_counter() - start


def print_summary(results, n_checks):
    print("\n" + "-" * 60)
    for name, code, seconds in results:
        print(f"  {'pass' if code == 0 else 'FAIL':<5} {name:<28} {seconds:7.1f} s")
    if len(results) < n_checks:
        print(
            f"  stopped: {n_checks - len(results)} checks not run (--keep-going runs them)"
        )


def parser():
    top = argparse.ArgumentParser(
        prog="python -m tests.run",
        description=__doc__,
        formatter_class=argparse.RawDescriptionHelpFormatter,
    )
    top.add_argument("level", nargs="?", choices=LEVELS)
    top.add_argument("--job", help="run exactly the checks of this CI job")
    top.add_argument(
        "--against", help="the commit the scenarios compare their times with"
    )
    top.add_argument("--ci", action="store_true", help="add the checks' CI arguments")
    top.add_argument(
        "--keep-going", action="store_true", help="run every check after a failure"
    )
    return top


if __name__ == "__main__":
    sys.exit(main())
