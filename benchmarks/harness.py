"""The benchmark harness: measure a call, run a scenario, print a table."""

from __future__ import annotations

import importlib
import json
import os
import subprocess
import sys
import tempfile
import time
from pathlib import Path

import numpy as np

REPO_ROOT = Path(__file__).resolve().parents[1]
SIZES = ("tiny", "full")
WARM_REPEATS = 3


def measure(call, values, *, name="run", work=None, unit=None):
    """Time ``call()`` once cold, then three times warm, and return the last call's result.

    ``values(result)`` maps a call's result to the numbers it is judged by (a cost, a final
    state, a return): they are the scenario's values, and the three warm calls must give
    them bit for bit. They are read inside the timing, so a result computed asynchronously
    is waited for. ``work`` is the number of units one call does (steps, rollouts, ticks),
    so the rate ``work / warm_s`` is recorded in ``unit`` per second.
    """
    durations, results = [], []
    for _ in range(1 + WARM_REPEATS):
        start = time.perf_counter()
        result = call()
        numbers = values(result)
        durations.append(time.perf_counter() - start)
        results.append(numbers_of(numbers))

    # The fastest warm call: interference only adds time
    cold_s = durations[0]
    warm_s = min(durations[1:])

    timing = {
        "cold_s": cold_s,
        "warm_s": warm_s,
        "compile_s": max(cold_s - warm_s, 0.0),
        "repeats_equal": all(same_bits(results[1], r) for r in results[2:]),
    }
    if work is not None:
        timing["rate"] = work / warm_s
        timing["rate_unit"] = f"{unit}/s"
    if name in RECORD:
        raise ValueError(f"a scenario measures {name!r} once")
    RECORD[name] = timing
    for key in results[-1]:
        if key in VALUES:
            raise ValueError(f"two measures of a scenario both give the value {key!r}")
    VALUES.update(results[-1])

    return result


def run_scenario(name, size="tiny"):
    """Run one scenario at ``size`` and return its record: its timings and its values."""
    if size not in SIZES:
        raise ValueError(f"size must be one of {SIZES}, got {size!r}")
    module = importlib.import_module(f"benchmarks.scenarios.{name}")

    RECORD.clear()
    VALUES.clear()
    start = time.perf_counter()
    extra = numbers_of(module.scenario(size) or {})
    total_s = time.perf_counter() - start

    for key in extra:
        if key in VALUES:
            raise ValueError(f"a scenario returns {key!r}, a value a measure gives")
    values = {**VALUES, **extra}

    return {
        "scenario": name,
        "size": size,
        "library": str(
            Path(importlib.import_module("minilink").__file__).resolve().parents[1]
        ),
        "total_s": total_s,
        "timings": dict(RECORD),
        "values": values,
    }


def run_in_process(name, size="tiny", *, library_root=None, timeout=1800):
    """Run one scenario in a fresh Python process and return its record.

    A fresh process makes the cold call cold. ``library_root`` is the checkout whose
    ``minilink`` the scenario imports (another commit's worktree); the scenario itself
    is always this checkout's. A scenario that raises or runs out of time returns a
    record with its ``error``.
    """
    env = {**os.environ, "MINILINK_HEADLESS": "1", "MPLBACKEND": "Agg"}
    with tempfile.TemporaryDirectory() as scratch:
        # The process starts in the import root: -m puts its own folder first on the
        # path, ahead of PYTHONPATH, so it would import another folder's minilink
        root = import_root(scratch, library_root)
        env["PYTHONPATH"] = os.pathsep.join([str(root), env.get("PYTHONPATH", "")])
        out = Path(scratch) / "record.json"
        command = [sys.executable, "-m", "benchmarks.harness", name, size, str(out)]
        try:
            done = subprocess.run(
                command,
                cwd=root,
                env=env,
                capture_output=True,
                text=True,
                timeout=timeout,
            )
        except subprocess.TimeoutExpired:
            return failed_record(name, size, f"over its {timeout} s limit")
        if done.returncode != 0 or not out.exists():
            return failed_record(name, size, last_lines(done.stderr))
        return json.loads(out.read_text(encoding="utf-8"))


def report(scenario):
    """Run a scenario from its own file and print its numbers beside the known hosts'.

    The size is ``full`` unless ``--size tiny`` is given on the command line.
    """
    # Lazy import: the gate reads the baselines, the scenario files only the harness
    from benchmarks.gate import (
        environment_changes,
        judge,
        load_baseline,
        print_verdicts,
    )
    from benchmarks.host import host_record

    size = "tiny" if "--size" in sys.argv and "tiny" in sys.argv else "full"
    name = Path(sys.modules[scenario.__module__].__file__).stem
    host = host_record()
    host_id = host["host_id"]
    print(f"host: {host_id}")
    baseline = load_baseline(host_id)
    changed = bool(baseline and environment_changes(host, baseline.get("host", {})))
    if changed:
        print("environment: changed since the baseline, times are printed, not gated")

    record = run_scenario(name, size)
    print_verdicts(record, judge(record, host_id, environment_changed=changed))


def timed(call, repeats=WARM_REPEATS):
    """Call ``call()`` once cold and ``repeats`` times warm: the last result and the seconds.

    Returns ``(result, cold_s, warm_s)``, the warm time the fastest of the warm calls.
    """
    durations = []
    for _ in range(1 + repeats):
        start = time.perf_counter()
        result = call()
        durations.append(time.perf_counter() - start)
    return result, durations[0], min(durations[1:])


def table(rows, run, *, title, save=None):
    """Run every row and print one table of what each run gives.

    ``rows`` maps a row's label to its options; ``run(options)`` returns the row's cells,
    a dict from a column's label to a number or a text. The columns are the labels in the
    order they first appear, a ``failed`` column last: a row whose run raises shows its error
    there and the table goes on. With ``save``, the table is also written as Markdown
    and JSON next to that path.
    """
    cells = {}
    for label, options in rows.items():
        print(f"  {label} ...", flush=True)
        try:
            cells[label] = dict(run(options))
        except (
            Exception
        ) as error:  # a failing option is a row, not the end of the table
            cells[label] = {"failed": f"{type(error).__name__}: {error}"[:80]}

    columns = list(dict.fromkeys(c for row in cells.values() for c in row))
    columns.sort(key=lambda c: c == "failed")  # the failures last
    text = markdown_table(title, cells, columns)
    print(text)
    if save is not None:
        save = Path(save)
        save.parent.mkdir(parents=True, exist_ok=True)
        save.with_suffix(".md").write_text(text + "\n", encoding="utf-8")
        save.with_suffix(".json").write_text(
            json.dumps(cells, indent=2, default=str) + "\n", encoding="utf-8"
        )
    return cells


# The twelve scenarios, in the order of the plan's table
SCENARIOS = (
    "simulation_racecar_loop",
    "simulation_batch_family",
    "compile_dense_diagram",
    "trajopt_cartpole_collocation",
    "trajopt_pendulum_shooting",
    "mpc_racecar",
    "mppi_racecar",
    "value_iteration_pendulum",
    "ppo_drone",
    "dynamics_ur5_arm",
    "gradient_pid_autotuning",
    "evaluation_cartpole_lqg",
)


###############################################################################
# Internal machinery
###############################################################################

# The timings of the scenario being run, by the name given to ``measure``, and its values
RECORD = {}
VALUES = {}


def import_root(scratch, library_root):
    """The folder to import from: this checkout, or one whose ``minilink`` is another's.

    For another commit, ``scratch`` gets two links, ``benchmarks`` to this checkout's and
    ``minilink`` to the other's, so the same scenario runs on the other library.
    """
    if library_root is None:
        return REPO_ROOT
    root = Path(scratch) / "root"
    root.mkdir()
    (root / "benchmarks").symlink_to(REPO_ROOT / "benchmarks", target_is_directory=True)
    (root / "minilink").symlink_to(
        Path(library_root) / "minilink", target_is_directory=True
    )
    return root


def failed_record(name, size, error):
    return {"scenario": name, "size": size, "error": error, "timings": {}, "values": {}}


def last_lines(text, n=15):
    return "\n".join(text.strip().splitlines()[-n:])


def numbers_of(values):
    """The values as plain floats and nested lists, so they compare and save as JSON."""
    out = {}
    for key, value in values.items():
        array = np.asarray(value, dtype=float)
        out[key] = float(array) if array.ndim == 0 else array.tolist()
    return out


def same_bits(a, b):
    """Whether two records of values are equal bit for bit (NaN equal to NaN)."""
    if a.keys() != b.keys():
        return False
    return all(
        np.array_equal(np.asarray(a[k]), np.asarray(b[k]), equal_nan=True) for k in a
    )


def markdown_table(title, cells, columns):
    """A Markdown table of ``cells[row][column]``, numbers to four significant digits."""
    header = ["", *columns]
    lines = [
        f"### {title}",
        "",
        "| " + " | ".join(header) + " |",
        "|" + " --- |" * len(header),
    ]
    for row, values in cells.items():
        text = [format_cell(values.get(c, "")) for c in columns]
        lines.append("| " + " | ".join([row, *text]) + " |")
    return "\n".join(lines)


def format_cell(value):
    if isinstance(value, (bool, np.bool_)):
        return "yes" if value else "no"
    if isinstance(value, (int, float, np.floating, np.integer)):
        return f"{float(value):.4g}"
    return str(value)


if __name__ == "__main__":
    # A fresh process for one scenario: python -m benchmarks.harness NAME SIZE OUT. The
    # scenario records into the imported module, not into this copy run as __main__
    from benchmarks import harness

    name, size, out = sys.argv[1:4]
    record = harness.run_scenario(name, size)
    Path(out).write_text(json.dumps(record), encoding="utf-8")
