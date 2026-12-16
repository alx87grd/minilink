"""The benchmarks' command line: check, report, compare.

python -m benchmarks check                      every scenario, tiny, gated
python -m benchmarks check mpc_racecar --size full
python -m benchmarks check --against dev        this checkout against another commit
python -m benchmarks report --host mac_m3       every scenario, full, saved by date, host, commit
python -m benchmarks compare ode_solvers        one comparison's table
"""

from __future__ import annotations

import argparse
import contextlib
import json
import subprocess
import sys
import tempfile
from pathlib import Path

from benchmarks import gate
from benchmarks.harness import REPO_ROOT, SCENARIOS, run_in_process
from benchmarks.host import host_record

REPORTS_DIR = Path(__file__).resolve().parent / "reports"
COMPARISONS_DIR = Path(__file__).resolve().parent / "comparisons"


def main(argv=None):
    args = parser().parse_args(argv)
    return args.command(args)


def check(args):
    """Run the scenarios and gate them: exit 1 when a number fails."""
    host = host_record(args.host)
    print_host(host)
    changed = print_environment_changes(host)
    names = require_names(args.names)

    with base_checkout(args.against) as base_root:
        records, verdicts = [], {}
        for name in names:
            record, base = run_alternating(name, args.size, base_root, args.rounds)
            records.append(record)
            verdicts[name] = judged(record, host["host_id"], base, args, changed)
            gate.print_verdicts(record, verdicts[name])

    if args.update_values:
        gate.update_values([r for r in records if "error" not in r])
        print(f"\nwrote {gate.VALUES_FILE.relative_to(REPO_ROOT)}")
    if args.json:
        save_json(Path(args.json), host, records, verdicts)

    return summary(verdicts)


def report(args):
    """Run the scenarios once each and save the machine's report: never gated."""
    host = host_record(args.host)
    print_host(host)
    print_environment_changes(host)
    names = require_names(args.names)

    records = []
    for name in names:
        record = run_in_process(name, args.size)
        records.append(record)
        if "error" in record:
            print(f"\n{name} ({args.size}): ERROR\n{record['error']}")
        else:
            gate.print_record(record, host["host_id"])

    stem = f"{host['date'][:10]}_{host['host_id']}_{host['commit']}_{args.size}"
    REPORTS_DIR.mkdir(exist_ok=True)
    save_json(REPORTS_DIR / f"{stem}.json", host, records, {})
    (REPORTS_DIR / f"{stem}.md").write_text(
        report_markdown(host, records), encoding="utf-8"
    )
    print(f"\nwrote benchmarks/reports/{stem}.json and .md")

    if args.save_baseline:
        path = gate.save_baseline(
            host,
            [r for r in records if "error" not in r],
            gate_seconds=not args.shared_machine,
        )
        print(f"wrote {path.relative_to(REPO_ROOT)}")
    return 1 if any("error" in r for r in records) else 0


def compare(args):
    """Run comparisons by name, each printing and saving its table."""
    available = sorted(
        p.stem for p in COMPARISONS_DIR.glob("*.py") if p.stem != "__init__"
    )
    names = args.names or available
    for name in names:
        if name not in available:
            print(f"no comparison {name!r}; the comparisons: {', '.join(available)}")
            return 2
    code = 0
    for name in names:
        print(f"\n== {name}")
        code |= subprocess.call(
            [sys.executable, "-m", f"benchmarks.comparisons.{name}"], cwd=REPO_ROOT
        )
    return code


def parser():
    top = argparse.ArgumentParser(
        prog="python -m benchmarks",
        description=__doc__,
        formatter_class=argparse.RawDescriptionHelpFormatter,
    )
    commands = top.add_subparsers(required=True)

    run = commands.add_parser("check", help="run the scenarios and gate them")
    run.set_defaults(command=check)
    run.add_argument("names", nargs="*", help="scenarios to run (default: all)")
    run.add_argument("--size", choices=("tiny", "full"), default="tiny")
    run.add_argument("--host", help="this machine's id (default: detected)")
    run.add_argument("--against", help="a commit to compare the warm times with")
    run.add_argument(
        "--rounds", type=int, default=3, help="alternating runs per side with --against"
    )
    run.add_argument(
        "--factor",
        type=float,
        default=gate.AGAINST_FACTOR,
        help="the slowdown against the base that fails",
    )
    run.add_argument(
        "--update-values",
        action="store_true",
        help="write this run's values as the committed reference",
    )
    run.add_argument("--json", help="save the run's records and verdicts here")

    save = commands.add_parser("report", help="save this machine's report")
    save.set_defaults(command=report)
    save.add_argument("names", nargs="*", help="scenarios to run (default: all)")
    save.add_argument("--size", choices=("tiny", "full"), default="full")
    save.add_argument("--host", help="this machine's id (default: detected)")
    save.add_argument(
        "--save-baseline",
        action="store_true",
        help="also write baselines/<host>.json: this machine becomes a known host",
    )
    save.add_argument(
        "--shared-machine",
        action="store_true",
        help="with --save-baseline: a shared or noisy machine, its seconds never gated",
    )

    table = commands.add_parser("compare", help="run comparisons, print their tables")
    table.set_defaults(command=compare)
    table.add_argument("names", nargs="*", help="comparisons to run (default: all)")
    return top


###############################################################################
# Internal machinery
###############################################################################


def require_names(names):
    unknown = [n for n in names if n not in SCENARIOS]
    if unknown:
        sys.exit(f"no scenario {unknown}; the scenarios: {', '.join(SCENARIOS)}")
    return list(names) or list(SCENARIOS)


@contextlib.contextmanager
def base_checkout(ref):
    """A worktree of ``ref`` for the run's duration, or ``None`` without one.

    A ``ref`` the repository does not hold (a commit a force-push removed) gives
    ``None``, with a line that says so: the run goes on without a base.
    """
    if ref is None:
        yield None
        return
    known = subprocess.run(
        ["git", "rev-parse", "--verify", "--quiet", f"{ref}^{{commit}}"],
        cwd=REPO_ROOT,
        capture_output=True,
    )
    if known.returncode != 0:
        print(f"against: {ref} is not a commit here; no base, times not compared\n")
        yield None
        return
    with tempfile.TemporaryDirectory() as scratch:
        root = Path(scratch) / "base"
        subprocess.run(
            ["git", "worktree", "add", "--detach", "--quiet", str(root), ref],
            cwd=REPO_ROOT,
            check=True,
        )
        commit = subprocess.run(
            ["git", "rev-parse", "--short=8", "HEAD"],
            cwd=root,
            capture_output=True,
            text=True,
        ).stdout.strip()
        print(f"against: {ref} ({commit}), the two run alternately\n")
        try:
            yield root
        finally:
            subprocess.run(
                ["git", "worktree", "remove", "--force", str(root)],
                cwd=REPO_ROOT,
                check=False,
            )


def run_alternating(name, size, base_root, rounds):
    """This checkout's record, and the base's warm times and values, run in turn.

    Without a base the scenario runs once. With one, each round runs both sides, the
    order swapped every round, so a drift of the machine falls on both.
    """
    if base_root is None:
        return run_in_process(name, size), None

    head_runs, base_runs = [], []
    for round_index in range(rounds):
        sides = [("head", None), ("base", base_root)]
        for side, root in sides if round_index % 2 == 0 else reversed(sides):
            record = run_in_process(name, size, library_root=root)
            (head_runs if side == "head" else base_runs).append(record)

    head = next((r for r in head_runs if "error" in r), head_runs[-1])
    head = dict(head, warm_s_rounds=warm_times(head_runs))
    finished = [r for r in base_runs if "error" not in r]
    base_values = finished[-1]["values"] if finished else {}
    return head, {"times": warm_times(base_runs), "values": base_values}


def warm_times(records):
    """Each timing's warm times over the runs that finished: ``{name: [warm_s, ...]}``."""
    times = {}
    for record in records:
        for name, timing in record["timings"].items():
            times.setdefault(name, []).append(timing["warm_s"])
    return times


def judged(record, host_id, base, args, environment_changed=False):
    if "error" in record:
        return [("run", "fail", record["error"])]
    verdicts = gate.judge(record, host_id, base and base["values"], environment_changed)
    if base is not None:
        base_times = base["times"]
        if not base_times:
            verdicts.append(("against", "new", "the base cannot run this scenario"))
        else:
            verdicts += [
                (f"{name}.against", status, text)
                for name, status, text in gate.judge_against(
                    record["warm_s_rounds"], base_times, args.factor
                )
            ]
    return verdicts


def print_environment_changes(host):
    """Say what changed in the software since this host's baseline: ``True`` if anything.

    Also says when the run is not in the pinned speed environment.
    """
    outside = gate.outside_speed_environment(host)
    if outside:
        print(
            "environment: not the pinned speed environment ("
            + "; ".join(outside)
            + "): see benchmarks/requirements.txt"
        )
    baseline = gate.load_baseline(host["host_id"])
    if baseline is None or "host" not in baseline:
        return False
    changes = gate.environment_changes(host, baseline["host"])
    if changes:
        print(
            "environment: changed since the baseline ("
            + "; ".join(changes)
            + "): times are printed, not gated; record the baseline again with "
            f"`report --host {host['host_id']} --save-baseline`"
        )
    return bool(changes)


def print_host(host):
    print(
        f"host: {host['host_id']} ({host['processor']}, {host['cores']} cores, "
        f"{host['accelerator']}; Python {host['python']}, JAX "
        f"{host['packages']['jax']}) at {host['commit']}"
        + (" with changes" if host["dirty"] else "")
    )


def summary(verdicts):
    failures = [(s, v) for s, vs in verdicts.items() for v in vs if v[1] == "fail"]
    print()
    if failures:
        print(f"FAILED: {len(failures)} numbers")
        for scenario, (number, _, text) in failures:
            print(f"  {scenario}: {number}: {text.splitlines()[0]}")
        return 1
    print(f"passed: {len(verdicts)} scenarios")
    return 0


def save_json(path, host, records, verdicts):
    path.parent.mkdir(parents=True, exist_ok=True)
    data = {
        "host": host,
        "records": records,
        "verdicts": {k: [list(v) for v in vs] for k, vs in verdicts.items()},
    }
    path.write_text(json.dumps(data, indent=1) + "\n", encoding="utf-8")


def environment_line(host):
    """The environment in one line: manager, each package's installer, the BLAS, threads."""
    env = host.get("environment")
    if not env:
        return "Environment: not recorded"
    sources = ", ".join(f"{k} {v}" for k, v in env["sources"].items())
    blas = env["blas"]
    loaded = ", ".join(blas["loaded"]) if blas["loaded"] is not None else "not read"
    threads = ", ".join(f"{k}={v}" for k, v in env["threads"].items()) or "default"
    return (
        f"Environment: {env['manager']} `{env['name']}`; installed by: {sources}; "
        f"BLAS built: numpy {blas['numpy']}, scipy {blas['scipy']}; loaded: {loaded}; "
        f"threads: {threads}"
    )


def report_markdown(host, records):
    """The report as a Markdown table, one row per timing."""
    lines = [
        f"# {host['host_id']}, {host['date'][:10]}, {host['commit']}",
        "",
        f"{host['processor']}, {host['cores']} cores, {host['memory_gb']} GB, "
        f"{host['accelerator']}; {host['os']}; Python {host['python']}; "
        + ", ".join(f"{k} {v}" for k, v in host["packages"].items() if v),
        "",
        environment_line(host),
        "",
        "| Scenario | Size | Timing | Cold [s] | Warm [s] | Rate | Repeats |",
        "| --- | --- | --- | --- | --- | --- | --- |",
    ]
    for record in records:
        if "error" in record:
            lines.append(f"| {record['scenario']} | {record['size']} | error | | | | |")
            continue
        for name, timing in record["timings"].items():
            rate = timing.get("rate")
            rate_text = f"{rate:.4g} {timing['rate_unit']}" if rate is not None else ""
            lines.append(
                f"| {record['scenario']} | {record['size']} | {name} | "
                f"{timing['cold_s']:.3f} | {timing['warm_s']:.3f} | {rate_text} | "
                f"{'equal' if timing['repeats_equal'] else 'differ'} |"
            )
    return "\n".join(lines) + "\n"


if __name__ == "__main__":
    sys.exit(main())
