"""The gate: a run's numbers against the committed values, this host's baseline, or a base commit."""

from __future__ import annotations

import importlib
import json
import re
from pathlib import Path

import numpy as np

BENCHMARKS_DIR = Path(__file__).resolve().parent
VALUES_FILE = BENCHMARKS_DIR / "values.json"
SPEED_ENVIRONMENT = BENCHMARKS_DIR / "requirements.txt"
SPEED_PYTHON = "3.13"
BASELINES_DIR = BENCHMARKS_DIR / "baselines"

# The rules, by kind of number
# An accuracy number, relative, unless its scenario's TOLERANCE says
DEFAULT_RTOL = 1e-6
DEFAULT_ATOL = 1e-9
WARM_FACTOR = 2.0  # warm time against a quiet named host's baseline
COLD_FACTOR = 5.0  # cold time: it moves with the JAX version
RATIO_FACTOR = 3.0  # JAX against NumPy: a collapse, not a drift
AGAINST_FACTOR = 1.5  # warm time against the base commit, on the same machine
AGAINST_ROUNDS = 3  # alternating runs a side, the fastest of each compared
SECONDS_FLOOR = 0.05  # [s] a warm time under it is mostly noise, and is not gated


def judge(record, host_id, base_values=None, environment_changed=False):
    """The verdicts on one scenario run, each ``(number, status, text)``.

    ``status`` is ``"fail"``, ``"pass"``, ``"new"`` (nothing to compare with) or
    ``"info"`` (printed, never gated). ``base_values`` are the base commit's values from
    the same machine, given when the run compares against a base. With
    ``environment_changed``, the software differs from the baseline's: its seconds and
    its long-run values are printed, not gated.
    """
    name, size = record["scenario"], record["size"]
    reference = load_values().get(name, {}).get(size, {})
    committed = reference.get("values", {})
    long_run = long_run_of(name)
    tolerance = tolerance_of(name)
    baseline = load_baseline(host_id)
    same_machine = (
        baseline is not None
        and baseline.get("gate_seconds", False)
        and not environment_changed
    )
    own = baseline.get("values", {}).get(name, {}).get(size, {}) if same_machine else {}
    verdicts = []

    # Accuracy: a one-step value against the committed one, the same on every host. A
    # long run's rounding grows with the processor and the libraries, so its value is
    # gated only on the same machine and software: against the base commit's run beside
    # it, else this quiet host's baseline; anywhere else it is printed
    for key, value in record["values"].items():
        value_gated = True
        if key in long_run and base_values is not None and key in base_values:
            expected, source = base_values[key], " on the base"
        elif key in long_run and key in own:
            expected, source = own[key], f" on {host_id}"
        elif key in committed:
            expected, source = committed[key], ""
            value_gated = key not in long_run
        else:
            verdicts.append((key, "new", f"{format_value(value)} (no committed value)"))
            continue
        rtol, atol = tolerance.get(key, (DEFAULT_RTOL, DEFAULT_ATOL))
        ok = values_match(value, expected, rtol, atol)
        text = (
            f"{format_value(value)} against {format_value(expected)}{source} "
            f"(rtol {rtol:g}, atol {atol:g})"
        )
        if value_gated:
            verdicts.append((key, "pass" if ok else "fail", text))
        else:
            verdicts.append((key, "info", text + ", a long run, not gated here"))

    # A committed value the run no longer gives: renamed, or lost
    for key in committed:
        if key not in record["values"]:
            verdicts.append((key, "fail", "committed, and missing from this run"))

    # Repeatability: the three warm calls bit for bit
    for timing_name, timing in record["timings"].items():
        if not timing["repeats_equal"]:
            verdicts.append(
                (f"{timing_name}.repeats", "fail", "three warm calls differ")
            )

    # JAX against NumPy, in the same run; a committed pair the run has no ratio for (a
    # timing under the floor) is printed
    ratios = ratios_of(record)
    for pair in reference.get("ratios", {}):
        if pair not in ratios:
            verdicts.append((pair, "info", "committed, and no ratio in this run"))
    for pair, ratio in ratios.items():
        expected = reference.get("ratios", {}).get(pair)
        if expected is None:
            verdicts.append((pair, "new", f"{ratio:.3g} (no committed ratio)"))
        else:
            ok = ratio >= expected / RATIO_FACTOR
            verdicts.append(
                (
                    pair,
                    "pass" if ok else "fail",
                    f"{ratio:.3g} against {expected:.3g} (fails under 1/{RATIO_FACTOR:g})",
                )
            )

    # Seconds, against this host's baseline when the host is a quiet named machine
    if baseline is None:
        return verdicts
    known = baseline["scenarios"].get(name, {}).get(size, {})
    for timing_name, timing in record["timings"].items():
        if timing_name not in known:
            continue
        for key, factor in (("warm_s", WARM_FACTOR), ("cold_s", COLD_FACTOR)):
            now, then = timing[key], known[timing_name][key]
            text = f"{now:.3g} s against {then:.3g} s on {host_id} ({now / then:.2f}x)"
            if environment_changed:
                text += ", another environment"
            if not same_machine or then < SECONDS_FLOOR:
                verdicts.append((f"{timing_name}.{key}", "info", text))
            else:
                status = "pass" if now <= factor * then else "fail"
                verdicts.append(
                    (f"{timing_name}.{key}", status, text + f", fails over {factor:g}x")
                )
    return verdicts


def judge_against(head, base, factor=AGAINST_FACTOR):
    """The warm times of a change against its base, run alternately on the same machine.

    ``head`` and ``base`` map a timing's name to its list of warm times, one per round;
    the fastest of each is compared.
    """
    verdicts = []
    for timing_name, times in head.items():
        if timing_name not in base:
            verdicts.append((timing_name, "new", "not in the base"))
            continue
        now, then = min(times), min(base[timing_name])
        text = f"{now:.3g} s against {then:.3g} s on the base ({now / then:.2f}x)"
        if then < SECONDS_FLOOR:
            verdicts.append((timing_name, "info", text + ", under the floor"))
        else:
            status = "pass" if now <= factor * then else "fail"
            verdicts.append((timing_name, status, text + f", fails over {factor:g}x"))
    return verdicts


def ratios_of(record):
    """JAX against NumPy for each measured pair: the JAX rate over the NumPy rate.

    A pair is two timings whose names differ by ``numpy`` and ``jax``; without a rate,
    the NumPy warm time over the JAX one. A pair with a warm time under the floor has
    no ratio.
    """
    ratios = {}
    timings = record["timings"]
    for name, numpy_timing in timings.items():
        if "numpy" not in name or name.replace("numpy", "jax") not in timings:
            continue
        jax_timing = timings[name.replace("numpy", "jax")]
        if min(numpy_timing["warm_s"], jax_timing["warm_s"]) < SECONDS_FLOOR:
            continue
        pair = name.replace("numpy", "jax_over_numpy")
        if "rate" in numpy_timing and "rate" in jax_timing:
            ratios[pair] = jax_timing["rate"] / numpy_timing["rate"]
        else:
            ratios[pair] = numpy_timing["warm_s"] / jax_timing["warm_s"]
    return ratios


def update_values(records):
    """Write the values and ratios of ``records`` as the committed reference."""
    values = load_values()
    for record in records:
        values.setdefault(record["scenario"], {})[record["size"]] = {
            "values": record["values"],
            "ratios": ratios_of(record),
        }
    write_json(VALUES_FILE, dict(sorted(values.items())))


def save_baseline(host, records, gate_seconds):
    """Write this host's timings, and on a quiet host its long-run values, as its baseline.

    The step that makes it a known host. A baseline holds one environment: when the
    software differs from the stored baseline's, the stored entries are dropped first.
    A shared machine (``gate_seconds`` false) keeps no long-run values, since its
    processor may change between runs.
    """
    path = BASELINES_DIR / f"{host['host_id']}.json"
    baseline = load_baseline(host["host_id"])
    if baseline is None or environment_changes(host, baseline.get("host", {})):
        baseline = {"scenarios": {}}
    baseline["host"] = host
    baseline["gate_seconds"] = gate_seconds
    baseline["values"] = baseline.get("values", {}) if gate_seconds else {}
    for record in records:
        name, size = record["scenario"], record["size"]
        baseline["scenarios"].setdefault(name, {})[size] = {
            timing_name: {
                k: timing[k] for k in ("cold_s", "warm_s", "rate") if k in timing
            }
            for timing_name, timing in record["timings"].items()
        }
        if gate_seconds:
            long_run = long_run_of(name)
            baseline["values"].setdefault(name, {})[size] = {
                key: value for key, value in record["values"].items() if key in long_run
            }
    write_json(path, baseline)
    return path


def environment_changes(now, then):
    """What differs between two host records' software, one line each; ``[]`` when the same.

    Only what both records hold is compared, so an older baseline is judged on what it
    recorded. The environment's name is not compared: it does not change the speed.
    """
    changes = []
    if now.get("python") != then.get("python"):
        changes.append(f"Python {then.get('python')} -> {now.get('python')}")
    for name, version in then.get("packages", {}).items():
        if name in now.get("packages", {}) and now["packages"][name] != version:
            changes.append(f"{name} {version} -> {now['packages'][name]}")
    old_env, new_env = then.get("environment"), now.get("environment")
    if not old_env or not new_env:
        return changes
    if old_env["manager"] != new_env["manager"]:
        changes.append(f"manager {old_env['manager']} -> {new_env['manager']}")
    for name, source in old_env["sources"].items():
        if new_env["sources"].get(name, source) != source:
            changes.append(f"{name} from {source} -> {new_env['sources'][name]}")
    for part in ("numpy", "scipy", "loaded"):
        before, after = old_env["blas"].get(part), new_env["blas"].get(part)
        if before is not None and after is not None and before != after:
            changes.append(f"BLAS {part} {before} -> {after}")
    if old_env["threads"] != new_env["threads"]:
        changes.append(f"threads {old_env['threads']} -> {new_env['threads']}")
    return changes


def outside_speed_environment(host):
    """How this run's software differs from the pinned speed environment: ``[]`` inside it.

    The pins are ``requirements.txt``'s exact versions and Python's minor version; each
    package is also asked to come from pip, as the file installs it.
    """
    pins = dict(
        line.split("==", 1)
        for line in SPEED_ENVIRONMENT.read_text(encoding="utf-8").splitlines()
        if "==" in line and not line.startswith("#")
    )
    differences = []
    if not host["python"].startswith(SPEED_PYTHON + "."):
        differences.append(f"Python {host['python']}, pinned {SPEED_PYTHON}")
    sources = host.get("environment", {}).get("sources", {})
    for name, version in host["packages"].items():
        if name in pins and version != pins[name]:
            differences.append(f"{name} {version}, pinned {pins[name]}")
        elif name in pins and sources.get(name) not in (None, "pip"):
            differences.append(f"{name} from {sources[name]}, pinned from pip")
    return differences


def print_environment_changes(host):
    """Say what changed in the software since this host's baseline: ``True`` if anything.

    Also says when the run is not in the pinned speed environment.
    """
    outside = outside_speed_environment(host)
    if outside:
        print(
            "environment: not the pinned speed environment ("
            + "; ".join(outside)
            + "): see benchmarks/requirements.txt"
        )
    baseline = load_baseline(host["host_id"])
    if baseline is None or "host" not in baseline:
        return False
    changes = environment_changes(host, baseline["host"])
    if changes:
        print(
            "environment: changed since the baseline ("
            + "; ".join(changes)
            + "): times are printed, not gated; record the baseline again with "
            f"`report --host {host['host_id']} --save-baseline`"
        )
    return bool(changes)


def known_hosts():
    """The hosts with a committed baseline, by id."""
    return sorted(
        path.stem
        for path in BASELINES_DIR.glob("*.json")
        if "scenarios" in json.loads(path.read_text(encoding="utf-8"))
    )


def load_baseline(host_id):
    path = BASELINES_DIR / f"{host_id}.json"
    if not path.exists():
        return None
    baseline = json.loads(path.read_text(encoding="utf-8"))
    return baseline if "scenarios" in baseline else None


def load_values():
    if not VALUES_FILE.exists():
        return {}
    return json.loads(VALUES_FILE.read_text(encoding="utf-8"))


def print_record(record, host_id=None):
    """A scenario run as a table: its timings beside every known host's, then its values."""
    name, size = record["scenario"], record["size"]
    hosts = [h for h in known_hosts() if h != host_id]
    others = {
        h: load_baseline(h)["scenarios"].get(name, {}).get(size, {}) for h in hosts
    }

    print(f"\n{name} ({size})")
    header = f"  {'timing':<26}{'cold [s]':>10}{'warm [s]':>10}{'rate':>14}  repeats"
    print(header + "".join(f"{h:>16}" for h in hosts))
    for timing_name, timing in record["timings"].items():
        rate = timing.get("rate")
        rate_text = f"{rate:.4g}" if rate is not None else ""
        line = (
            f"  {timing_name:<26}{timing['cold_s']:>10.3f}{timing['warm_s']:>10.3f}"
            f"{rate_text:>14}  {'equal' if timing['repeats_equal'] else 'DIFFER'}"
        )
        for h in hosts:
            then = others[h].get(timing_name, {}).get("warm_s")
            text = f"{timing['warm_s'] / then:.2f}x" if then else "-"
            line += f"{text:>16}"
        print(line)
    if hosts:
        print("  (the columns of the known hosts: warm time here over theirs)")
    for key, value in record["values"].items():
        print(f"  {key} = {format_value(value)}")


def print_verdicts(record, verdicts, host_id=None):
    """A scenario run, then every verdict but a pass, and the against-base ratios."""
    if "error" in record:
        print(f"\n{record['scenario']} ({record['size']}): ERROR\n{record['error']}")
        return
    print_record(record, host_id)
    for number, status, text in verdicts:
        if status != "pass" or number.endswith(".against"):
            print(f"  {status.upper():<5} {number}: {text}")
    n_pass = sum(1 for v in verdicts if v[1] == "pass")
    print(f"  {n_pass} numbers pass")


###############################################################################
# Internal machinery
###############################################################################


def tolerance_of(name):
    """A scenario's ``TOLERANCE``: ``{value: (rtol, atol)}`` for the numbers that need one."""
    module = importlib.import_module(f"benchmarks.scenarios.{name}")
    return getattr(module, "TOLERANCE", {})


def long_run_of(name):
    """A scenario's ``LONG_RUN``: the values after a loop or a training, whose rounding grows."""
    module = importlib.import_module(f"benchmarks.scenarios.{name}")
    return tuple(getattr(module, "LONG_RUN", ()))


def values_match(value, expected, rtol, atol):
    value, expected = np.asarray(value, dtype=float), np.asarray(expected, dtype=float)
    if value.shape != expected.shape:
        return False
    return bool(np.allclose(value, expected, rtol=rtol, atol=atol, equal_nan=True))


def format_value(value):
    array = np.asarray(value, dtype=float)
    if array.ndim == 0:
        return f"{float(array):.10g}"
    if array.size > 6:
        return f"[{array.size} numbers, sum {np.sum(array):.10g}]"
    return "[" + ", ".join(f"{v:.6g}" for v in array.ravel()) + "]"


def write_json(path, data):
    """``data`` as indented JSON, each list of numbers on one line."""
    text = json.dumps(data, indent=1)
    text = re.sub(r"\[\s*([-+0-9.eE,\s]*?)\s*\]", one_line, text)
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(text + "\n", encoding="utf-8")


def one_line(match):
    return "[" + ", ".join(match.group(1).split()).replace(",,", ",") + "]"
