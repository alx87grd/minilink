"""NumPy against JAX on the scenarios that run on both: cold, warm and the ratio.

Each scenario runs in a fresh process, as the gate runs it; a row is one measured pair.
The ratio is the JAX rate over the NumPy rate, the two backends doing different amounts
of work where a scenario sizes them apart. ``--size full`` runs the full sizes.
"""

import sys

from benchmarks.gate import ratios_of
from benchmarks.harness import REPO_ROOT, SCENARIOS, run_in_process, table


def pairs_of(record):
    """The measured pairs of a record: ``{stem: (numpy timing, jax timing, ratio)}``."""
    timings, ratios = record["timings"], ratios_of(record)
    pairs = {}
    for name, numpy_timing in timings.items():
        jax_name = name.replace("numpy", "jax")
        if "numpy" in name and jax_name in timings:
            ratio = ratios.get(name.replace("numpy", "jax_over_numpy"), "under floor")
            stem = name.replace("_numpy", "").replace("numpy", "run")
            pairs[stem] = (numpy_timing, timings[jax_name], ratio)
    return pairs


def main(size="tiny"):
    rows, one_backend = {}, []
    for name in SCENARIOS:
        print(f"{name} ...", flush=True)
        record = run_in_process(name, size)
        pairs = pairs_of(record)
        if "error" in record:
            rows[name] = record
        elif not pairs:
            one_backend.append(name)
        for stem, pair in pairs.items():
            rows[f"{name}: {stem}"] = pair

    def run(row):
        if isinstance(row, dict):
            raise RuntimeError(row["error"].splitlines()[-1])
        numpy_timing, jax_timing, ratio = row
        return {
            "NumPy cold [s]": numpy_timing["cold_s"],
            "NumPy warm [s]": numpy_timing["warm_s"],
            "JAX cold [s]": jax_timing["cold_s"],
            "JAX warm [s]": jax_timing["warm_s"],
            "JAX over NumPy": ratio,
        }

    table(
        rows,
        run,
        title=f"NumPy and JAX on the scenarios ({size})",
        save=REPO_ROOT / "benchmarks" / "reports" / "comparisons" / f"backends_{size}",
    )
    print(f"\nOn one backend only: {', '.join(one_backend)}")


if __name__ == "__main__":
    main("full" if "--size" in sys.argv and "full" in sys.argv else "tiny")
