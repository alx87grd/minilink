"""Compare the fingerprints of today's runs and the integrated prototype's, case by case.

Run from the worktree root after both sweeps:

    python cleanroom/round3/integrate-planners/compare_runs.py [rtol]

For every case run on both sides: the two statuses, then every number both runs left, as
``identical`` (byte for byte), ``within`` (largest gap ≤ rtol · max|today| + 1e-9) or
``DIFFERS``, and the numbers only one side left. Writes
``comparison.tsv`` (one row per number) and prints one line per case.
"""

import json
import re
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
RTOL = float(sys.argv[1]) if len(sys.argv) > 1 else 1e-6
ATOL = 1e-9


def main():
    rows, lines = [], []
    for today_json in sorted((HERE / "runs" / "today").glob("*.json")):
        name = today_json.stem
        other_json = HERE / "runs" / "integrated" / f"{name}.json"
        if not other_json.exists():
            continue
        a, b = json.loads(today_json.read_text()), json.loads(other_json.read_text())
        na, nb = load(today_json.with_suffix(".npz")), load(other_json.with_suffix(".npz"))
        counts = {"identical": 0, "within": 0, "DIFFERS": 0, "SHAPE": 0}
        worst = (0.0, "")
        for key in sorted(set(na) & set(nb)):
            verdict, gap, rel = compare(na[key], nb[key])
            counts[verdict] += 1
            if verdict in ("DIFFERS", "SHAPE") or (verdict == "within" and rel > worst[0]):
                worst = max(worst, (rel if np.isfinite(rel) else 1e300, key))
            rows.append([name, key, verdict, f"{gap:.3g}", f"{rel:.3g}", str(np.shape(na[key])), str(np.shape(nb[key]))])
        only_today = sorted(set(na) - set(nb))
        only_other = sorted(set(nb) - set(na))
        for key in only_today:
            rows.append([name, key, "only today", "", "", str(np.shape(na[key])), ""])
        for key in only_other:
            rows.append([name, key, "only integrated", "", "", "", str(np.shape(nb[key]))])
        printed = printed_numbers(a["stdout"], b["stdout"])
        lines.append(f"{name}: today {a['status']} ({a['wall_s']} s), integrated {b['status']} ({b['wall_s']} s); "
                     f"printed {printed}; today's compile used: {b.get('todays_compile_used', '?')}; "
                     f"{counts['identical']} identical, {counts['within']} within {RTOL:g}, "
                     f"{counts['DIFFERS']} differ, {counts['SHAPE']} shape; only today {len(only_today)}, "
                     f"only integrated {len(only_other)}; worst {worst[1]} ({worst[0]:.3g})")
        if b["status"] != "ok":
            lines.append("    " + b["error"].strip().splitlines()[-1][:300])
    header = ["case", "number", "verdict", "max_abs", "max_rel", "shape_today", "shape_integrated"]
    (HERE / "comparison.tsv").write_text("\n".join("\t".join(r) for r in [header] + rows) + "\n")
    (HERE / "comparison.txt").write_text("\n".join(lines) + "\n")
    print("\n".join(lines))


NUMBER = re.compile(r"[-+]?(?:\d+\.\d*|\.\d+|\d+)(?:[eE][-+]?\d+)?")


def printed_numbers(out_a, out_b):
    """The numbers both runs printed, in order: their count and the largest relative gap."""
    xa = [float(v) for v in NUMBER.findall(untimed(out_a))]
    xb = [float(v) for v in NUMBER.findall(untimed(out_b))]
    if len(xa) != len(xb):
        return f"{len(xa)} vs {len(xb)} numbers"
    if xa == xb:
        return f"{len(xa)} numbers identical"
    a, b = np.asarray(xa), np.asarray(xb)
    rel = np.max(np.abs(a - b) / np.maximum(np.abs(a), 1e-300))
    return f"{len(xa)} numbers, {int(np.sum(a != b))} differ, largest relative gap {rel:.3g}"


def untimed(text):
    """The printed output without the lines that report a wall-clock time (progress bars, solve times)."""
    clocks = ("ETA", "time_s", "wall", "elapsed", "Elapsed", " ms", "Real-Time Simulation")
    return "\n".join(line for line in text.splitlines() if not any(c in line for c in clocks))


def load(path):
    if not path.exists():
        return {}
    with np.load(path, allow_pickle=False) as data:
        return {key: data[key] for key in data.files}


def compare(a, b):
    """``(verdict, largest gap, largest gap / largest |a|)``."""
    if np.shape(a) != np.shape(b):
        return "SHAPE", float("nan"), float("inf")
    a, b = np.asarray(a, dtype=complex if np.iscomplexobj(a) or np.iscomplexobj(b) else float), np.asarray(b)
    if np.array_equal(a, b, equal_nan=True):
        return "identical", 0.0, 0.0
    finite = np.isfinite(a) & np.isfinite(b)
    if not np.array_equal(np.isfinite(a), np.isfinite(b)):
        return "DIFFERS", float("inf"), float("inf")
    gap = float(np.max(np.abs(a[finite] - b[finite]))) if finite.any() else 0.0
    scale = float(np.max(np.abs(a[finite]))) if finite.any() else 0.0
    rel = gap / scale if scale > 0 else gap
    return ("within" if gap <= RTOL * scale + ATOL else "DIFFERS"), gap, rel


if __name__ == "__main__":
    main()
