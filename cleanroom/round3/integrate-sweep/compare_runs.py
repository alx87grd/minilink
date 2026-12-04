"""Compare the fingerprints of today's runs and the integrated prototype's, case by case.

Run from the worktree root after both sweeps:

    python cleanroom/round3/integrate-sweep/compare_runs.py [rtol] [integrated|graphics]

For every case run on both sides: the two statuses, then every number both runs left, as
``identical`` (byte for byte), ``within`` (largest gap ≤ rtol · max|today| + 1e-9) or
``DIFFERS``, and the numbers only one side left; then the pictures: how many of today's plot
items (data lines, images, vector fields, rel 1e-6) the integrated run draws, and each drawing call
(animation frames and extents, Meshcat clip frames, diagram nodes and edges) by
order. Writes ``comparison.tsv`` (one row per number), ``cases.tsv`` (one row per case) and
``comparison.txt`` (one line per case).
"""

import json
import re
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
RTOL = float(sys.argv[1]) if __name__ == "__main__" and len(sys.argv) > 1 else 1e-6
# The side compared with today's: "integrated" (the whole prototype) or "graphics" (today's library
# with the integrated graphics only); the outputs carry its name
OTHER = sys.argv[2] if __name__ == "__main__" and len(sys.argv) > 2 else "integrated"
TAG = "" if OTHER == "integrated" else f"_{OTHER}"
ATOL = 1e-9


def main():
    rows, lines, cases = [], [], []
    for today_json in sorted((HERE / "runs" / "today").glob("*.json")):
        name = today_json.stem
        other_json = HERE / "runs" / OTHER / f"{name}.json"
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
        pictures = compare_pictures(a.get("graphics"), b.get("graphics"))
        cases.append([name, a["status"], b["status"], str(a["wall_s"]), str(b["wall_s"]),
                      str(counts["identical"]), str(counts["within"]), str(counts["DIFFERS"] + counts["SHAPE"]),
                      str(len(only_today)), str(len(only_other)), printed, pictures,
                      "; ".join(f"{k} ×{v}" for k, v in (b.get("borrowed_drawing") or {}).items()),
                      ", ".join(b.get("todays_compile_used", []))])
        lines.append(f"{name}: today {a['status']} ({a['wall_s']} s), integrated {b['status']} ({b['wall_s']} s); "
                     f"printed {printed}; today's compile used: {b.get('todays_compile_used', '?')}; "
                     f"{counts['identical']} identical, {counts['within']} within {RTOL:g}, "
                     f"{counts['DIFFERS']} differ, {counts['SHAPE']} shape; only today {len(only_today)}, "
                     f"only integrated {len(only_other)}; worst {worst[1]} ({worst[0]:.3g}); pictures: {pictures}")
        if b["status"] != "ok":
            lines.append("    " + b["error"].strip().splitlines()[-1][:300])
    header = ["case", "number", "verdict", "max_abs", "max_rel", "shape_today", "shape_integrated"]
    (HERE / f"comparison{TAG}.tsv").write_text("\n".join("\t".join(r) for r in [header] + rows) + "\n")
    head = ["case", "today", "integrated", "today_s", "integrated_s", "identical", "within", "differ",
            "only_today", "only_integrated", "printed", "pictures", "borrowed_drawing", "todays_compile_used"]
    (HERE / f"cases{TAG}.tsv").write_text("\n".join("\t".join(r) for r in [head] + cases) + "\n")
    (HERE / f"comparison{TAG}.txt").write_text("\n".join(lines) + "\n")
    print("\n".join(lines))


def compare_pictures(ga, gb):
    """Today's plot items found in the integrated run's, and the drawing calls matched by order."""
    if not ga or not gb:
        return "no record"
    items_a = [tuple(i) for p in ga["plots"] for i in p]
    items_b = [tuple(i) for p in gb["plots"] for i in p]
    pool, found = list(items_b), 0
    for item in items_a:
        for k, other in enumerate(pool):
            if same_item(item, other):
                found += 1
                pool.pop(k)
                break
    out = f"plots {found}/{len(items_a)} of today's items ({len(items_b)} drawn)"
    calls_a, calls_b = ga["calls"], gb["calls"]
    if calls_a or calls_b:
        matched = sum(same_call(x, y) for x, y in zip(calls_a, calls_b))
        out += f"; calls {matched}/{len(calls_a)} matched ({len(calls_b)} made)"
        diffs = [f"{x['verb']}: {call_summary(x)} vs {call_summary(y)}"
                 for x, y in zip(calls_a, calls_b) if not same_call(x, y)]
        if diffs:
            out += " [" + " | ".join(diffs[:3]) + "]"
    return out


def same_item(a, b, rtol=1e-6):
    if a[0] != b[0] or a[1] != b[1]:
        return False
    return all(abs(x - y) <= rtol * max(1.0, abs(x), abs(y)) for x, y in zip(a[2:], b[2:]))


def same_call(x, y):
    """Same verb; same frames and extents (1e-3), or the same Meshcat clip frames; same graph size."""
    if x["verb"] != y["verb"] or ("error" in x) != ("error" in y):
        return False
    if "clips" in x or "clips" in y:
        cx, cy = x.get("clips", [x]), y.get("clips", [y])
        return len(cx) == len(cy) and all(same_call({**a, "verb": x["verb"]}, {**b, "verb": y["verb"]})
                                          for a, b in zip(cx, cy))
    if "nodes" in x:
        return x.get("nodes") == y.get("nodes") and x.get("edges") == y.get("edges")
    if "frames" in x:
        return x["frames"] == y.get("frames") and all(
            x.get(e) is not None and y.get(e) is not None and np.allclose(x[e], y[e], atol=1e-3)
            for e in ("first", "last"))
    if "clip_frames" in x or "clip_frames" in y:
        # Today keys each shape's node, the integrated clip each frame's: the final positions are of
        # different nodes, so the clip is matched on its frames (its size is reported beside)
        return x.get("clip_frames") == y.get("clip_frames")
    return "meshcat_commands" in x and "meshcat_commands" in y


def call_summary(c):
    if "error" in c:
        return "error"
    if "clips" in c:
        return f"{len(c['clips'])} clips"
    if "nodes" in c:
        return f"{c['nodes']}n/{c['edges']}e"
    if "frames" in c:
        return f"{c['frames']}f {c.get('last')}"
    return f"{c.get('clip_frames')}f {c.get('meshcat_commands')}cmd {c.get('kilobytes')}kB"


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
