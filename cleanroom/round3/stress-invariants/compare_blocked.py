"""Each case run with JAX absent against the same side's run with JAX (stage C3's runs), number by number.

    python cleanroom/round3/stress-invariants/compare_blocked.py [runs_blocked|runs_numpy]

For each side and each case that ran with JAX absent: every number both runs left, ``identical``,
``within`` (gap ≤ 1e-6 · max|with JAX| + 1e-9) or ``differs``, and the largest relative gap.
Writes ``compare_<runs>.txt``.
"""

import json
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
C3 = HERE.parent / "integrate-sweep" / "runs"
RUNS = sys.argv[1] if len(sys.argv) > 1 else "runs_blocked"
# The NumPy copies' names (numpy_copies/<file>) and the original's run in stage C3
ORIGINAL = {
    "cartpole_lqg": "examples_cartpole_lqg",
    "game_cartpole": "examples_game_mode_game_cartpole",
    "cartpole_swingup_trajopt": "examples_cartpole_swingup_trajopt",
    "pendulum_mpc_autotuning": "examples_pendulum_mpc_autotuning",
    "racecar_dynamic_mpc": "examples_racecar_dynamic_mpc",
    "cartpole_lqr": "teaching_state_space_control_cartpole_lqr",
    "racecar_lqr_to_mpc": "teaching_mpc_racecar_lqr_to_mpc",
}


def load(path):
    try:
        with np.load(path, allow_pickle=False) as data:
            return {k: data[k] for k in data.files}
    except (OSError, ValueError):
        return {}


lines = []
for side in ("today", "integrated"):
    for blocked in sorted((HERE / RUNS / side).glob("*.json")):
        b = json.loads(blocked.read_text())
        name = blocked.stem
        short = name.rpartition("numpy_copies_")[2]
        reference = C3 / side / f"{ORIGINAL.get(short, name)}.json"
        if b["status"] != "ok":
            lines.append(f"{side:10s} {name:70s} {b['status']}")
            continue
        if not reference.exists():
            lines.append(f"{side:10s} {name:70s} ok, no run with JAX to compare")
            continue
        na, nb = load(reference.with_suffix(".npz")), load(blocked.with_suffix(".npz"))
        counts, worst, worst_key = {"identical": 0, "within": 0, "differs": 0}, 0.0, ""
        for key in sorted(set(na) & set(nb)):
            a, c = na[key], nb[key]
            if a.shape != c.shape or a.dtype.kind not in "fiub" or c.dtype.kind not in "fiub":
                continue
            if a.tobytes() == c.tobytes():
                counts["identical"] += 1
                continue
            gap = float(np.max(np.abs(a.astype(float) - c.astype(float)), initial=0.0))
            scale = float(np.max(np.abs(a.astype(float)), initial=0.0))
            rel = gap / (scale + 1e-300)
            counts["within" if gap <= 1e-6 * scale + 1e-9 else "differs"] += 1
            if rel > worst:
                worst, worst_key = rel, key
        lines.append(f"{side:10s} {name:70s} ok  identical {counts['identical']:4d}  within {counts['within']:3d}  "
                     f"differs {counts['differs']:3d}  worst rel {worst:.2e} {worst_key}")
text = "\n".join(lines)
(HERE / f"compare_{RUNS}.txt").write_text(text + "\n")
print(text)
