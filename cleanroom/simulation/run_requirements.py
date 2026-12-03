"""Run the area's most demanding requirement scripts on today's minilink and on the prototype, and print both."""

import json
import os
import subprocess
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
TEACHING = Path(os.environ.get("TEACHING", "/home/user/teaching"))
OUT = Path(os.environ.get("SIM_OUT", "/tmp/cleanroom-simulation"))

# The scripts, each with the time limit of one run [s]
SCRIPTS = {
    "cartpole_lqg": (ROOT / "examples/cartpole_lqg.py", 600),
    "robot_arm_impedance": (ROOT / "examples/robot_arm_impedance.py", 900),
    "double_integrator_minimum_time": (
        TEACHING / "dynamic_programming/double_integrator_minimum_time.ipynb",
        900,
    ),
    "drone_ppo_open_loop": (TEACHING / "reinforcement_learning/drone_ppo.ipynb", 900),
    "formula_car_3d_sampled_input": (TEACHING / "driving/formula_car_3d.py", 900),
    "game_cartpole": (ROOT / "examples/game_mode/game_cartpole.py", 300),
    "game_udes_racecar": (ROOT / "examples/game_mode/game_udes_racecar.py", 600),
    "game_offroad": (ROOT / "examples/game_mode/game_offroad.py", 600),
    "game_ur5_setpoint": (ROOT / "examples/game_mode/game_ur5_setpoint.py", 600),
}

# A game is stopped after this much simulated time [s]
GAME_TF = 2.0

# The relative tolerance where a scheme changes (the live session's substeps)
REL_TOL = 1e-6


###############################################################################
# Public API
###############################################################################


def main(names):
    """Run each script twice, today and on the prototype, then compare what they returned."""
    OUT.mkdir(parents=True, exist_ok=True)
    results = {}
    for name in names:
        path, limit = SCRIPTS[name]
        for mode in ("today", "prototype"):
            status = run_one(name, path, mode, limit)
            print(f"{name:34s} {mode:10s} {status}", flush=True)
        results[name] = compare(name)

    print()
    print_table(results)
    (OUT / "summary.json").write_text(json.dumps(results, indent=1))


###############################################################################
# Internal machinery
###############################################################################


def run_one(name, path, mode, limit):
    """Run one script in its own process, its runs captured to ``OUT/<name>-<mode>.npz``."""
    env = dict(
        os.environ,
        MINILINK_HEADLESS="1",
        MPLBACKEND="Agg",
        SDL_VIDEODRIVER="dummy",
        SDL_AUDIODRIVER="dummy",
        PYTHONPATH=f"{ROOT}:{HERE}",
        SIM_MODE=mode,
        SIM_CAPTURE=str(OUT / f"{name}-{mode}.npz"),
        SIM_GAME_TF=str(GAME_TF),
    )
    cmd = [sys.executable, str(HERE / "harness.py"), str(path)]
    try:
        proc = subprocess.run(
            cmd, env=env, cwd=path.parent, capture_output=True, text=True, timeout=limit
        )
    except subprocess.TimeoutExpired:
        return f"timeout after {limit} s"
    (OUT / f"{name}-{mode}.log").write_text(proc.stdout + proc.stderr)
    if proc.returncode != 0:
        return "failed: " + (proc.stderr.strip().splitlines() or ["?"])[-1]

    return "ok " + (proc.stdout.strip().splitlines() or [""])[-1]


def compare(name):
    """Every captured run of the prototype against today's: identical bits, else the largest relative difference."""
    today = OUT / f"{name}-today.npz"
    proto = OUT / f"{name}-prototype.npz"
    if not today.exists() or not proto.exists():
        return {"status": "missing"}

    a = dict(np.load(today, allow_pickle=False))
    b = dict(np.load(proto, allow_pickle=False))
    runs = sorted({key.split("/")[0] for key in a})
    rows = []
    for run in runs:
        keys = sorted(k for k in a if k.startswith(run + "/"))
        identical = all(k in b and np.array_equal(a[k], b[k]) for k in keys)
        worst = 0.0
        for k in keys:
            if k not in b or a[k].shape != b[k].shape:
                worst = np.inf
                continue
            scale = max(1.0, float(np.max(np.abs(a[k]), initial=0.0)))
            worst = max(worst, float(np.max(np.abs(a[k] - b[k]), initial=0.0)) / scale)
        x_key = f"{run}/x"
        rows.append(
            {
                "run": run,
                "samples": int(a[f"{run}/t"].size),
                "identical": bool(identical),
                "max_rel_diff": worst,
                "x_final_today": a[x_key][:, -1].round(10).tolist() if a[x_key].size else [],
                "x_final_prototype": b[x_key][:, -1].round(10).tolist()
                if x_key in b and b[x_key].size
                else [],
                "signals": sorted(k.split("/", 2)[2] for k in keys if "/signal/" in k),
            }
        )

    return {"status": "compared", "runs": rows, "extra_prototype_runs": len(
        {k.split("/")[0] for k in b} - set(runs))}


def print_table(results):
    """One line per captured run: identical or the relative difference, and the final states."""
    for name, res in results.items():
        if res["status"] != "compared":
            print(f"{name}: {res['status']}")
            continue
        for row in res["runs"]:
            verdict = (
                "byte-identical"
                if row["identical"]
                else f"max rel diff {row['max_rel_diff']:.2e}"
                + (" (within tol)" if row["max_rel_diff"] <= REL_TOL else "")
            )
            print(f"{name} / {row['run']}: {row['samples']} samples, {verdict}")
            print(f"    x(tf) today     {row['x_final_today']}")
            print(f"    x(tf) prototype {row['x_final_prototype']}")
            if row["signals"]:
                print(f"    signals {row['signals']}")


if __name__ == "__main__":
    main(sys.argv[1:] or list(SCRIPTS))
