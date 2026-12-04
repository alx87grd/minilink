"""The package's import time, today against the integrated prototype, alternated, fresh processes.

    PYTHONPATH=$PWD python cleanroom/round3/stress-speed/import_time.py [N]

Each statement runs in N fresh interpreters per side, the sides alternated (A B, B A, ...):

- every public name of ``minilink`` (today) against ``integrated.activate.install()`` then the same
  (the prototype as the sweeps run it: today's borrowed modules around the integrated spine);
  ``import minilink`` alone is lazy and loads no submodule;
- a script's typical first line, ``from minilink import CartPole, PlanningProblem, QuadraticCost, lqr``;
- the same with JAX absent (stage D1's ``blocked_finder``);
- ``python -c pass``, the interpreter alone, subtracted from neither but printed beside them.

The activation imports every module it patches or swaps (the planners, control, graphics) at
install, which a package built from the prototype would not; so a second figure is computed from
``-X importtime`` (one run per side, the self time of each module): today's import less the self
time of the modules the prototype replaces, plus the self time of the integrated modules. Writes
``import_time.json`` and prints a table.
"""

import json
import os
import re
import statistics
import subprocess
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
BLOCK = ROOT / "cleanroom" / "round3" / "stress-invariants" / "blocked_finder"
INTEGRATED = ROOT / "cleanroom" / "integrated"
N = int(sys.argv[1]) if len(sys.argv) > 1 else 9

# ``import minilink`` alone is lazy (no submodule loads); a script's first line and every public
# name are what a user waits for
WHAT = "import minilink; [getattr(minilink, n) for n in minilink.__all__]"
ACTIVATE = "import sys; sys.path.insert(0, %r); import integrated.activate as a; a.install(); " % str(INTEGRATED)
STATEMENTS = {
    "today": WHAT,
    "integrated": ACTIVATE + WHAT,
    "interpreter": "pass",
}
FIRST_LINE = "from minilink import CartPole, PlanningProblem, QuadraticCost, lqr"


def env(jax_absent):
    paths = ([str(BLOCK)] if jax_absent else []) + [str(ROOT)]
    return {**os.environ, "PYTHONPATH": os.pathsep.join(paths), "MINILINK_HEADLESS": "1", "MPLBACKEND": "Agg"}


def wall(statement, jax_absent):
    code = f"import time; t = time.perf_counter(); {statement}; print(time.perf_counter() - t)"
    out = subprocess.run([sys.executable, "-c", code], env=env(jax_absent), capture_output=True, text=True,
                         cwd=ROOT, check=True)
    return float(out.stdout.strip().splitlines()[-1])


def importtime(statement, jax_absent):
    """``{module: (self_us, cumulative_us)}`` from one ``-X importtime`` run."""
    out = subprocess.run([sys.executable, "-X", "importtime", "-c", statement], env=env(jax_absent),
                         capture_output=True, text=True, cwd=ROOT, check=True)
    modules = {}
    for line in out.stderr.splitlines():
        match = re.match(r"import time:\s+(\d+) \|\s+(\d+) \|(\s*)(\S+)", line)
        if match:
            modules[match.group(4)] = (int(match.group(1)), int(match.group(2)))
    return modules


def main():
    results = {}
    for jax_absent in (False, True):
        times = {"today": [], "integrated": [], "interpreter": [], "first line today": [],
                 "first line integrated": []}
        for i in range(N):
            order = ("today", "integrated") if i % 2 == 0 else ("integrated", "today")
            for side in order:
                times[side].append(wall(STATEMENTS[side], jax_absent))
                prefix = ACTIVATE if side == "integrated" else ""
                times[f"first line {side}"].append(wall(prefix + FIRST_LINE, jax_absent))
            times["interpreter"].append(wall(STATEMENTS["interpreter"], jax_absent))
        key = "jax absent" if jax_absent else "jax present"
        results[key] = {side: {"median_s": statistics.median(v), "min_s": min(v), "max_s": max(v), "all_s": v}
                        for side, v in times.items()}

        # The prototype as a package would be: today's import, the replaced modules out, its own in
        today = importtime(STATEMENTS["today"], jax_absent)
        mine = importtime(STATEMENTS["integrated"], jax_absent)
        replaced = replaced_modules(today)
        own = {m: v for m, v in mine.items() if m.startswith("integrated")}
        total_today = sum(s for s, _ in today.values())
        heavy = {m: today[m][1] for m in ("jax", "matplotlib", "scipy", "numpy", "minilink") if m in today}
        results[key]["importtime"] = {
            "today_sum_self_s": total_today / 1e6,
            "integrated_activation_sum_self_s": sum(s for s, _ in mine.values()) / 1e6,
            "replaced_modules": len(replaced),
            "replaced_self_s": sum(today[m][0] for m in replaced) / 1e6,
            "integrated_modules": len(own),
            "integrated_self_s": sum(s for s, _ in own.values()) / 1e6,
            "jax_loaded_today": "jax" in today,
            "jax_loaded_integrated": "jax" in mine,
            "heavy_cumulative_today_s": {m: v / 1e6 for m, v in heavy.items()},
        }
        r = results[key]
        it = r["importtime"]
        estimate = it["today_sum_self_s"] - it["replaced_self_s"] + it["integrated_self_s"]
        it["package_estimate_s"] = estimate
        print(f"{key}: import minilink, median of {N}: today {r['today']['median_s']:.3f} s, "
              f"integrated (activation) {r['integrated']['median_s']:.3f} s, interpreter {r['interpreter']['median_s']:.3f} s; "
              f"first line: today {r['first line today']['median_s']:.3f} s, integrated {r['first line integrated']['median_s']:.3f} s")
        print(f"  -X importtime: today {it['today_sum_self_s']:.3f} s; replaced modules ({it['replaced_modules']}) "
              f"{it['replaced_self_s']:.3f} s; integrated modules ({it['integrated_modules']}) {it['integrated_self_s']:.3f} s; "
              f"a package built from the prototype about {estimate:.3f} s; jax loaded today {it['jax_loaded_today']}")
    (HERE / "import_time.json").write_text(json.dumps(results, indent=1))


def replaced_modules(today):
    """Today's modules whose code the prototype replaces (the activation's aliases and swapped packages)."""
    sys.path.insert(0, str(INTEGRATED))
    from integrated import activate

    prefixes = set(activate.ALIASES) | {m for (m, _) in activate.NAMES}
    prefixes |= {"minilink.core.compile", "minilink.simulation", "minilink.planning.evaluator",
                 "minilink.planning.dynamic_programming", "minilink.optimization",
                 "minilink.planning.trajectory_optimization", "minilink.graphical.animation",
                 "minilink.core.facades.plotting", "minilink.core.facades.animation"}
    return [m for m in today if any(m == p or m.startswith(p + ".") for p in prefixes)]


if __name__ == "__main__":
    main()
