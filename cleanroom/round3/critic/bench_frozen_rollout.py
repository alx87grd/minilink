"""The frozen compiled form against the parametric form, on a 1000-step rollout.

DESIGN §4 ("Compile once, in the form the call needs") states that with the tree as an
argument a 1000-step rollout is 13 % slower on a PID loop, 23 % on a three-link arm and 42 %
on the racecar. Stage B1 measured only one ``f`` call. This script times the rollout on
today's library, both forms alternated, warm, median of the repeats.

    MINILINK_HEADLESS=1 PYTHONPATH=$PWD python cleanroom/round3/critic/bench_frozen_rollout.py
"""

import json
import statistics
import sys
import time

import jax
import numpy as np

jax.config.update("jax_enable_x64", True)

import minilink as ml  # noqa: E402


def systems():
    """Three loops of the DESIGN sentence: a PID loop, a three-link arm, a racecar."""
    pendulum = ml.Pendulum()
    pid_loop = ml.PID(Kp=20.0, Ki=2.0, Kd=4.0) @ pendulum
    return {
        "PID @ Pendulum": pid_loop,
        "ThreeLinkManipulator": ml.ThreeLinkManipulator(),
        "UdeSRacecarDyn": ml.UdeSRacecarDyn(),
    }


def timed(call, repeats):
    """Median and range of ``repeats`` warm calls, in milliseconds."""
    samples = []
    for _ in range(repeats):
        start = time.perf_counter()
        jax.block_until_ready(call())
        samples.append(1e3 * (time.perf_counter() - start))
    return samples


def main(n_steps=1000, rounds=7, repeats=5):
    """Each system: both forms warmed, then ``rounds`` alternated blocks of ``repeats`` calls."""
    results = {}
    for name, sys_ in systems().items():
        ev = sys_.compile(backend="jax")
        x0 = np.asarray(sys_.x0, float)
        tree = ev.params
        dt = 1e-3

        def frozen():
            return ev.rollout(x0, None, 0.0, dt, None, n_steps=n_steps)

        def parametric():
            return ev.rollout(x0, None, 0.0, dt, tree, n_steps=n_steps)

        gap = float(np.max(np.abs(np.asarray(frozen()) - np.asarray(parametric()))))
        frozen_ms, parametric_ms = [], []
        for k in range(rounds):
            order = (frozen, parametric) if k % 2 == 0 else (parametric, frozen)
            for call in order:
                (frozen_ms if call is frozen else parametric_ms).extend(
                    timed(call, repeats)
                )
        f, p = statistics.median(frozen_ms), statistics.median(parametric_ms)
        n_leaves = len(jax.tree_util.tree_leaves(tree))
        results[name] = {
            "leaves": n_leaves,
            "frozen_ms_median": round(f, 3),
            "frozen_ms_range": [round(min(frozen_ms), 3), round(max(frozen_ms), 3)],
            "parametric_ms_median": round(p, 3),
            "parametric_ms_range": [
                round(min(parametric_ms), 3),
                round(max(parametric_ms), 3),
            ],
            "parametric_over_frozen": round(p / f, 3),
            "max_state_gap": gap,
        }
        print(name, json.dumps(results[name]), flush=True)
    json.dump(
        results,
        open(sys.argv[1] if len(sys.argv) > 1 else "/dev/stdout", "w"),
        indent=1,
    )


if __name__ == "__main__":
    main()
