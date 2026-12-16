"""The value-iteration engines by grid size: the time of a sweep and their agreement.

Each engine runs the same sweeps on the same grid; the agreement is against the NumPy
table, as max |ΔJ| / max(|J|, 1) and the share of nodes whose greedy action differs.
The textbook loop runs on the small grids only.
"""

import numpy as np

from benchmarks.harness import REPO_ROOT, table, timed
from benchmarks.scenarios.value_iteration_pendulum import (
    grid_of,
    sweeps_planner,
    swing_up_problem,
)

GRID_SIZES = (21, 51, 101, 201, 301)  # nodes per axis
N_SWEEPS = 20
ENGINES = (("loop", "numpy"), ("table", "numpy"), ("table", "jax"))
LOOP_UP_TO = 21  # nodes per axis: the textbook loop is slow beyond


def main():
    problem = swing_up_problem()
    grids, references = {}, {}

    def run(options):
        n_nodes, method, backend = options
        if n_nodes not in grids:
            grids[n_nodes] = grid_of(problem, n_nodes)
            references[n_nodes] = (
                sweeps_planner(problem, grids[n_nodes], N_SWEEPS, "numpy")
                .solve()
                .record
            )
        planner = sweeps_planner(problem, grids[n_nodes], N_SWEEPS, backend, method)
        solution, cold_s, warm_s = timed(planner.solve, repeats=2)
        J, reference = np.asarray(solution.record.J), references[n_nodes]
        J_reference = np.asarray(reference.J)
        return {
            "nodes": n_nodes**2,
            "cold [s]": cold_s,
            "per sweep [ms]": 1e3 * warm_s / N_SWEEPS,
            "max rel dJ": float(
                np.max(np.abs(J - J_reference) / np.maximum(np.abs(J_reference), 1.0))
            ),
            "policy disagreement": float(
                np.mean(np.asarray(solution.record.pi) != np.asarray(reference.pi))
            ),
        }

    rows = {
        f"{n} x {n}, {method} ({backend})": (n, method, backend)
        for n in GRID_SIZES
        for method, backend in ENGINES
        if method != "loop" or n <= LOOP_UP_TO
    }
    table(
        rows,
        run,
        title="Value-iteration engines by grid size",
        save=REPO_ROOT
        / "benchmarks"
        / "reports"
        / "comparisons"
        / "value_iteration_backends",
    )


if __name__ == "__main__":
    main()
