"""Value iteration: the pendulum swing-up on a grid, swept on NumPy and on JAX."""

import numpy as np

from benchmarks.harness import measure, report
from minilink import DynamicProgrammingPlanner, Pendulum, PlanningProblem, QuadraticCost
from minilink.planning import StateSpaceGrid

SIZES = {"tiny": 101, "full": 201}  # nodes per axis
SWEEPS = {
    "numpy": 40,
    "jax": 400,
}  # each backend's work, a few tenths of a second at tiny

# The backends agree after the same sweeps; a sum over the grid moves with the order of a sum
TOLERANCE = {
    "max_rel_dJ": (0.0, 0.01),
    "policy_disagreement": (0.0, 0.02),
}  # (rtol, atol)


def scenario(size="full"):
    plant = Pendulum()
    plant.inputs["u"].lower[0] = -5.0
    plant.inputs["u"].upper[0] = 5.0
    plant.state.lower = np.array([-10.0, -10.0])
    plant.state.upper = np.array([10.0, 10.0])

    cost = QuadraticCost.from_system(
        plant, x_bar=np.array([-np.pi, 0.0]), Q=np.eye(2), R=np.eye(1), S=10 * np.eye(2)
    )
    problem = PlanningProblem(plant, cost=cost, U=plant.input_box)

    # The grid and its transition table, built once on JAX for both backends
    n_nodes = SIZES[size]
    grid = measure(
        lambda: StateSpaceGrid(
            problem,
            x_grid=(n_nodes, n_nodes),
            u_grid=(21,),
            dt=0.05,
            precompute_backend="jax",
        ),
        lambda grid: {
            "x_next_abs_sum": np.sum(np.abs(grid.x_next)),
            "n_feasible": np.sum(grid.action_ok),
        },
        name="grid",
        work=n_nodes**2 * 21,
        unit="pairs",
    )

    # A fixed number of sweeps (tol = 0), so a run's work is known
    def planner(backend, n_sweeps):
        return DynamicProgrammingPlanner(
            problem,
            grid=grid,
            tol=0.0,
            max_iterations=n_sweeps,
            out_of_bound_cost=500.0,
            backend=backend,
        )

    for backend, n_sweeps in SWEEPS.items():
        measure(
            planner(backend, n_sweeps).solve,
            lambda solution, backend=backend: {
                f"J_sum_{backend}": np.sum(solution.record.J),
                f"J_max_{backend}": np.max(solution.record.J),
            },
            name=backend,
            work=n_sweeps,
            unit="sweeps",
        )

    # The backends agree after the same sweeps: max |ΔJ| / max(|J|, 1), and the share of
    # nodes whose greedy action differs
    numpy_record = planner("numpy", SWEEPS["numpy"]).solve().record
    jax_record = planner("jax", SWEEPS["numpy"]).solve().record
    J_numpy, J_jax = np.asarray(numpy_record.J), np.asarray(jax_record.J)

    return {
        "max_rel_dJ": np.max(
            np.abs(J_jax - J_numpy) / np.maximum(np.abs(J_numpy), 1.0)
        ),
        "policy_disagreement": np.mean(
            np.asarray(jax_record.pi) != np.asarray(numpy_record.pi)
        ),
    }


if __name__ == "__main__":
    report(scenario)
