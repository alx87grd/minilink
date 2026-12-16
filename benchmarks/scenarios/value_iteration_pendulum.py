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


def swing_up_problem():
    """The pendulum swing-up with a bounded torque, its cost quadratic about upright."""
    plant = Pendulum()
    plant.inputs["u"].lower[0] = -5.0
    plant.inputs["u"].upper[0] = 5.0
    plant.state.lower = np.array([-10.0, -10.0])
    plant.state.upper = np.array([10.0, 10.0])

    cost = QuadraticCost.from_system(
        plant, x_bar=np.array([-np.pi, 0.0]), Q=np.eye(2), R=np.eye(1), S=10 * np.eye(2)
    )
    return PlanningProblem(plant, cost=cost, U=plant.input_box)


def grid_of(problem, n_nodes):
    """The grid of ``n_nodes`` per axis and its transition table, built on JAX."""
    return StateSpaceGrid(
        problem,
        x_grid=(n_nodes, n_nodes),
        u_grid=(21,),
        dt=0.05,
        precompute_backend="jax",
    )


def sweeps_planner(problem, grid, n_sweeps, backend, method="table"):
    """A planner that runs exactly ``n_sweeps`` sweeps (``tol = 0``): its work is known."""
    return DynamicProgrammingPlanner(
        problem,
        grid=grid,
        tol=0.0,
        max_iterations=n_sweeps,
        out_of_bound_cost=500.0,
        method=method,
        backend=backend,
    )


def scenario(size="full"):
    problem = swing_up_problem()

    # The grid, built once for both backends
    n_nodes = SIZES[size]
    grid = measure(
        lambda: grid_of(problem, n_nodes),
        lambda grid: {
            "x_next_abs_sum": np.sum(np.abs(grid.x_next)),
            "n_feasible": np.sum(grid.action_ok),
        },
        name="grid",
        work=n_nodes**2 * 21,
        unit="pairs",
    )

    for backend, n_sweeps in SWEEPS.items():
        measure(
            sweeps_planner(problem, grid, n_sweeps, backend).solve,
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
    numpy_record = (
        sweeps_planner(problem, grid, SWEEPS["numpy"], "numpy").solve().record
    )
    jax_record = sweeps_planner(problem, grid, SWEEPS["numpy"], "jax").solve().record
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
