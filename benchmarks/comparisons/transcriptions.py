"""The three transcriptions of the pendulum swing-up, by optimizer method and backend.

The residual is the largest equality violation of the returned plan: the dynamics
defects, which single shooting has none of. A row whose method is not installed shows
its error.
"""

from benchmarks.harness import COMPARISON_REPORTS, table, timed
from benchmarks.scenarios.trajopt_pendulum_shooting import swing_up_problem
from minilink import TrajectoryOptimizationPlanner

N_STEPS = 20  # intervals of the grid
TRANSCRIPTIONS = (
    "direct_collocation",
    "hermite_simpson",
    "multiple_shooting",
    "single_shooting",
)
METHODS = ("slsqp", "ipopt")
BACKENDS = ("numpy", "jax")


def main():
    problem = swing_up_problem()

    def run(options):
        transcription, method, backend = options
        planner = TrajectoryOptimizationPlanner(
            problem,
            n_steps=N_STEPS,
            transcription=transcription,
            method=method,
            backend=backend,
        )
        solution, cold_s, warm_s = timed(planner.solve, repeats=1)
        record = solution.record
        return {
            "J": record.J,
            "success": solution.success,
            "iterations": record.n_iterations,
            "cold [s]": cold_s,
            "warm [s]": warm_s,
            "residual": record.max_equality_violation,
        }

    rows = {
        f"{transcription}, {method} ({backend})": (transcription, method, backend)
        for transcription in TRANSCRIPTIONS
        for method in METHODS
        for backend in BACKENDS
    }
    table(
        rows,
        run,
        title="Transcriptions of the pendulum swing-up",
        save=COMPARISON_REPORTS / "transcriptions",
    )


if __name__ == "__main__":
    main()
