"""Every ODE solver on a swinging pendulum, on NumPy and on JAX.

The error is the largest gap to a reference, RK4 at a step a hundred times finer, over
the saved samples; the evaluations are the solver's own count of calls to f.
"""

import numpy as np

from benchmarks.harness import REPO_ROOT, table, timed
from minilink import Pendulum, Simulator
from minilink.simulation.simulator import SOLVER_PRESETS

TF = 10.0  # [s]
DT = 0.01  # [s] the saved samples, and the fixed-step solvers' step
X0 = [2.5, 0.0]  # a large swing, where the motion is far from linear


def run_with_counters(sim):
    """Solve and return the trajectory with the solver's counters."""
    integrate, counters = sim.solver_backend, {}

    def counted(*args, **kwargs):
        x, records, run_counters = integrate(*args, **kwargs)
        counters.update(run_counters or {})
        return x, records, run_counters

    sim.solver_backend = counted
    return sim.solve(), counters


def main():
    pendulum = Pendulum()
    reference = Simulator(pendulum, tf=TF, x0=X0, dt=DT / 100, solver="rk4").solve()
    x_reference = reference.x[:, ::100]

    def run(options):
        solver, backend = options
        sim = Simulator(pendulum, tf=TF, x0=X0, dt=DT, solver=solver, backend=backend)
        (traj, counters), cold_s, warm_s = timed(lambda: run_with_counters(sim))
        return {
            "max error": float(np.max(np.abs(np.asarray(traj.x) - x_reference))),
            "cold [s]": cold_s,
            "warm [s]": warm_s,
            "f evaluations": counters.get("nfev", ""),
        }

    rows = {
        f"{solver} ({backend})": (solver, backend)
        for backend in ("numpy", "jax")
        for solver in SOLVER_PRESETS
    }
    table(
        rows,
        run,
        title="ODE solvers on a swinging pendulum",
        save=REPO_ROOT / "benchmarks" / "reports" / "comparisons" / "ode_solvers",
    )


if __name__ == "__main__":
    main()
