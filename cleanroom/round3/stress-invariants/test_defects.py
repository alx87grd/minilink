"""The defects the round-2 synthesis names (§5.1) and the ones the round-3 sweep found, each as a test.

Run from the worktree root, headless, once per side:

    MINILINK_HEADLESS=1 MPLBACKEND=Agg PYTHONPATH=$PWD \
        python cleanroom/round3/stress-invariants/test_defects.py [--integrated]

Each check states the property the kept pick promises. Where the pick ruled out is today's code,
the check is due to FAIL on today and PASS on the prototype; where the pick kept is today's code
(a round-2 "keep"), it is due to PASS on both. The ruled-out side of each check is in its name.
The defects round 2 found against round 1's prototypes (§3) are run by ``run_round2_integrated.sh``:
round 2's own scripts with the prototype activated.
"""

import contextlib
import io
import sys
import time
import warnings
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import lib  # noqa: E402

SIDE = lib.setup()
warnings.filterwarnings("ignore")

import numpy as np  # noqa: E402

from minilink import PID, Pendulum  # noqa: E402

ROOT = lib.ROOT


def check(name, fn):
    start = time.perf_counter()
    try:
        passed, numbers = fn()
    except Exception as exc:  # noqa: BLE001 - a check that errors is a failed check
        passed, numbers = False, {"error": f"{type(exc).__name__}: {exc}"[:300]}
    numbers["seconds"] = round(time.perf_counter() - start, 2)
    lib.record(name, passed, **numbers)


###############################################################################
# Round 2 §5.1: today's defects (the ruled-out pick is today's code)
###############################################################################


def swing_up_converges():
    """§5.1.1: the swing-up of examples/cartpole_swingup_trajopt.py ends feasible (pick (a): maxiter 500)."""
    source = (ROOT / "examples" / "cartpole_swingup_trajopt.py").read_text().split("plan = planner.solve()")[0]
    namespace = {"__name__": "swingup"}
    with contextlib.redirect_stdout(io.StringIO()):
        exec(compile(source, "cartpole_swingup_trajopt", "exec"), namespace)
        record = namespace["planner"].solve().record
    return bool(record.success), {"J": float(record.J), "iterations": int(record.n_iterations),
                                  "feasible": bool(record.success)}


def linearize_honours_eps():
    """§5.1.3: a given ``eps`` means central differences of that step (pick (b)), on the default backend."""
    plant = Pendulum()
    x, u = np.array([0.7, 0.2]), np.array([0.1])
    eps = 0.1
    model = plant.linearize(x, u, eps=eps)
    A = np.asarray(model.A() if callable(getattr(model, "A", None)) else model.A, dtype=float)
    fd = np.stack([(plant.f(x + eps * e, u) - plant.f(x - eps * e, u)) / (2 * eps) for e in np.eye(2)], axis=1)
    exact = np.asarray(plant.jacobian("f", "x", x, u, method="jax"), dtype=float)
    gap_fd, gap_exact = float(np.max(np.abs(A - fd))), float(np.max(np.abs(A - exact)))
    return gap_fd < 1e-12 and gap_exact > 1e-6, {"A_minus_fd(eps)": gap_fd, "A_minus_exact": gap_exact}


def jax_run_matches_numpy_run():
    """§5.1.5: no automatic RK4 on JAX: the same call on either backend gives the same run (gate 2)."""
    plant = Pendulum()
    plant.x0 = np.array([1.0, 0.0])
    # An explicit uniform grid of 20 001 points: today picks RK4 on JAX from the point count
    traj_n = plant.compute_trajectory(5.0, n_samples=20001)
    traj_j = plant.compute_trajectory(5.0, n_samples=20001, backend="jax")
    same_grid = traj_n.t.shape == traj_j.t.shape
    gap = float(np.max(np.abs(traj_n.x[:, -1] - traj_j.x[:, -1])))
    return same_grid and gap < 1e-6, {"final_state_gap": gap, "samples": [int(traj_n.t.size), int(traj_j.t.size)]}


def riccati_hold_at_the_interval_mean():
    """§5.1.7: ``lqr_trajectory`` on 41 knots, its gains against the converged sweep (pick (a): A, B at the mean)."""
    from minilink import lqr_trajectory
    from minilink.analysis.riccati import care, riccati_step
    from minilink.core.trajectory import Trajectory

    plant = Pendulum()
    Q, R = np.diag([10.0, 1.0]), np.eye(1)

    def path(t):
        theta = 0.5 * np.pi * (1.0 - np.cos(0.5 * np.pi * t))
        omega = 0.25 * np.pi ** 2 * np.sin(0.5 * np.pi * t)
        return np.stack([theta, omega]), np.atleast_2d(2.0 * np.sin(np.pi * t))

    t = np.linspace(0.0, 2.0, 41)
    X, U = path(t)
    controller = lqr_trajectory(plant, Trajectory(t=t, x=X, u=U), Q, R)
    K = np.asarray(controller.params["K"], dtype=float).reshape(t.size, -1)

    # The converged reference: the same path sampled 100 times finer, mean rule
    tf = np.linspace(0.0, 2.0, 100 * 40 + 1)
    Xf, Uf = path(tf)
    A = np.array([jacobian_fd(plant, x, u, "x") for x, u in zip(Xf.T, Uf.T)])
    B = np.array([jacobian_fd(plant, x, u, "u") for x, u in zip(Xf.T, Uf.T)])
    S = np.empty((tf.size, 2, 2))
    S[-1] = care(A[-1], B[-1], Q, R)
    R_inv = np.linalg.inv(R)
    for k in range(tf.size - 1, 0, -1):
        S[k - 1] = riccati_step(0.5 * (A[k - 1] + A[k]), 0.5 * (B[k - 1] + B[k]), Q, R_inv, S[k], tf[k] - tf[k - 1])
    K_ref = (R_inv @ np.swapaxes(B, 1, 2) @ S)[::100].reshape(t.size, -1)
    gap = float(np.max(np.abs(K - K_ref)))
    return gap < 0.05, {"max_gain_gap_to_converged": gap, "K0": K[0].tolist(), "K0_ref": K_ref[0].tolist()}


def jacobian_fd(plant, x, u, wrt, eps=1e-6):
    """``∂f/∂x`` or ``∂f/∂u`` by central differences on the plant's own ``f``."""
    z = x if wrt == "x" else u
    columns = []
    for e in np.eye(z.size):
        up = plant.f(x + eps * e, u) if wrt == "x" else plant.f(x, u + eps * e)
        down = plant.f(x - eps * e, u) if wrt == "x" else plant.f(x, u - eps * e)
        columns.append((up - down) / (2 * eps))
    return np.stack(columns, axis=1)


def mppi_refuses_control_cost():
    """§5.1.8: ``control_cost=`` is refused (pick (a): the coefficient renamed ``alpha``, today's numbers)."""
    from minilink import PlanningProblem, QuadraticCost
    from minilink.planning import MPPIPlanner

    plant = Pendulum()
    problem = PlanningProblem(plant, cost=QuadraticCost.from_system(plant), x0=np.zeros(2), horizon=1.0,
                              U=plant.input_box)
    try:
        MPPIPlanner(problem, control_cost=1.0, n_rollouts=8)
        refused = False
    except TypeError:
        refused = True
    return refused, {"control_cost_refused": refused}


def loop_engine_matches_the_table():
    """§5.1.10 and planners 1a: the per-node loop (``method="loop"``) is the table's backup written out."""
    from minilink import PlanningProblem, QuadraticCost
    from minilink.planning import DynamicProgrammingPlanner

    plant = Pendulum()
    plant.inputs["u"].lower[0], plant.inputs["u"].upper[0] = -2.0, 2.0
    problem = PlanningProblem(plant, cost=QuadraticCost.from_system(plant), x0=np.zeros(2), U=plant.input_box,
                              X=plant.state.box)
    results = {}
    for method in ("table", "loop"):
        planner = DynamicProgrammingPlanner(problem, x_grid=[15, 15], u_grid=[5], dt=0.1, method=method,
                                            max_iterations=30, tol=1e-9)
        with contextlib.redirect_stdout(io.StringIO()):
            solution = planner.solve()
        results[method] = np.asarray(solution.record.J, dtype=float)
    finite = np.isfinite(results["table"]) & np.isfinite(results["loop"])
    gap = float(np.max(np.abs(results["table"][finite] - results["loop"][finite])))
    return gap < 1e-9, {"table_vs_loop_gap": gap, "cells": int(finite.sum())}


def minimal_realization_survives_a_large_model():
    """§5.1.11: ``transfer_function(minimal=True)`` on a 276-state model does not crash (pick (b): fall back)."""
    from minilink import LTISystem

    rng = np.random.default_rng(3)
    n = 276
    A = -np.diag(rng.uniform(0.5, 50.0, n)) + np.diag(rng.uniform(5.0, 40.0, n - 1), 1)
    B = rng.standard_normal((n, 1))
    C = rng.standard_normal((1, n))
    model = LTISystem(A, B, C, np.zeros((1, 1)))
    try:
        tf = model.transfer_function(minimal=True)
        return True, {"crashed": False, "order": int(np.size(getattr(tf, "den", [])) - 1)}
    except Exception as exc:  # noqa: BLE001
        return False, {"crashed": f"{type(exc).__name__}: {exc}"[:150]}


###############################################################################
# Round 2's kept pieces and round 3's findings (the pick kept: due PASS on both, unless not built)
###############################################################################


def discretized_loop_integrates_jointly():
    """Core 3d (C3 defect 1): ``discretize(loop, 0.1, rk4, substeps=100)`` against the loop's RK4 at 1 ms, 1 s.

    Three ways to step the view: its own ``step``, its compile's ``step``, and ``compute_rollout``.
    """
    from minilink import discretize

    loop = PID(Kp=8.0, Ki=1.0, Kd=2.0) @ Pendulum()
    x0 = np.concatenate([np.zeros(loop.n - 2), [1.0, 0.0]])
    view = discretize(loop, 0.1, solver="rk4", substeps=100)
    loop.x0 = x0
    reference = loop.compute_trajectory(1.0, solver="rk4", dt=1e-3).x[:, -1]
    gaps = {}
    x = x0.copy()
    for k in range(10):
        x = np.asarray(view.step(x, np.zeros(view.m), k), dtype=float)
    gaps["view.step"] = float(np.max(np.abs(x - reference)))
    ev = view.compile()
    x = x0.copy()
    for k in range(10):
        x = np.asarray(ev.step(x, np.zeros(view.m), k, None), dtype=float)
    gaps["view.compile().step"] = float(np.max(np.abs(x - reference)))
    traj = view.compute_rollout(10, x0=x0)
    gaps["view.compute_rollout"] = float(np.max(np.abs(np.asarray(traj.x)[:, -1] - reference)))
    return max(gaps.values()) < 1e-9, gaps


def simulator_keeps_last_debug():
    """Simulation 4: ``Simulator.last_debug`` kept (RULES 2.4; the benchmark reads nfev, njev)."""
    from minilink.simulation.simulator import Simulator

    plant = Pendulum()
    sim = Simulator(plant, tf=1.0, solver="scipy")
    sim.solve()
    debug = getattr(sim, "last_debug", None)
    return debug is not None, {"last_debug": str(debug)[:120]}


def live_session_headless_keywords():
    """Simulation 10: ``game(renderer=None, input=None, tf=, sim_dt=)`` runs and stops at ``tf``."""
    from minilink import CartPole

    plant = CartPole()
    plant.x0 = np.array([0.0, 0.1, 0.0, 0.0])
    traj = plant.game(renderer=None, input=None, tf=1.0, sim_dt=1e-3)
    return abs(float(traj.t[-1]) - 1.0) < 0.05, {"t_end": float(traj.t[-1]), "samples": int(traj.t.size)}


def rrt_on_a_problem_without_an_input_box():
    """Round 3: an RRT on a problem whose ``U`` is a level set of a power output, not a box, builds as today."""
    from minilink import DynamicSystem, PlanningProblem, QuadraticCost
    from minilink.core.backends import array_module
    from minilink.core.fields import OutputField
    from minilink.planning import RRTPlanner

    class Cart(DynamicSystem):
        """``ẍ = u``, its power ``P = u ẋ`` on the port ``"power"``."""

        def __init__(self):
            super().__init__(state_dim=2, input_dim=1, output_dim=2)
            self.add_output_port("power", dim=1, function=self.power, dependencies=("u",), labels=["P"])

        def f(self, x, u, t=0.0, params=None):
            xp = array_module(x, u)
            return xp.stack([x[1], u[0]])

        def power(self, x, u, t=0.0, params=None):
            xp = array_module(x, u)
            return xp.stack([u[0] * x[1]])

    cart = Cart()
    U = OutputField(cart, "power", "P").as_input_set(upper=5.0)
    problem = PlanningProblem(cart, x0=np.zeros(2), cost=QuadraticCost.from_system(cart), horizon=1.0, U=U)
    try:
        RRTPlanner(problem)
        return True, {"built": True}
    except Exception as exc:  # noqa: BLE001
        return False, {"built": f"{type(exc).__name__}: {exc}"[:150]}


def finite_horizon_value_iteration():
    """Planners 2: on a horizon of 1 s the value iteration keeps a law per stage (round 2 rejected the drop).

    Round 2's case (``cleanroom/round2/planners/finite_horizon.py``): the double integrator, a
    41 × 41 grid, 41 inputs, dt = 0.02. Today's staged law gives J(x, 0) = 0.463904 at x = (0.5, 0)
    and J(x, 0.9) = 0.275000; round 1's prototype, which ignored the horizon, gave 0.580127.
    """
    from minilink import DoubleIntegrator, PlanningProblem, QuadraticCost
    from minilink.planning import DynamicProgrammingPlanner

    sys_ = DoubleIntegrator()
    sys_.state.lower, sys_.state.upper = np.array([-2.0, -2.0]), np.array([2.0, 2.0])
    sys_.inputs["u"].lower, sys_.inputs["u"].upper = np.array([-4.0]), np.array([4.0])
    cost = QuadraticCost.from_system(sys_, Q=np.eye(2), R=np.eye(1), S=np.eye(2))
    problem = PlanningProblem(sys_, x0=np.array([0.5, 0.0]), cost=cost, X=sys_.state.box, U=sys_.input_box,
                              horizon=1.0)
    with contextlib.redirect_stdout(io.StringIO()):
        solution = DynamicProgrammingPlanner(problem, x_grid=(41, 41), u_grid=(41,), dt=0.02,
                                             out_of_bound_cost=1e3).solve()
    x = np.array([0.5, 0.0])
    J0 = float(solution.cost_to_go(x, t=0.0))
    J9 = float(solution.cost_to_go(x, t=0.9))
    ok = abs(J0 - 0.463904) < 1e-5 and abs(J9 - 0.275000) < 1e-5
    return ok, {"J(x, 0)": J0, "J(x, 0.9)": J9, "due": [0.463904, 0.275000]}


def place_repeated_pole():
    """Control 12: Ackermann places a repeated pole with one input (GRO501's (−10, −10))."""
    from minilink import DoubleIntegrator, place

    plant = DoubleIntegrator()
    ctl = place(plant, [-10.0, -10.0])
    K = np.asarray(ctl.params["K"], dtype=float).reshape(1, -1)
    lin = plant.linearize()
    A = np.asarray(lin.A() if callable(lin.A) else lin.A, float)
    B = np.asarray(lin.B() if callable(lin.B) else lin.B, float)
    poles = np.sort(np.linalg.eigvals(A - B @ K).real)
    return bool(np.allclose(poles, [-10.0, -10.0], atol=1e-6)), {"K": K.tolist(), "poles": poles.tolist()}


if __name__ == "__main__":
    for name, fn in (
        ("5.1.1 swing-up feasible at the default maxiter [ruled out: today]", swing_up_converges),
        ("5.1.3 linearize(eps=) is central differences of eps [ruled out: today]", linearize_honours_eps),
        ("5.1.5 the default run on JAX equals the run on NumPy [ruled out: today]", jax_run_matches_numpy_run),
        ("5.1.7 lqr_trajectory on 41 knots within 0.05 of the converged gains [ruled out: today]",
         riccati_hold_at_the_interval_mean),
        ("5.1.8 MPPI refuses control_cost= [ruled out: today]", mppi_refuses_control_cost),
        ("5.1.10 the loop engine equals the table engine [kept: both]", loop_engine_matches_the_table),
        ("5.1.11 minimal=True survives a 276-state model [ruled out: today; pick (b) not built]",
         minimal_realization_survives_a_large_model),
        ("core 3d discretize(loop, substeps=100) integrates the loop jointly [kept: both]",
         discretized_loop_integrates_jointly),
        ("sim 4 Simulator.last_debug kept [kept: both]", simulator_keeps_last_debug),
        ("sim 10 the live session's headless keywords [kept: both]", live_session_headless_keywords),
        ("round 3: RRT on a problem whose U is not a box [kept: today's behaviour]",
         rrt_on_a_problem_without_an_input_box),
        ("control 12 place() puts a repeated pole with one input [kept: both]", place_repeated_pole),
        ("planners 2 the finite-horizon law per stage, J(x, 0) and J(x, 0.9) [ruled out: round 1]",
         finite_horizon_value_iteration),
    ):
        check(name, fn)
    lib.save(__file__)
