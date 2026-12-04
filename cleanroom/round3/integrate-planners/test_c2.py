"""The round-2 amendments stage C2 built, each checked on today's library and on the integrated prototype.

    MINILINK_HEADLESS=1 MPLBACKEND=Agg PYTHONPATH=$PWD python cleanroom/round3/integrate-planners/test_c2.py today
    MINILINK_HEADLESS=1 MPLBACKEND=Agg PYTHONPATH=$PWD python cleanroom/round3/integrate-planners/test_c2.py integrated
    python cleanroom/round3/integrate-planners/test_c2.py compare

Each run writes test_c2_<side>.json (the numbers); ``compare`` prints them side by side with the
verdict of each check. Every number is computed in the run, nothing is copied from a report.
"""

import json
import sys
import time
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
SIDE = sys.argv[1] if len(sys.argv) > 1 else "integrated"


def main():
    if SIDE == "compare":
        return compare()
    if SIDE == "integrated":
        sys.path.insert(0, str(ROOT / "cleanroom" / "integrated"))
        import integrated.activate as activate

        activate.install()
    out = {}
    for check in (finite_horizon_vi, vi_engines, mppi_alpha, rrt_record, trajopt_transcriptions, trajopt_face,
                  lqr_trajectory_mean, lqr_trajectory_convergence, finite_horizon_tail, pid_family, nested_box_input):
        start = time.perf_counter()
        try:
            out[check.__name__] = check()
        except Exception as exc:  # noqa: BLE001 - a failed check is a result
            out[check.__name__] = {"error": f"{type(exc).__name__}: {exc}"[:400]}
        out[check.__name__]["wall_s"] = round(time.perf_counter() - start, 2)
        print(check.__name__, out[check.__name__])
    (HERE / f"test_c2_{SIDE}.json").write_text(json.dumps(out, indent=1, default=float))


###############################################################################
# The checks
###############################################################################


def double_integrator(horizon=1.0):
    from minilink import DoubleIntegrator, PlanningProblem, QuadraticCost

    sys_ = DoubleIntegrator()
    sys_.state.lower = np.array([-2.0, -2.0])
    sys_.state.upper = np.array([2.0, 2.0])
    sys_.inputs["u"].lower = np.array([-4.0])
    sys_.inputs["u"].upper = np.array([4.0])
    cost = QuadraticCost.from_system(sys_, Q=np.eye(2), R=np.eye(1), S=np.eye(2))
    return PlanningProblem(sys_, x0=np.array([0.5, 0.0]), cost=cost, X=sys_.state.box, U=sys_.input_box,
                           horizon=horizon)


def finite_horizon_vi():
    """Planners 2: on a horizon T the planner takes N = T/dt backups from J_N = h, the law per stage (round 2: today 0.463904 at x = [0.5, 0])."""
    from minilink import DynamicProgrammingPlanner

    planner = DynamicProgrammingPlanner(double_integrator(), x_grid=(41, 41), u_grid=(41,), dt=0.02,
                                        out_of_bound_cost=1e3)
    solution = planner.solve()
    t, J_stages, pi_stages = solution.record.schedule
    grid = planner.grid
    J0 = [float(grid.interpolate(J_stages[0], np.array([x]))[0]) for x in ([0.5, 0.0], [0.0, 0.5], [-0.4, 0.3])]
    i9 = int(round(0.9 / 0.02))
    J9 = float(grid.interpolate(J_stages[i9], np.array([[0.5, 0.0]]))[0])
    u = [np.asarray(solution.controller.ctl(None, np.array([1.0, 0.5]), s)).tolist() for s in (0.0, 0.5, 0.95)]
    return {"n_stages": int(len(J_stages)), "J0": J0, "J_0.9": J9, "u_at_[1,0.5]_t0,0.5,0.95": u,
            "J_stages": np.asarray(J_stages).tolist()}


def vi_engines():
    """Planners 1: the table, the per-node loop and the JAX engine give one J on the pendulum's 41 x 41 grid."""
    from minilink import (
        DynamicProgrammingPlanner,
        Pendulum,
        PlanningProblem,
        QuadraticCost,
    )

    plant = Pendulum()
    plant.state.lower = np.array([-np.pi, -6.0])
    plant.state.upper = np.array([np.pi, 6.0])
    plant.inputs["u"].lower = np.array([-3.0])
    plant.inputs["u"].upper = np.array([3.0])
    problem = PlanningProblem(plant, cost=QuadraticCost.from_system(plant), U=plant.input_box, X=plant.state.box)
    out, Js = {}, {}
    for name, kwargs in (("table", {}), ("loop", {"method": "loop"}), ("jax", {"backend": "jax"})):
        try:
            planner = DynamicProgrammingPlanner(problem, x_grid=(41, 41), u_grid=(11,), dt=0.05, **kwargs)
        except TypeError as exc:
            out[name] = f"refused: {exc}"[:200]
            continue
        start = time.perf_counter()
        solution = planner.solve_steps(20) if hasattr(planner, "solve_steps") else planner.solve()
        out[f"{name}_s"] = round(time.perf_counter() - start, 3)
        Js[name] = np.asarray(solution.record.J)
    for name in Js:
        out[f"max|J_{name} - J_table|"] = float(np.max(np.abs(Js[name] - Js["table"])))
    return out


def racecar_mppi_problem():
    from minilink import KinematicBicycle, PlanningProblem, QuadraticCost

    model = KinematicBicycle()
    model.inputs["u"].lower = np.array([0.0, -0.5])
    model.inputs["u"].upper = np.array([3.0, 0.5])
    x_goal = np.array([5.0, 2.0, 0.0])
    cost = QuadraticCost.from_system(model, Q=np.diag([1.0, 1.0, 0.1]), R=np.diag([0.1, 0.1]), x_bar=x_goal)
    return PlanningProblem(model, x0=np.zeros(3), cost=cost, U=model.input_box, horizon=1.0)


def mppi_alpha():
    """Defect 8, pick (a): today's control_cost=1.0 is the prototype's alpha=1.0, the same numbers; the old name is refused."""
    from minilink.planning import MPPIPlanner

    common = dict(dt=0.1, n_rollouts=512, temperature=0.05, noise=np.square([0.3, 0.15]))
    out = {}
    if SIDE == "today":
        planner = MPPIPlanner(racecar_mppi_problem(), control_cost=1.0, **common)
    else:
        try:
            MPPIPlanner(racecar_mppi_problem(), control_cost=1.0, **common)
            out["control_cost_refused"] = False
        except TypeError as exc:
            out["control_cost_refused"] = str(exc)[:120]
        planner = MPPIPlanner(racecar_mppi_problem(), alpha=1.0, **common)
    planner.seed = 0
    solution = planner.solve()
    out["J_plan"] = float(np.asarray(solution.record.J if hasattr(solution.record, "J") else np.nan))
    out["u0"] = np.asarray(solution.trajectory.u[:, 0]).tolist()
    out["x_end"] = np.asarray(solution.trajectory.x[:, -1]).tolist()
    return out


def rrt_record():
    """Defect 9, pick (b): the record reports the path's ∫ g dt beside its duration."""
    from minilink import (
        KinodynamicExtender,
        Pendulum,
        PlanningProblem,
        QuadraticCost,
        RRTPlanner,
    )
    from minilink.core.sets import BallSet

    plant = Pendulum()
    plant.state.lower = np.array([-2 * np.pi, -8.0])
    plant.state.upper = np.array([2 * np.pi, 8.0])
    plant.inputs["u"].lower = np.array([-5.0])
    plant.inputs["u"].upper = np.array([5.0])
    problem = PlanningProblem(plant, x0=np.zeros(2), cost=QuadraticCost.from_system(plant, x_bar=np.array([np.pi, 0])),
                              X=plant.state.box, U=plant.input_box, Xf=BallSet(np.array([np.pi, 0.0]), 0.5))
    torques = [np.array([tau]) for tau in (-5.0, 0.0, 5.0)]
    solution = RRTPlanner(problem, extender=KinodynamicExtender(controls=torques, horizon=0.3, n_steps=6),
                          seed=0).solve()
    record = solution.record
    traj = solution.trajectory
    g = np.array([problem.cost.g(traj.x[:, k], traj.u[:, k], traj.t[k]) for k in range(traj.t.size)])
    integral = float(np.sum(0.5 * (g[1:] + g[:-1]) * np.diff(traj.t)))
    return {"reached": bool(record.success), "path_cost": float(record.path_cost),
            "duration": float(getattr(record, "duration", traj.t[-1] - traj.t[0])),
            "trapezoid_integral_g_on_path": integral, "n_nodes": int(record.n_nodes)}


def pendulum_problem(horizon=1.0):
    from minilink import Pendulum, PlanningProblem, QuadraticCost

    plant = Pendulum()
    return PlanningProblem(plant, cost=QuadraticCost.from_system(plant), x0=np.array([1.0, 0.0]),
                           horizon=horizon, U=plant.input_box)


def swing_up_problem():
    """The pendulum from rest to upright in 2 s, the goal a point: a plan whose input saturates."""
    from minilink import Pendulum, PlanningProblem, QuadraticCost
    from minilink.core.sets import SingletonSet

    plant = Pendulum()
    return PlanningProblem(plant, cost=QuadraticCost.from_system(plant), x0=np.zeros(2), horizon=2.0,
                           U=plant.input_box, Xf=SingletonSet(np.array([np.pi, 0.0])))


def trajopt_transcriptions():
    """Trajopt 2 and 3: the three transcriptions on NumPy and JAX; multiple shooting matches single shooting (round 2: to 8.3e-7)."""
    from minilink.planning import TrajectoryOptimizationPlanner

    out = {}
    for transcription in ("direct_collocation", "multiple_shooting", "single_shooting"):
        for backend in ("numpy", "jax"):
            planner = TrajectoryOptimizationPlanner(pendulum_problem(), n_steps=10, transcription=transcription,
                                                    backend=backend)
            solution = planner.solve()
            out[f"{transcription}/{backend}"] = {"J": float(solution.record.J),
                                                 "u": np.asarray(solution.trajectory.u).ravel().tolist()}
    out["|J_ms - J_ss| numpy"] = abs(out["multiple_shooting/numpy"]["J"] - out["single_shooting/numpy"]["J"])
    return out


def trajopt_face():
    """Trajopt 1 and 7: the face solves at a new start from its tree (no rebuild), as the planner on the edited problem does."""
    from minilink.planning import TrajectoryOptimizationPlanner

    planner = TrajectoryOptimizationPlanner(pendulum_problem(), n_steps=10, backend="jax")
    face = planner.compile()
    P = face.params
    P["x0"] = np.array([0.5, 0.0])
    z, status = face.solve(P)
    problem = pendulum_problem()
    problem.params["x0"] = np.array([0.5, 0.0])
    direct = TrajectoryOptimizationPlanner(problem, n_steps=10, backend="jax").solve()
    u_face = np.asarray(face.solution(z, P, status).trajectory.u)
    return {"n_z": int(face.n_z), "J_face": float(status["J"]), "J_planner": float(direct.record.J),
            "max|u_face - u_planner|": float(np.max(np.abs(u_face - np.asarray(direct.trajectory.u)))),
            "face_names": sorted(n for n in ("n_z", "params", "initial", "solve", "shift", "command",
                                             "prediction", "solution", "pack") if hasattr(face, n))}


def lqr_trajectory_mean():
    """Defect 7, pick (a): the Riccati sweep along a path with A, B at each interval's mean; K(0) moves."""
    from minilink import lqr_trajectory
    from minilink.planning import TrajectoryOptimizationPlanner

    problem = swing_up_problem()
    solution = TrajectoryOptimizationPlanner(problem, n_steps=40, options={"maxiter": 500}).solve()
    plan = solution.trajectory
    ctl = lqr_trajectory(problem.sys, plan, np.diag([10.0, 1.0]), np.eye(1))
    K = np.asarray(ctl.params["K"])
    return {"plan_success": bool(solution.record.success), "plan_x_end": np.asarray(plan.x[:, -1]).tolist(),
            "plan_u_head": np.asarray(plan.u).ravel()[:5].tolist(), "K0": K[0].ravel().tolist(),
            "K_mid": K[K.shape[0] // 2].ravel().tolist(), "K_end": K[-1].ravel().tolist()}


def lqr_trajectory_convergence():
    """Defect 7: the coarse sweep against the same sweep on the plan resampled 20 times finer (both rules converge to it)."""
    from minilink import lqr_trajectory
    from minilink.core.trajectory import Trajectory
    from minilink.planning import TrajectoryOptimizationPlanner

    problem = swing_up_problem()
    plan = TrajectoryOptimizationPlanner(problem, n_steps=40, options={"maxiter": 500}).solve().trajectory
    t_fine = np.linspace(plan.t[0], plan.t[-1], 20 * (plan.t.size - 1) + 1)
    fine = Trajectory(t=t_fine, x=np.stack([np.interp(t_fine, plan.t, row) for row in plan.x]),
                      u=np.stack([np.interp(t_fine, plan.t, row) for row in plan.u]))
    Q, R = np.diag([10.0, 1.0]), np.eye(1)
    K_coarse = np.asarray(lqr_trajectory(problem.sys, plan, Q, R).params["K"])
    K_fine = np.asarray(lqr_trajectory(problem.sys, fine, Q, R).params["K"])[::20]
    gap = np.abs(K_coarse - K_fine)
    return {"K0_coarse": K_coarse[0].ravel().tolist(), "K0_fine": K_fine[0].ravel().tolist(),
            "max|K_coarse - K_fine| over the knots": float(gap.max()),
            "mean|K_coarse - K_fine| over the knots": float(gap.mean())}


def finite_horizon_tail():
    """Control 4: one TrajectoryFeedback; past the horizon the stationary gain when after='stationary' (round 2: 31.3 off without it)."""
    from minilink import CartPole, linearize, lqr_finite_horizon, lqr_gain

    plant = CartPole()
    x_bar = np.array([0.0, np.pi, 0.0, 0.0])
    lti = linearize(plant, x_bar, np.zeros(1))
    Q, R, S_f, T = np.diag([10.0, 10.0, 1.0, 1.0]), np.eye(1), np.zeros((4, 4)), 4.0
    rng = np.random.default_rng(0)
    xs = x_bar + rng.normal(scale=0.3, size=(50, 4))
    out = {}
    K_inf = lqr_gain(lti.A(), lti.B(), Q, R)
    for after in ("hold", "stationary"):
        block = lqr_finite_horizon(lti, Q, R, S_f, T, after=after)
        n_in = block.inputs[next(iter(block.inputs))].dim
        us_in, us_past = [], []
        for x in xs:
            u_vec = np.concatenate([x, x_bar]) if sum(p.dim for p in block.inputs.values()) > n_in else x
            us_in.append(np.asarray(block.ctl(None, u_vec, 1.0)).tolist())
            us_past.append(np.asarray(block.ctl(None, u_vec, 6.0)).tolist())
        out[after] = {"type": type(block).__name__, "u_inside": us_in[:3], "u_past": us_past[:3],
                      "max|u_past - u_stationary|": float(np.max(np.abs(np.array(us_past).ravel()
                                                                        + (K_inf @ (xs - x_bar).T).ravel())))}
    return out


def pid_family():
    """Control 11: PI, PD and PID as three classes with their own equations; the closed loop from a tilted start, both port forms."""
    from minilink import PD, PI, PID, Pendulum

    pendulum = Pendulum()
    H = pendulum.transfer_function(x_bar=pendulum.find_equilibrium(x_guess=np.array([0.1, 0.0])))
    out = {}
    for name, law in (("PID", lambda ports: PID(20.0, 5.0, 3.0, 0.05, ports=ports, u_min=-8, u_max=8)),
                      ("PI", lambda ports: PI(20.0, 5.0, ports=ports, u_min=-8, u_max=8)),
                      ("PD", lambda ports: PD(20.0, 3.0, 0.05, ports=ports))):
        for ports in ("error", "reference"):
            loop = law(ports) @ H
            x0 = np.zeros(loop.n)
            x0[-H.n:] = 0.8
            traj = loop.compute_trajectory(tf=3.0, dt=0.01, solver="rk4", x0=x0)
            out[f"{name}/{ports}"] = {"x_end": np.asarray(traj.x[:, -1]).tolist(),
                                      "state_dim": int(loop.n), "params": sorted(loop.subsystems["controller"].params)
                                      if "controller" in getattr(loop, "subsystems", {}) else None}
    return out


def nested_box_input():
    """The compile reads a nested box's whole input by path (the MPC overlays and a recorded plant:u need it)."""
    from minilink import DoubleIntegrator, Gain
    from minilink.core.diagram import DiagramSystem

    inner = DiagramSystem()
    inner.add_subsystem(Gain(np.array([[2.0]])), "k")
    inner.add_input_port("v", dim=1)
    inner.connect("input", "v", "k", "u")
    inner.connect_new_output_port("k", "y", "y")
    outer = DiagramSystem()
    outer.add_subsystem(inner, "box")
    outer.add_subsystem(DoubleIntegrator(), "plant")
    outer.add_input_port("r", dim=1)
    outer.connect("input", "r", "box", "v")
    outer.connect("box", "y", "plant", "u")
    try:
        compiled = outer.compile()
        value = np.asarray(compiled.input_of("box", np.zeros(2), np.array([3.0]))).tolist()
    except Exception as exc:  # noqa: BLE001 - today's compile answers differently
        value = f"{type(exc).__name__}: {exc}"[:160]
    return {"box_input_at_r=3": value}


###############################################################################
# Comparison
###############################################################################


def compare():
    a = json.loads((HERE / "test_c2_today.json").read_text())
    b = json.loads((HERE / "test_c2_integrated.json").read_text())
    for check in a:
        print(f"== {check}")
        for key in sorted(set(a[check]) | set(b.get(check, {}))):
            if key == "J_stages":
                ja, jb = np.asarray(a[check].get(key, np.nan)), np.asarray(b[check].get(key, np.nan))
                gap = float(np.max(np.abs(ja - jb))) if ja.shape == jb.shape else f"shapes {ja.shape} {jb.shape}"
                print(f"   {key}: max |today - integrated| = {gap}")
                continue
            print(f"   {key}: today {short(a[check].get(key))} | integrated {short(b.get(check, {}).get(key))}")


def short(value):
    text = json.dumps(value, default=float)
    return text if len(text) < 220 else text[:220] + "…"


if __name__ == "__main__":
    main()
