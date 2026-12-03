"""The area's most demanding requirement scripts, through the prototype and through today's minilink.

Run from the worktree root, headless:

    MINILINK_HEADLESS=1 MPLBACKEND=Agg PYTHONPATH=$PWD python cleanroom/trajopt/run_requirements.py [name ...]

Each section rebuilds the script's problem, runs the area's part through both,
prints the numbers side by side with the stated tolerance, and writes them to
``cleanroom/trajopt/results/<name>.json``. Seeds are the scripts' own.
"""

import json
import pathlib
import sys
import time

import numpy as np

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE / "prototype"))

import problem as proto_problem  # noqa: E402
import program as proto_program  # noqa: E402
import trajopt as proto_trajopt  # noqa: E402

import minilink as ml  # noqa: E402

RESULTS = HERE / "results"


def report(name, rows, tolerance):
    """Print ``rows`` (quantity, prototype, today) and the tolerance; write them as JSON."""
    print(f"\n=== {name} ===  tolerance: {tolerance}")
    for quantity, proto, today in rows:
        print(f"{quantity:>40}  prototype {fmt(proto):>32}   today {fmt(today):>32}")
    RESULTS.mkdir(exist_ok=True)
    data = {"tolerance": tolerance, "rows": [[q, jsonable(p), jsonable(t)] for q, p, t in rows]}
    (RESULTS / f"{name}.json").write_text(json.dumps(data, indent=1))


def fmt(value):
    if isinstance(value, (list, tuple, np.ndarray)):
        return np.array2string(np.asarray(value, dtype=float), precision=4, suppress_small=True)
    if isinstance(value, float):
        return f"{value:.6g}"
    return str(value)


def jsonable(value):
    if isinstance(value, np.ndarray):
        return value.tolist()
    if isinstance(value, (np.floating, np.integer)):
        return value.item()
    if isinstance(value, (list, tuple)):
        return [jsonable(v) for v in value]
    return value


###############################################################################
# 1. examples/cartpole_swingup_trajopt.py
###############################################################################


def cartpole_swingup():
    def build(PlanningProblem):
        plant = ml.CartPole()
        plant.inputs["u"].lower[0] = -10.0
        plant.inputs["u"].upper[0] = 10.0
        x_goal = np.array([0.0, np.pi, 0.0, 0.0])
        cost = ml.QuadraticCost.from_system(plant, Q=np.diag([1.0, 1.0, 0.0, 0.0]), R=np.diag([0.01]), x_bar=x_goal)
        problem = PlanningProblem(
            plant, x0=np.zeros(4), Xf=ml.SingletonSet(x_goal), cost=cost, X=plant.state.box, U=plant.input_box, horizon=4.0
        )
        return plant, problem

    out = {}
    for side, PlanningProblem, Planner in (
        ("prototype", proto_problem.PlanningProblem, proto_trajopt.TrajectoryOptimizationPlanner),
        ("today", ml.PlanningProblem, ml.TrajectoryOptimizationPlanner),
    ):
        plant, problem = build(PlanningProblem)
        start = time.perf_counter()
        solution = Planner(problem, n_steps=40, transcription="direct_collocation", backend="jax").solve()
        wall = time.perf_counter() - start
        plan = solution.trajectory

        # Feedback along the plan, the script's second half (today's lqr_trajectory on either plan)
        plant.x0 = np.array([0.5, 0.3, 0.0, 0.0])
        controller = ml.lqr_trajectory(plant, plan, Q=np.diag([1.0, 10.0, 1.0, 1.0]), R=np.diag([1.0]))
        traj = (controller @ plant).compute_trajectory(tf=8.0)
        converged = Planner(
            problem, n_steps=40, transcription="direct_collocation", backend="jax", options={"maxiter": 500}
        ).solve()
        out[side] = {
            "J (maxiter 500, converged)": converged.record.J,
            "success (maxiter 500)": converged.record.success,
            "J": solution.record.J,
            "success": solution.record.success,
            "n_iterations": solution.record.n_iterations,
            "max defect": getattr(solution.record, "max_equality_violation", None),
            "x(tf) of the plan": plan.x[:, -1],
            "closed loop x(8 s)": traj.of("plant").x[:, -1],
            "wall time [s]": wall,
        }
    rows = [(k, out["prototype"][k], out["today"][k]) for k in out["prototype"]]
    report("cartpole_swingup_trajopt", rows, "converged J within 1e-5 relative (the same trapezoidal scheme); at the script's 100 iterations J within 10 % (both stop unconverged); closed-loop x(8 s) within 0.05 rad of the upright")


###############################################################################
# 2. examples/pendulum_pid_autotuning.py
###############################################################################


def pid_autotuning():
    import jax

    TF, DT, R_REF = 5.0, 0.01, 1.0
    out = {}
    for side, PlanningProblem, Optimizer in (
        ("prototype", proto_problem.PlanningProblem, proto_program.Optimizer),
        ("today", ml.PlanningProblem, ml.Optimizer),
    ):
        plant = ml.Pendulum()
        u_ss = plant.params["m"] * plant.params["gravity"] * plant.params["l"] * np.sin(R_REF)
        cost = ml.QuadraticCost.from_system(
            plant, Q=np.diag([1.0 / TF, 0.0]), R=0.01 / TF * np.eye(1), x_bar=np.array([R_REF, 0.0]), u_bar=np.array([u_ss])
        )
        problem = PlanningProblem(plant, cost=cost, horizon=TF)
        diagram = ml.PID(Kp=1.0, Ki=0.0, Kd=1.0) % DT @ plant
        J = problem.compile(diagram, substeps=1)
        start = J.params
        start["r"] = np.array([R_REF])
        J_start = float(np.asarray(J.evaluate(start).J).reshape(-1)[0])
        if side == "prototype":
            rectangle = problem.compile(diagram, substeps=1, quadrature="rectangle")
            J_rectangle = float(np.asarray(rectangle.evaluate(start).J).reshape(-1)[0])
        else:
            J_rectangle = None
        grad = jax.grad(J)(start)["controller"]
        program = J.program(["controller.Kp", "controller.Ki", "controller.Kd"], params=start)
        t = time.perf_counter()
        best = Optimizer(program, method="auto").solve()
        wall = time.perf_counter() - t
        tuned = program.unpack(best.z)
        J_tuned = float(np.asarray(J.evaluate(tuned).J).reshape(-1)[0])
        out[side] = {
            "J before": J_start,
            "J before, the rectangle rule (design.md)": J_rectangle,
            "dJ/dKp, dJ/dKi, dJ/dKd": np.concatenate([np.ravel(grad[k]) for k in ("Kp", "Ki", "Kd")]),
            "tuned Kp, Ki, Kd": np.asarray(best.z),
            "J tuned": J_tuned,
            "optimizer wall time [s]": wall,
        }
    rows = [(k, out["prototype"][k], out["today"][k]) for k in out["prototype"]]
    report("pendulum_pid_autotuning", rows, "byte-identical expected where both integrate the cost beside the state (the same core rollout); the rectangle-rule row (the first design) within 1e-3 relative")


###############################################################################
# 3. examples/pendulum_compare_planner.py
###############################################################################


def compare_planner():
    plant = ml.Pendulum()
    plant.state.lower = np.array([-2.0 * np.pi, -8.0])
    plant.state.upper = np.array([2.0 * np.pi, 8.0])
    x_up = np.array([np.pi, 0.0])
    cost = ml.QuadraticCost.from_system(plant, x_bar=x_up, Q=np.eye(2), R=0.1 * np.eye(1))
    sets = dict(x0=np.zeros(2), cost=cost, X=plant.state.box, U=plant.input_box, Xf=ml.BallSet(x_up, 0.3), horizon=5.0)
    today_problem = ml.PlanningProblem(plant, **sets)
    proto = proto_problem.PlanningProblem(plant, **sets)

    # The other areas' planners, on today's problem
    lqr = ml.LQRPlanner(today_problem).solve()
    vi = ml.DynamicProgrammingPlanner(
        today_problem.replace(horizon=None), x_grid=(101, 101), u_grid=(21,), dt=0.05, tol=0.1, max_iterations=2000, out_of_bound_cost=500.0
    ).solve()
    torques = [np.array([tau]) for tau in (-5.0, -2.0, 0.0, 2.0, 5.0)]
    rrt = ml.RRTPlanner(today_problem, extender=ml.KinodynamicExtender(controls=torques, horizon=0.3, n_steps=6), seed=0, max_iterations=20000).solve()

    # Trajectory optimization, on NumPy as the script, by each side
    trajopt = {
        "prototype": proto_trajopt.TrajectoryOptimizationPlanner(proto, n_steps=25, transcription="direct_collocation").solve(),
        "today": ml.TrajectoryOptimizationPlanner(today_problem, n_steps=25, transcription="direct_collocation").solve(),
    }
    tracked = {side: ml.lqr_trajectory(plant, sol.trajectory, Q=np.diag([10.0, 1.0]), R=np.eye(1)) for side, sol in trajopt.items()}

    rows = [("TrajOpt plan J", trajopt["prototype"].record.J, trajopt["today"].record.J)]
    rectangle = proto.compare(
        LQR=lqr, VI=vi, RRT=rrt, TrajOpt=trajopt["prototype"], TrajOpt_tracked=tracked["prototype"], dt=0.01, quadrature="rectangle"
    )
    for name, evaluation in rectangle.evaluations.items():
        rows.append((f"nominal {name} J, rectangle rule at 0.01 s (design.md)", float(np.mean(np.asarray(evaluation.J))), None))
    for label, n_trials, p_judge, t_judge in (
        ("nominal", None, proto, today_problem),
        ("100 starts", 100, proto.replace(x0=ml.Uniform([-0.2, -0.5], [0.2, 0.5])), today_problem.replace(x0=ml.Uniform([-0.2, -0.5], [0.2, 0.5]))),
    ):
        entries = {"LQR": lqr, "VI": vi, "RRT": rrt}
        t = time.perf_counter()
        mine = p_judge.compare(n_trials=n_trials, **entries, TrajOpt=trajopt["prototype"], TrajOpt_tracked=tracked["prototype"])
        t_mine = time.perf_counter() - t
        t = time.perf_counter()
        theirs = t_judge.compare(n_trials=n_trials, **entries, TrajOpt=trajopt["today"], TrajOpt_tracked=tracked["today"])
        t_theirs = time.perf_counter() - t
        for name in ("LQR", "VI", "RRT", "TrajOpt", "TrajOpt_tracked"):
            a, b = mine.evaluations[name], theirs.evaluations[name]
            rows.append((f"{label} {name} E[J]", float(np.mean(np.asarray(a.J))), float(np.mean(np.asarray(b.J)))))
            rows.append((f"{label} {name} success rate", a.success_rate, float(b.success_rate)))
        rows.append((f"{label} judge wall time [s]", t_mine, t_theirs))
        if n_trials is not None:
            # The same entries on today's draws (today names a stream per consumer; the prototype draws the law once)
            draws = np.asarray(t_judge.realize(0, n_trials)["x0"])
            for name, entry in {**entries, "TrajOpt": trajopt["prototype"], "TrajOpt_tracked": tracked["prototype"]}.items():
                J = p_judge.compile(entry)
                params = J.params
                params["x0"] = draws
                mean = float(np.mean(np.asarray(J.evaluate(params).J)))
                rows.append((f"{label} {name} E[J] on today's draws", mean, float(np.mean(np.asarray(theirs.evaluations[name].J)))))
    report("pendulum_compare_planner", rows, "the same controller scored by both judges within 1e-6 relative where both integrate the cost beside the state on the same step; the rectangle rows (the first design) within 5 %; MC means within 3 σ/√K")


###############################################################################
# 4. examples/racecar_dynamic_mpc.py, its planner in a receding horizon
###############################################################################


def racecar_mpc():
    from minilink.planning import (
        ReferenceTrack,
        circuit_waypoints,
        from_waypoints,
        mount,
        point_probe,
        quadratic_hinge,
    )

    V_TARGET, TF = 5.5, 8.0
    path = circuit_waypoints(length=6.0, width=4.0, radius=1.0)
    planned_track = ReferenceTrack(from_waypoints(path), half_width=0.4)
    model = ml.UdeSRacecarDyn()
    r_r, delta_max, P_max = model.params["r_r"], model.params["delta_max"], model.params["P_max"]
    model.state.lower[6:9] = [0.0, -delta_max, -P_max]
    model.state.upper[6:9] = [3.0 * V_TARGET / r_r, delta_max, P_max]
    p_cruise = 15.0
    centre = mount(point_probe(), on=model)
    x_target = np.zeros(model.n)
    x_target[3], x_target[6], x_target[8] = V_TARGET, V_TARGET / r_r, p_cruise
    cost = ml.QuadraticCost.from_system(
        model,
        Q=np.diag([0.0, 0.0, 0.0, 4.0, 1.0, 0.0, 0.0, 2.0, 0.0]),
        R=np.diag([0.0005, 60.0]),
        S=np.diag([0.0, 0.0, 0.0, 8.0, 2.0, 0.0, 0.0, 2.0, 0.0]),
        x_bar=x_target,
        u_bar=np.array([p_cruise, 0.0]),
    ) + planned_track.corridor_field(centre).as_cost(weight=400.0, shaping=quadratic_hinge())
    heading = np.arctan2(path[1, 1] - path[0, 1], path[1, 0] - path[0, 0])
    x0 = np.zeros(model.n)
    x0[0:3] = [path[0, 0] - 0.1 * np.sin(heading), path[0, 1] + 0.1 * np.cos(heading), heading]
    x0[8] = p_cruise
    sets = dict(x0=x0, cost=cost, X=model.state.box, U=model.input_box, horizon=1.2)
    options = dict(n_steps=12, backend="jax", method="slsqp", options={"maxiter": 60, "ftol": 0.3})

    # The prototype's face driven by a receding loop written out: solve from the measured
    # state each 0.1 s, warm-started from the last plan shifted; the command held over the period
    planner = proto_trajopt.TrajectoryOptimizationPlanner(proto_problem.PlanningProblem(model, **sets), **options)
    car = ml.UdeSRacecarDyn().compile(backend="numpy")
    period, dt = 0.1, 0.002
    x, t, z = x0.copy(), 0.0, None
    xs, solve_times, failures = [x.copy()], [], 0
    start = time.perf_counter()
    while t < TF - 1e-9:
        p = planner.params
        p["x0"], p["t0"] = x, t
        z_guess = planner.initial(p) if z is None else planner.shift(z, t)
        z, status = planner.solve_z(p, z_guess)
        solve_times.append(status["solve_time_s"])
        failures += not status["success"]
        u = planner.command(z, t)
        x = np.asarray(car.rollout(x, np.tile(u, (int(round(period / dt)), 1)), t, dt, None))[-1]
        t += period
        xs.append(x.copy())
    proto_wall = time.perf_counter() - start
    xs = np.array(xs)
    proto_cost = float(sum(cost.g(xi, np.zeros(2)) for xi in xs) * period)

    # Today: the script's MPC block on the same planner
    from minilink.control import ModelPredictiveController

    today_planner = ml.TrajectoryOptimizationPlanner(ml.PlanningProblem(model, **sets), **options)
    mpc = ModelPredictiveController(today_planner, delay=False)
    car_today = ml.UdeSRacecarDyn()
    car_today.x0 = x0.copy()
    start = time.perf_counter()
    traj = ((mpc % 0.1) @ car_today).compute_trajectory(tf=TF, dt=dt)
    today_wall = time.perf_counter() - start
    lap = traj.of("plant")
    ticks = np.round(np.arange(0.0, TF + 1e-9, period) / dt).astype(int)
    today_xs = lap.x[:, np.minimum(ticks, lap.x.shape[1] - 1)].T
    today_cost = float(sum(cost.g(xi, np.zeros(2)) for xi in today_xs) * period)

    def progress(states):
        return float(np.sum(np.linalg.norm(np.diff(states[:, :2], axis=0), axis=1)))

    rows = [
        ("x, y, heading at 8 s", xs[-1, :3], today_xs[-1, :3]),
        ("path length driven [m]", progress(xs), progress(today_xs)),
        ("mean speed [m/s]", float(np.mean(xs[:, 3])), float(np.mean(today_xs[:, 3]))),
        ("state cost on the 0.1 s ticks", proto_cost, today_cost),
        ("solves flagged infeasible", failures, None),
        ("mean solve time [s]", float(np.mean(solve_times)), None),
        ("wall time of the run [s]", proto_wall, today_wall),
    ]
    report("racecar_dynamic_mpc", rows, "a different loop (a receding horizon written out vs the MPC block): path length and mean speed within 10 %")


SECTIONS = {
    "cartpole_swingup_trajopt": cartpole_swingup,
    "pendulum_pid_autotuning": pid_autotuning,
    "pendulum_compare_planner": compare_planner,
    "racecar_dynamic_mpc": racecar_mpc,
}

if __name__ == "__main__":
    for name in sys.argv[1:] or SECTIONS:
        SECTIONS[name]()
