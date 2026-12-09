"""
A seeded capture of every long algorithm, for a byte-for-byte comparison of two trees.

Each case runs in its own process and writes the numbers it produced, without any timing
field, to ``<out>/<case>.json``; two captures of one tree are byte-identical, so ``cmp`` (or
``--compare``) between two trees shows which case moved. The same cases are timed by
``core_speed.py``.

    MINILINK_HEADLESS=1 python benchmarks/manual/core_capture.py --root . --out /tmp/a
    MINILINK_HEADLESS=1 python benchmarks/manual/core_capture.py --root ../base --out /tmp/b
    python benchmarks/manual/core_capture.py --compare /tmp/a /tmp/b
"""

import argparse
import dataclasses
import inspect
import json
import math
import os
import subprocess
import sys
import time
from pathlib import Path

import numpy as np

# Field names that hold a duration or a wall-clock reading, left out of a capture
TIMING_WORDS = ("time", "wall", "elapsed", "duration_s", "clock", "fps")


def is_timing(name):
    name = str(name).lower()
    return name.endswith("_s") or any(word in name for word in TIMING_WORDS)


def numbers(obj, depth=0, seen=None):
    """The numbers an object holds, as nested JSON-ready lists and dicts."""
    seen = set() if seen is None else seen
    if depth > 6:
        return None
    if obj is None or isinstance(obj, (bool, str)):
        return obj
    if isinstance(obj, (int, float, np.integer, np.floating)):
        return float(obj)
    if isinstance(obj, (list, tuple)):
        items = [numbers(item, depth + 1, seen) for item in obj]
        return [item for item in items if item is not None] or None
    if isinstance(obj, dict):
        out = {}
        for key, value in obj.items():
            if is_timing(key):
                continue
            piece = numbers(value, depth + 1, seen)
            if piece is not None:
                out[str(key)] = piece
        return out or None
    if hasattr(obj, "__array__") and not hasattr(obj, "f"):
        array = np.asarray(obj)
        if array.dtype == object:
            return None
        return np.asarray(array, dtype=float).tolist()
    if id(obj) in seen:
        return None
    seen.add(id(obj))
    if dataclasses.is_dataclass(obj) and not isinstance(obj, type):
        return numbers(
            {f.name: getattr(obj, f.name) for f in dataclasses.fields(obj)},
            depth + 1,
            seen,
        )
    return None


def trajectory_numbers(traj):
    return {
        "t": numbers(traj.t),
        "x": numbers(traj.x),
        "u": numbers(traj.u),
        "signals": numbers(dict(traj.signals)),
    }


def solution_numbers(sol):
    out = {"record": numbers(sol.record), "dt": numbers(sol.dt)}
    if sol.trajectory is not None:
        out["trajectory"] = trajectory_numbers(sol.trajectory)
    return out


def evaluation_numbers(ev):
    return {
        f.name: numbers(getattr(ev, f.name))
        for f in dataclasses.fields(ev)
        if f.name != "trajectories"
    }


def leaves(tree):
    import jax

    return [np.asarray(leaf, dtype=float).tolist() for leaf in jax.tree.leaves(tree)]


def mppi_weighting(**numbers_):
    """MPPI's input-change weight under whichever keyword the tree calls it."""
    from minilink.planning import MPPIPlanner

    name = (
        "alpha"
        if "alpha" in inspect.signature(MPPIPlanner).parameters
        else "control_cost"
    )
    return {name: numbers_["weight"]}


########################################################
### The cases
########################################################


def case_simulation():
    from minilink import DoublePendulum, Pendulum

    out = {}
    for name, plant in (
        ("pendulum", Pendulum()),
        ("double_pendulum", DoublePendulum()),
    ):
        plant.x0 = np.array([2.0, 0.0] if plant.n == 2 else [-1.5, 0.5, 0.0, 0.0])
        for backend in ("numpy", "jax"):
            for solver in ("euler", "rk4", "scipy"):
                if backend == "jax" and solver == "scipy":
                    continue
                traj = plant.compute_trajectory(
                    tf=5.0, dt=0.01, solver=solver, backend=backend
                )
                out[f"{name}.{backend}.{solver}"] = trajectory_numbers(traj)
        traj = plant.compute_trajectory(tf=5.0)
        out[f"{name}.auto"] = trajectory_numbers(traj)
    x0 = np.stack([np.array([a, 0.0]) for a in np.linspace(-2.0, 2.0, 8)])
    for backend in ("numpy", "jax"):
        batch = Pendulum().compute_rollout_batch(x0, tf=3.0, dt=0.01, backend=backend)
        out[f"rollout_batch.{backend}"] = numbers(batch)
    return out


def case_sampled_loops():
    from minilink import PID, Pendulum, discretize

    out = {}
    plant = Pendulum()
    plant.x0 = np.array([1.0, 0.0])
    pid = PID(Kp=20.0, Ki=2.0, Kd=4.0)
    for backend in ("numpy", "jax"):
        loop = (pid % 0.01) @ plant
        out[f"pid_digital.{backend}"] = trajectory_numbers(
            loop.compute_trajectory(tf=3.0, backend=backend)
        )
    model = discretize(plant, 0.05)
    out["discretized.step"] = numbers(
        model.step(np.array([1.0, 0.5]), np.array([0.3]), 0)
    )
    out["discretized.rollout"] = numbers(
        model.compute_rollout(40, x0=np.array([1.0, 0.5]))
    )
    return out


def case_linear_design():
    from minilink import (
        NoisyCartPole,
        PlanningProblem,
        QuadraticCost,
        WhiteNoise,
        kalman,
        lqr,
    )
    from minilink.control import lqg

    x_up = np.array([0.0, np.pi, 0.0, 0.0])
    plant = NoisyCartPole()
    plant.x0 = np.array([-0.5, np.pi + 0.2, 0.0, 0.0])
    Q = np.diag([1.0, 10.0, 1.0, 1.0])
    R = np.array([[0.1]])
    w, v = 1e-2, 1e-4
    B_w = plant.jacobian("f", "d", x_up)
    Q_n = w * B_w @ B_w.T + 1e-9 * np.eye(4)
    R_n = v * np.eye(4)
    out = {
        "A": numbers(plant.linearize(x_up).A()),
        "lqr": numbers(lqr(plant, Q, R, x_bar=x_up).params),
        "kalman": numbers(kalman(plant, Q_n, R_n, x_bar=x_up).params),
    }
    cost = QuadraticCost.from_system(
        plant, Q=Q, R=np.diag([0.1, 0.0, 0.0, 0.0, 0.0, 0.0]), x_bar=x_up
    )
    problem = PlanningProblem(
        plant,
        x0=plant.x0,
        cost=cost,
        horizon=4.0,
        disturbances={
            "d": WhiteNoise(1, psd=w, sample_period=0.01, seed=1),
            "n": WhiteNoise(4, psd=v, sample_period=0.01, seed=2),
        },
    )
    compensator = lqg(plant, Q, R, Q_n, R_n, x_bar=x_up)
    runs = problem.evaluate(compensator, dt=0.01, backend="jax", n_trials=16, key=1)
    out["lqg_evaluate"] = evaluation_numbers(runs)
    return out


def pendulum_problem():
    from minilink import BallSet, Pendulum, PlanningProblem, QuadraticCost

    plant = Pendulum()
    plant.state.lower = np.array([-2.0 * np.pi, -8.0])
    plant.state.upper = np.array([2.0 * np.pi, 8.0])
    x_up = np.array([np.pi, 0.0])
    cost = QuadraticCost.from_system(plant, x_bar=x_up, Q=np.eye(2), R=0.1 * np.eye(1))
    problem = PlanningProblem(
        plant,
        x0=np.zeros(2),
        cost=cost,
        X=plant.state.box,
        U=plant.input_box,
        Xf=BallSet(x_up, 0.3),
        horizon=5.0,
    )
    return plant, problem


def case_compare_planners():
    from minilink import (
        DynamicProgrammingPlanner,
        KinodynamicExtender,
        LQRPlanner,
        RRTPlanner,
        TrajectoryOptimizationPlanner,
        Uniform,
        lqr_trajectory,
    )
    from minilink.planning import RRTStarPlanner

    plant, problem = pendulum_problem()
    lqr = LQRPlanner(problem).solve()
    vi = DynamicProgrammingPlanner(
        problem.replace(horizon=None),
        x_grid=(51, 51),
        u_grid=(11,),
        dt=0.05,
        tol=0.1,
        max_iterations=2000,
        out_of_bound_cost=500.0,
    ).solve()
    trajopt = TrajectoryOptimizationPlanner(
        problem, n_steps=25, transcription="direct_collocation"
    ).solve()
    torques = [np.array([tau]) for tau in (-5.0, -2.0, 0.0, 2.0, 5.0)]
    extender = KinodynamicExtender(controls=torques, horizon=0.3, n_steps=6)
    rrt = RRTPlanner(problem, extender=extender, seed=0, max_iterations=20000).solve()
    star = RRTStarPlanner(
        problem, extender=extender, seed=0, max_iterations=3000
    ).solve()
    tracked = lqr_trajectory(
        plant, trajopt.trajectory, Q=np.diag([10.0, 1.0]), R=np.eye(1)
    )
    out = {
        "lqr": solution_numbers(lqr),
        "vi": solution_numbers(vi),
        "vi.J": numbers(vi.cost_to_go(np.array([[0.1, 0.0], [1.0, 1.0], [3.0, 0.0]]))),
        "trajopt": solution_numbers(trajopt),
        "rrt": solution_numbers(rrt),
        "rrt_star": solution_numbers(star),
    }
    solutions = {
        "LQR": lqr,
        "VI": vi,
        "TrajOpt": trajopt,
        "RRT": rrt,
        "Tracked": tracked,
    }
    for name, sol in solutions.items():
        out[f"evaluate.{name}"] = evaluation_numbers(problem.evaluate(sol))
    problem_x0 = problem.replace(x0=Uniform([-0.2, -0.5], [0.2, 0.5]))
    for name, sol in solutions.items():
        out[f"monte_carlo.{name}"] = evaluation_numbers(
            problem_x0.evaluate(sol, n_trials=8, key=0)
        )
    return out


def case_trajopt():
    from minilink import TrajectoryOptimizationPlanner

    _, problem = pendulum_problem()
    out = {}
    for transcription in ("direct_collocation", "multiple_shooting", "single_shooting"):
        for backend in ("numpy", "jax"):
            sol = TrajectoryOptimizationPlanner(
                problem, n_steps=20, transcription=transcription, backend=backend
            ).solve()
            out[f"{transcription}.{backend}"] = solution_numbers(sol)
    return out


def case_cartpole_swingup():
    from minilink import (
        CartPole,
        PlanningProblem,
        QuadraticCost,
        SingletonSet,
        TrajectoryOptimizationPlanner,
        lqr_trajectory,
    )

    plant = CartPole()
    plant.inputs["u"].lower[0] = -10.0
    plant.inputs["u"].upper[0] = 10.0
    x_goal = np.array([0.0, np.pi, 0.0, 0.0])
    cost = QuadraticCost.from_system(
        plant, Q=np.diag([1.0, 1.0, 0.0, 0.0]), R=np.diag([0.01]), x_bar=x_goal
    )
    problem = PlanningProblem(
        plant,
        x0=np.zeros(4),
        Xf=SingletonSet(x_goal),
        cost=cost,
        X=plant.state.box,
        U=plant.input_box,
        horizon=4.0,
    )
    out = {}
    for backend in ("jax", "numpy"):
        sol = TrajectoryOptimizationPlanner(
            problem, n_steps=40, transcription="direct_collocation", backend=backend
        ).solve()
        out[backend] = solution_numbers(sol)
    plan = sol.trajectory
    ctl = lqr_trajectory(
        plant, plan, Q=np.diag([1.0, 10.0, 1.0, 1.0]), R=np.diag([1.0])
    )
    plant.x0 = np.array([0.5, 0.3, 0.0, 0.0])
    out["tvlqr_loop"] = trajectory_numbers((ctl @ plant).compute_trajectory(tf=8.0))
    return out


def case_mpc_traced():
    from minilink import Optimizer, Pendulum, PlanningProblem, QuadraticCost
    from minilink.control import ModelPredictiveController
    from minilink.planning import TrajectoryOptimizationPlanner

    plant = Pendulum()
    score = QuadraticCost.from_system(plant, Q=np.diag([1.0, 0.1]), R=0.01 * np.eye(1))
    problem = PlanningProblem(
        plant, cost=score, x0=np.array([1.0, 0.0]), horizon=3.0, U=plant.input_box
    )
    plan_cost = QuadraticCost.from_system(plant, Q=np.diag([1.0, 1.0]), R=np.eye(1))
    planner = TrajectoryOptimizationPlanner(
        PlanningProblem(
            plant,
            cost=plan_cost,
            x0=np.array([1.0, 0.0]),
            horizon=1.0,
            U=plant.input_box,
        ),
        n_steps=10,
        transcription="single_shooting",
        backend="jax",
        method="adam",
        n_iterations=30,
        learning_rate=0.05,
    )
    mpc = ModelPredictiveController(planner, delay=True)
    pe = problem.compile(mpc % 0.1, substeps=1, backend="jax")
    start = pe.params
    out = {
        "evaluate": evaluation_numbers(pe.evaluate(start)),
        "trajectory": trajectory_numbers(pe.trajectory(start)),
    }
    program = pe.program(
        ["controller.solve.cost.Q", "controller.solve.cost.R"], params=start
    )
    best = Optimizer(program, method="slsqp", options={"maxiter": 3}).solve()
    out["tuned.z"] = numbers(best.z)
    out["tuned.J"] = numbers(best.J)
    return out


def racecar_setup():
    from minilink import UdeSRacecar
    from minilink.planning import (
        ReferenceTrack,
        Scene,
        Sphere,
        circuit_waypoints,
        from_waypoints,
        mount,
        point_probe,
    )

    path = circuit_waypoints(length=6.0, width=4.0, radius=1.0)
    track = ReferenceTrack(from_waypoints(path), half_width=0.6)
    scene = Scene(obstacles=[Sphere((0.0, 2.0), 0.15)])
    heading = np.arctan2(path[1, 1] - path[0, 1], path[1, 0] - path[0, 0])
    x0 = np.array(
        [
            path[0, 0] - 0.1 * np.sin(heading),
            path[0, 1] + 0.1 * np.cos(heading),
            heading,
        ]
    )
    return UdeSRacecar, path, track, scene, x0, mount, point_probe


def case_mppi():
    from minilink import PlanningProblem, QuadraticCost
    from minilink.control import ModelPredictiveController
    from minilink.planning import MPPIPlanner, quadratic_hinge

    UdeSRacecar, path, track, scene, x0, mount, point_probe = racecar_setup()
    model = UdeSRacecar()
    model.inputs["u"].lower = np.array([0.0, -0.52])
    model.inputs["u"].upper = np.array([5.0, 0.52])
    model.inputs["u"].nominal_value = np.array([3.0, 0.0])
    centre = mount(point_probe(), on=model)
    cost = (
        QuadraticCost.from_system(
            model, Q=np.zeros((3, 3)), R=np.diag([2.0, 1.0]), u_bar=np.array([3.0, 0.0])
        )
        + track.corridor_field(centre).as_cost(weight=20.0, shaping=quadratic_hinge())
        + scene.clearance_field(centre).as_cost(
            weight=40.0, shaping=quadratic_hinge(threshold=0.2)
        )
    )
    out = {}
    for weight in (1.0, 0.5):
        planner = MPPIPlanner(
            PlanningProblem(model, x0=x0, cost=cost, U=model.input_box, horizon=1.0),
            dt=0.1,
            n_rollouts=256,
            temperature=0.05,
            noise=np.square([0.3, 0.15]),
            **mppi_weighting(weight=weight),
        )
        out[f"solve.{weight}"] = solution_numbers(planner.solve())
    mpc = ModelPredictiveController(planner, delay=False)
    plant = UdeSRacecar()
    plant.x0 = x0.copy()
    loop = (mpc % 0.1) @ plant
    out["loop"] = trajectory_numbers(loop.compute_trajectory(tf=1.0))
    return out


def case_mpc_racecar():
    from minilink import (
        PlanningProblem,
        QuadraticCost,
        TrajectoryOptimizationPlanner,
        UdeSRacecarDyn,
    )
    from minilink.control import ModelPredictiveController
    from minilink.planning import quadratic_hinge

    _, path, track, _, x0_kin, mount, point_probe = racecar_setup()
    model = UdeSRacecarDyn()
    r_r = model.params["r_r"]
    delta_max = model.params["delta_max"]
    P_max = model.params["P_max"]
    model.state.lower[6:9] = [0.0, -delta_max, -P_max]
    model.state.upper[6:9] = [3.0 * 5.5 / r_r, delta_max, P_max]
    centre = mount(point_probe(), on=model)
    x_target = np.zeros(model.n)
    x_target[3] = 5.5
    x_target[6] = 5.5 / r_r
    x_target[8] = 15.0
    cost = QuadraticCost.from_system(
        model,
        Q=np.diag([0.0, 0.0, 0.0, 4.0, 1.0, 0.0, 0.0, 2.0, 0.0]),
        R=np.diag([0.0005, 60.0]),
        S=np.diag([0.0, 0.0, 0.0, 8.0, 2.0, 0.0, 0.0, 2.0, 0.0]),
        x_bar=x_target,
        u_bar=np.array([15.0, 0.0]),
    ) + track.corridor_field(centre).as_cost(weight=400.0, shaping=quadratic_hinge())
    x0 = np.zeros(model.n)
    x0[0:3] = x0_kin
    x0[8] = 15.0
    out = {}
    for backend in ("jax", "numpy"):
        planner = TrajectoryOptimizationPlanner(
            PlanningProblem(
                model,
                x0=x0,
                cost=cost,
                X=model.state.box,
                U=model.input_box,
                horizon=1.2,
            ),
            n_steps=12,
            backend=backend,
            method="slsqp",
            options={"maxiter": 60, "ftol": 0.3},
        )
        mpc = ModelPredictiveController(planner, delay=False)
        plant = UdeSRacecarDyn()
        plant.x0 = x0.copy()
        tf = 1.0 if backend == "jax" else 0.3
        out[backend] = trajectory_numbers(
            ((mpc % 0.1) @ plant).compute_trajectory(tf=tf, dt=0.002)
        )
    return out


def case_value_iteration():
    from minilink import (
        DynamicProgrammingPlanner,
        Pendulum,
        PlanningProblem,
        QuadraticCost,
    )

    plant = Pendulum()
    plant.inputs["u"].lower[0] = -5.0
    plant.inputs["u"].upper[0] = 5.0
    plant.state.lower = np.array([-10.0, -10.0])
    plant.state.upper = np.array([10.0, 10.0])
    x_bar = np.array([-np.pi, 0.0])
    cost = QuadraticCost.from_system(
        plant, x_bar=x_bar, Q=np.eye(2), R=np.eye(1), S=np.diag([10.0, 10.0])
    )
    problem = PlanningProblem(plant, cost=cost, U=plant.input_box)
    probe = np.array([[-0.1, 0.0], [1.0, 2.0], [-3.0, 0.5], [9.5, 9.5]])
    out = {}
    runs = (
        ("numpy", None, (61, 61)),
        ("jax", None, (61, 61)),
        ("numpy", "loop", (21, 21)),
    )
    for backend, method, grid in runs:
        kwargs = {} if method is None else {"method": method}
        planner = DynamicProgrammingPlanner(
            problem,
            x_grid=grid,
            u_grid=(11,),
            dt=0.05,
            tol=0.1,
            max_iterations=2000,
            out_of_bound_cost=500.0,
            backend=backend,
            **kwargs,
        )
        sol = planner.solve()
        key = f"{backend}.{method or 'table'}"
        out[key] = {
            "record": numbers(sol.record),
            "J": numbers(sol.cost_to_go(probe)),
            "u": numbers([planner.controller.h(np.zeros(0), x, 0.0) for x in probe])
            if hasattr(planner.controller, "h")
            else None,
        }
        if backend == "numpy" and method is None:
            planner.clean_infeasible_set()
            out[f"{key}.cleaned"] = numbers(sol.cost_to_go(probe))
    return out


def rl_case(method, n_timesteps, extra):
    from minilink import (
        Pendulum,
        PlanningProblem,
        QuadraticCost,
        ReinforcementLearningPlanner,
    )

    plant = Pendulum()
    cost = QuadraticCost.from_system(
        plant, x_bar=np.array([np.pi, 0.0]), Q=np.eye(2), R=0.1 * np.eye(1)
    )
    problem = PlanningProblem(
        plant, cost=cost, x0=np.array([0.0, 0.0]), U=plant.input_box, horizon=np.inf
    )
    planner = ReinforcementLearningPlanner(
        problem, dt=0.05, method=method, seed=0, episode_length=2.0, **extra
    )
    sol = planner.solve(n_timesteps=n_timesteps)
    return {
        "record": numbers(sol.record),
        "weights": leaves(sol.controller.params),
    }


def case_ppo():
    return rl_case(
        "ppo", 4096, {"n_rollouts": 4, "n_steps_per_update": 256, "batch_size": 64}
    )


def case_sac():
    return rl_case("sac", 1500, {"n_rollouts": 1})


def case_optimizer():
    from minilink import Optimizer
    from minilink.optimization import MathematicalProgram

    def rosenbrock(z, params=None):
        return (1.0 - z[0]) ** 2 + 100.0 * (z[1] - z[0] ** 2) ** 2

    def rosenbrock_gradient(z, params=None):
        return np.array(
            [
                -2.0 * (1.0 - z[0]) - 400.0 * z[0] * (z[1] - z[0] ** 2),
                200.0 * (z[1] - z[0] ** 2),
            ]
        )

    out = {}
    for method in ("slsqp", "l-bfgs", "trust-constr", "adam", "gd"):
        program = MathematicalProgram(n_z=2, J=rosenbrock, grad_J=rosenbrock_gradient)
        kwargs = {"n_iterations": 300} if method in ("adam", "gd") else {}
        if method == "gd":
            kwargs["learning_rate"] = 1e-3
        z0 = np.array([-1.2, 1.0])
        result = Optimizer(program, z0, method=method, **kwargs).solve()
        out[method] = {"z": numbers(result.z), "J": numbers(result.J)}
    return out


def case_linearize():
    from minilink import CartPole

    plant = CartPole()
    x = np.array([0.1, 0.2, 0.3, 0.4])
    out = {}
    for backend in ("numpy", "jax"):
        ss = (
            plant.linearize(x, backend=backend)
            if _accepts(plant.linearize, "backend")
            else plant.linearize(x)
        )
        out[backend] = {"A": numbers(ss.A()), "B": numbers(ss.B())}
    return out


def _accepts(fn, name):
    try:
        return name in inspect.signature(fn).parameters
    except (TypeError, ValueError):
        return False


CASES = {
    "simulation": case_simulation,
    "sampled_loops": case_sampled_loops,
    "linear_design": case_linear_design,
    "linearize": case_linearize,
    "compare_planners": case_compare_planners,
    "trajopt": case_trajopt,
    "cartpole_swingup": case_cartpole_swingup,
    "mpc_traced": case_mpc_traced,
    "mppi": case_mppi,
    "mpc_racecar": case_mpc_racecar,
    "value_iteration": case_value_iteration,
    "ppo": case_ppo,
    "sac": case_sac,
    "optimizer": case_optimizer,
}


########################################################
### Driver
########################################################


def run_one(name, out_file):
    import warnings

    warnings.filterwarnings("ignore")
    from minilink.core.backends import configure_jax

    configure_jax(enable_x64=True)
    try:
        result = {"case": name, "numbers": CASES[name]()}
    except Exception as error:  # a case that fails on a tree is part of its capture
        result = {"case": name, "error": f"{type(error).__name__}: {error}"}
    text = json.dumps(result, sort_keys=True, indent=1, allow_nan=True)
    Path(out_file).write_text(text)


def capture(root, out, names):
    out = Path(out)
    out.mkdir(parents=True, exist_ok=True)
    env = dict(os.environ, PYTHONPATH=str(Path(root).resolve()), MINILINK_HEADLESS="1")
    env.setdefault("MPLBACKEND", "Agg")
    for name in names:
        start = time.perf_counter()
        subprocess.run(
            [
                sys.executable,
                __file__,
                "--one",
                name,
                "--file",
                str(out / f"{name}.json"),
            ],
            env=env,
            check=False,
            cwd="/tmp",
        )
        status = json.loads((out / f"{name}.json").read_text())
        mark = "ERROR " + status["error"][:120] if "error" in status else "ok"
        print(f"{name:20s} {time.perf_counter() - start:7.1f} s  {mark}", flush=True)


def first_difference(a, b, path=""):
    if type(a) is not type(b):
        return f"{path}: type {type(a).__name__} against {type(b).__name__}"
    if isinstance(a, dict):
        for key in sorted(set(a) | set(b)):
            if key not in a or key not in b:
                return f"{path}/{key}: only in {'b' if key not in a else 'a'}"
            found = first_difference(a[key], b[key], f"{path}/{key}")
            if found:
                return found
        return None
    if isinstance(a, list):
        if len(a) != len(b):
            return f"{path}: length {len(a)} against {len(b)}"
        for i, (x, y) in enumerate(zip(a, b)):
            found = first_difference(x, y, f"{path}[{i}]")
            if found:
                return found
        return None
    if isinstance(a, float) and math.isnan(a) and math.isnan(b):
        return None
    if a != b:
        rel = abs(a - b) / max(abs(a), abs(b), 1e-300) if isinstance(a, float) else None
        return f"{path}: {a!r} against {b!r}" + (
            f" (rel {rel:.2e})" if rel is not None else ""
        )
    return None


def max_relative(a, b):
    if isinstance(a, dict) and isinstance(b, dict):
        return max([max_relative(a[k], b[k]) for k in set(a) & set(b)] or [0.0])
    if isinstance(a, list) and isinstance(b, list) and len(a) == len(b):
        return max([max_relative(x, y) for x, y in zip(a, b)] or [0.0])
    if isinstance(a, float) and isinstance(b, float):
        if math.isnan(a) and math.isnan(b):
            return 0.0
        return abs(a - b) / max(abs(a), abs(b), 1e-300)
    return 0.0 if a == b else math.inf


def compare(dir_a, dir_b):
    moved = 0
    for file_a in sorted(Path(dir_a).glob("*.json")):
        file_b = Path(dir_b) / file_a.name
        if not file_b.exists():
            print(f"{file_a.stem:20s} missing in {dir_b}")
            moved += 1
            continue
        if file_a.read_bytes() == file_b.read_bytes():
            print(f"{file_a.stem:20s} identical")
            continue
        moved += 1
        a = json.loads(file_a.read_text())
        b = json.loads(file_b.read_text())
        rel = max_relative(a, b)
        print(
            f"{file_a.stem:20s} MOVED, max rel {rel:.3e}; first: {first_difference(a, b)}"
        )
    return moved


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[1])
    parser.add_argument("--root", default=".")
    parser.add_argument("--out")
    parser.add_argument("--cases", nargs="*", default=list(CASES))
    parser.add_argument("--one")
    parser.add_argument("--file")
    parser.add_argument("--compare", nargs=2)
    args = parser.parse_args()
    if args.one:
        run_one(args.one, args.file)
    elif args.compare:
        sys.exit(1 if compare(*args.compare) else 0)
    else:
        capture(args.root, args.out, args.cases)
