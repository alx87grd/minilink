"""One hot path of the examples and course notebooks, timed cold and warm, on one side.

    MINILINK_HEADLESS=1 MPLBACKEND=Agg PYTHONPATH=$PWD \
        python cleanroom/round3/stress-speed/bench_hot.py <bench> [--integrated] [--out file.json]

Each call is one fresh process: ``cold`` is the first call of the path in that process (the
compile, the JAX trace and the XLA compilation included, the imports and the set-up excluded);
``warm`` is the median of the repeats that follow it in the same process. The driver
(``run_hot.sh``) runs each bench in fresh processes, the two sides alternated, and
``table_hot.py`` takes the median over the processes. Each bench also returns a number of its
run (a cost, a final state), so a timing is never of a run that went elsewhere.

The benches, each named after the case whose hot path it is:

- ``f_numpy``, ``f_jax``: one compiled ``f`` of the cart-pole LQR loop (cartpole_lqr,
  every simulation); cold is the compile and the first call;
- ``simulate_numpy``: ``compute_trajectory(tf=10)`` of that loop (every example);
- ``rollout_jax``, ``rollout_grad_jax``: 400 RK4 steps of the loop as one jitted rollout, and
  ``jax.grad`` of its final cost through it (the judge, the MPC, pendulum_pid_autotuning);
- ``vi_numpy``, ``vi_jax``: the pendulum value iteration of pendulum_value_iteration.py on a
  (101, 101) grid;
- ``trajopt_jax``: the cart-pole swing-up of cartpole_swingup_trajopt.py (direct collocation,
  40 steps); ``trajopt_eval_jax``: one evaluation of its program's objective, gradient and
  constraint Jacobian, the cost of one solver iteration;
- ``mpc_solve_jax``: one MPC solve of racecar_dynamic_mpc.py at its start;
  ``mpc_loop_jax``: its sampled loop, 1 s (10 ticks);
- ``mppi_jax``: one MPPI solve of racecar_kinematic_mppi.py at its start (2,048 futures);
- ``rl_jax``: the drone of drone_learns_to_fly_with_PPO.py, one PPO iteration (2,048 steps);
- ``judge_mc_jax``: cartpole_lqg.py's Monte Carlo, 200 trials of 8 s;
- ``player``: the notebook player (HTML) of a 10 s cart-pole run; ``gif``: the same as a GIF.
"""

import json
import os
import statistics
import sys
import time
import warnings
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
INTEGRATED = "--integrated" in sys.argv
os.environ.setdefault("MINILINK_HEADLESS", "1")
os.environ.setdefault("MPLBACKEND", "Agg")
os.environ.setdefault("SDL_VIDEODRIVER", "dummy")
sys.path.insert(0, str(ROOT))
if INTEGRATED:
    sys.path.insert(0, str(ROOT / "cleanroom" / "integrated"))
    import integrated.activate

    integrated.activate.install()
warnings.filterwarnings("ignore")

import numpy as np  # noqa: E402

try:
    import jax

    jax.config.update("jax_enable_x64", True)
except ImportError:
    jax = None


def block(value):
    """Wait for JAX's asynchronous result, so the time is of the work done."""
    if jax is not None:
        jax.block_until_ready(value)
    return value


###############################################################################
# The benches: each returns (run, repeats), run() returning a number of the run
###############################################################################


def cartpole_lqr_loop():
    from minilink import CartPole, lqr

    plant = CartPole()
    x_up = np.array([0.0, np.pi, 0.0, 0.0])
    gain = lqr(plant, np.diag([1.0, 10.0, 1.0, 1.0]), np.array([[0.1]]), x_bar=x_up)
    loop = gain @ plant
    plant.x0 = np.array([0.2, np.pi - 0.3, 0.0, 0.0])
    return loop


def f_bench(backend):
    loop = cartpole_lqr_loop()
    x, u = np.array([0.2, np.pi - 0.3, 0.1, -0.1]), np.zeros(loop.m)
    state = {}

    def run():
        if "ev" not in state:
            state["ev"] = loop.compile(backend=backend)
        ev = state["ev"]
        value = None
        for _ in range(300):
            value = ev.f(x, u, 0.0, None)
        return float(np.asarray(block(value))[1])

    return run, 7, "300 f calls"


def simulate_bench():
    loop = cartpole_lqr_loop()

    def run():
        traj = loop.compute_trajectory(tf=10.0)
        return float(np.asarray(traj.x)[1, -1])

    return run, 5, "tf = 10 s"


def rollout_bench(grad):
    import jax.numpy as jnp

    loop = cartpole_lqr_loop()
    x0 = jnp.array([0.2, np.pi - 0.3, 0.0, 0.0])
    n, dt = 400, 0.01
    state = {}

    def final_cost(x0, ev):
        if INTEGRATED:
            xs = ev.rollout(x0, None, n_steps=n, dt=dt)[0]
        else:
            xs = ev.rollout(x0, None, 0.0, dt, n_steps=n)
        return jnp.sum((xs[-1] - jnp.array([0.0, np.pi, 0.0, 0.0])) ** 2)

    def run():
        if "fn" not in state:
            ev = loop.compile(backend="jax")
            fn = (lambda z: final_cost(z, ev)) if not grad else jax.grad(lambda z: final_cost(z, ev))
            state["fn"] = jax.jit(fn) if grad else fn
        value = block(state["fn"](x0))
        return float(np.sum(np.asarray(value)))

    return run, 9, f"{n} RK4 steps"


def vi_bench(backend):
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
    cost = QuadraticCost.from_system(plant, x_bar=x_bar, Q=np.eye(2), R=np.eye(1), S=np.diag([10.0, 10.0]))
    problem = PlanningProblem(plant, cost=cost, U=plant.input_box)

    def run():
        planner = DynamicProgrammingPlanner(problem, x_grid=(101, 101), u_grid=(21,), dt=0.05, tol=0.1,
                                            max_iterations=2000, out_of_bound_cost=500.0, backend=backend)
        solution = planner.solve()
        return float(np.ravel(np.asarray(solution.cost_to_go(np.array([-0.1, 0.0]))))[0])

    return run, 3, "grid (101, 101) x 21"


def swingup_problem():
    from minilink import CartPole, PlanningProblem, QuadraticCost, SingletonSet

    plant = CartPole()
    plant.inputs["u"].lower[0] = -10.0
    plant.inputs["u"].upper[0] = 10.0
    x_start = np.array([0.0, 0.0, 0.0, 0.0])
    x_goal = np.array([0.0, np.pi, 0.0, 0.0])
    cost = QuadraticCost.from_system(plant, Q=np.diag([1.0, 1.0, 0.0, 0.0]), R=np.diag([0.01]), x_bar=x_goal)
    return PlanningProblem(plant, x0=x_start, Xf=SingletonSet(x_goal), cost=cost, X=plant.state.box,
                           U=plant.input_box, horizon=4.0)


def trajopt_bench():
    from minilink import TrajectoryOptimizationPlanner

    problem = swingup_problem()
    info = {}

    def run():
        planner = TrajectoryOptimizationPlanner(problem, n_steps=40, transcription="direct_collocation",
                                                backend="jax")
        solution = planner.solve()
        info["iterations"] = iterations_of(planner, solution)
        return float(getattr(solution.record, "J", float("nan")))

    return run, 3, info


def iterations_of(planner, solution):
    """The solver's iteration count, wherever the side keeps it."""
    for owner in (solution, getattr(solution, "solver", None), getattr(solution, "record", None),
                  getattr(planner, "result", None), getattr(planner, "last_result", None)):
        if owner is None:
            continue
        for name in ("n_iterations", "nit", "iterations"):
            value = getattr(owner, name, None)
            if isinstance(value, (int, np.integer)):
                return int(value)
            if isinstance(owner, dict) and isinstance(owner.get(name), (int, np.integer)):
                return int(owner[name])
    return None


def racecar_mpc():
    from minilink import (
        PlanningProblem,
        QuadraticCost,
        TrajectoryOptimizationPlanner,
        UdeSRacecarDyn,
    )
    from minilink.control import ModelPredictiveController
    from minilink.planning import (
        ReferenceTrack,
        circuit_waypoints,
        from_waypoints,
        mount,
        point_probe,
        quadratic_hinge,
    )

    V_TARGET = 5.5
    path = circuit_waypoints(length=6.0, width=4.0, radius=1.0)
    planned_track = ReferenceTrack(from_waypoints(path), half_width=0.4)
    model = UdeSRacecarDyn()
    r_r, delta_max, P_max = model.params["r_r"], model.params["delta_max"], model.params["P_max"]
    model.state.lower[6:9] = [0.0, -delta_max, -P_max]
    model.state.upper[6:9] = [3.0 * V_TARGET / r_r, delta_max, P_max]
    p_cruise = 15.0
    centre = mount(point_probe(), on=model)
    x_target = np.zeros(model.n)
    x_target[3] = V_TARGET
    x_target[6] = V_TARGET / r_r
    x_target[8] = p_cruise
    cost = QuadraticCost.from_system(
        model, Q=np.diag([0.0, 0.0, 0.0, 4.0, 1.0, 0.0, 0.0, 2.0, 0.0]), R=np.diag([0.0005, 60.0]),
        S=np.diag([0.0, 0.0, 0.0, 8.0, 2.0, 0.0, 0.0, 2.0, 0.0]), x_bar=x_target,
        u_bar=np.array([p_cruise, 0.0]),
    ) + planned_track.corridor_field(centre).as_cost(weight=400.0, shaping=quadratic_hinge())
    heading = np.arctan2(path[1, 1] - path[0, 1], path[1, 0] - path[0, 0])
    x0 = np.zeros(model.n)
    x0[0:3] = [path[0, 0] - 0.1 * np.sin(heading), path[0, 1] + 0.1 * np.cos(heading), heading]
    x0[8] = p_cruise
    problem = PlanningProblem(model, x0=x0, cost=cost, X=model.state.box, U=model.input_box, horizon=1.2)

    def planner():
        return TrajectoryOptimizationPlanner(problem, n_steps=12, backend="jax", method="slsqp",
                                             options={"maxiter": 60, "ftol": 0.3})

    return planner, ModelPredictiveController, UdeSRacecarDyn, x0


def mpc_solve_bench():
    planner, _, _, _ = racecar_mpc()
    state = {}

    def run():
        # The MPC's own path: the planner's compiled face, solved from its guess
        if "pv" not in state:
            state["pv"] = planner().compile()
        pv = state["pv"]
        # Cold: from the default guess; warm: from the last plan, as the loop's ticks are
        z, status = pv.solve(pv.params, state.get("z"))
        state["z"] = z
        return float(status["J"])

    return run, 5, "the compiled face: cold from the guess, warm from the last plan"


def mpc_loop_bench():
    planner, MPC, Plant, x0 = racecar_mpc()

    def run():
        mpc = MPC(planner(), delay=False)
        plant = Plant()
        plant.x0 = x0.copy()
        loop = (mpc % 0.1) @ plant
        traj = loop.compute_trajectory(tf=1.0, dt=0.002)
        return float(np.asarray(traj.x)[0, -1])

    return run, 3, "1 s, 10 ticks"


def mppi_bench():
    from minilink import PlanningProblem, QuadraticCost, UdeSRacecar
    from minilink.planning import (
        MPPIPlanner,
        ReferenceTrack,
        Scene,
        Sphere,
        circuit_waypoints,
        from_waypoints,
        mount,
        point_probe,
        quadratic_hinge,
    )

    V_CRUISE = 3.0
    path = circuit_waypoints(length=6.0, width=4.0, radius=1.0)
    track = ReferenceTrack(from_waypoints(path), half_width=0.6)
    scene = Scene(obstacles=[Sphere((0.0, 2.0), 0.15)])
    model = UdeSRacecar()
    model.inputs["u"].lower = np.array([0.0, -0.52])
    model.inputs["u"].upper = np.array([5.0, 0.52])
    model.inputs["u"].nominal_value = np.array([V_CRUISE, 0.0])
    centre = mount(point_probe(), on=model)
    cost = (
        QuadraticCost.from_system(model, Q=np.zeros((3, 3)), R=np.diag([2.0, 1.0]), u_bar=np.array([V_CRUISE, 0.0]))
        + track.corridor_field(centre).as_cost(weight=20.0, shaping=quadratic_hinge())
        + scene.clearance_field(centre).as_cost(weight=40.0, shaping=quadratic_hinge(threshold=0.2))
    )
    heading = np.arctan2(path[1, 1] - path[0, 1], path[1, 0] - path[0, 0])
    x0 = np.array([path[0, 0] - 0.1 * np.sin(heading), path[0, 1] + 0.1 * np.cos(heading), heading])
    weight = {"alpha": 1.0} if INTEGRATED else {"control_cost": 1.0}
    planner = MPPIPlanner(PlanningProblem(model, x0=x0, cost=cost, U=model.input_box, horizon=1.0), dt=0.1,
                          n_rollouts=2048, temperature=0.05, noise=np.square([0.3, 0.15]), **weight)

    state = {}

    def run():
        # The MPC's own path: the planner's compiled face, solved from its guess
        if "pv" not in state:
            state["pv"] = planner.compile()
        pv = state["pv"]
        z, status = pv.solve(pv.params, None)
        return float(status["J"])

    return run, 9, "one solve of the compiled face, 2,048 futures, 10 steps"


def rl_bench():
    from minilink import (
        CostFunction,
        Drone2D,
        Gaussian,
        PlanningProblem,
        ReinforcementLearningPlanner,
    )

    class NormalizedDrone(Drone2D):
        def __init__(self):
            super().__init__()
            self.params["mass"] = 1.0
            self.params["inertia"] = 0.1
            self.inputs["u"].lower = np.array([-1.0, -1.0])
            self.inputs["u"].upper = np.array([1.0, 1.0])
            self.state.upper = np.array([10.0, 10.0, 2.0 * np.pi, 10.0, 10.0, 10.0])
            self.state.lower = -self.state.upper

        def thrusts(self, u, params):
            return params["mass"] * params["gravity"] * (0.5 + 0.2 * u)

        def f(self, x, u, t=0.0, params=None):
            params = self.params if params is None else params
            return super().f(x, self.thrusts(u, params), t, params)

    class HoverCost(CostFunction):
        def g(self, x, u, t=0.0, params=None):
            Q = np.diag([1.0, 1.0, 6.0, 0.1, 0.1, 0.1])
            R = 0.001 * np.eye(2)
            return x @ Q @ x + u @ R @ u

        def h(self, x, t=0.0, params=None):
            return 0.0

    plant = NormalizedDrone()
    problem = PlanningProblem(plant, cost=HoverCost(), x0=Gaussian(np.zeros(6), [5.0, 5.0, 1.0, 1.0, 1.0, 0.2]),
                              U=plant.input_box, horizon=np.inf)
    state = {}

    def run():
        if "planner" not in state:
            state["planner"] = ReinforcementLearningPlanner(problem, dt=0.05, normalize=False, n_rollouts=1,
                                                            n_steps_per_update=2048, batch_size=64, gamma=0.99)
        planner = state["planner"]
        planner.solve(n_timesteps=2048)
        last = planner.history[-1]
        return float(last.get("J", np.nan) if isinstance(last, dict) else getattr(last, "J", np.nan))

    return run, 7, "one PPO iteration, 2,048 steps"


def judge_bench():
    from minilink import (  # noqa: F401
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
    w, v = 1e-2, 1e-4
    B_w = plant.jacobian("f", "d", x_up)
    Q_n = w * B_w @ B_w.T + 1e-9 * np.eye(4)
    R_n = v * np.eye(4)
    Q = np.diag([1.0, 10.0, 1.0, 1.0])
    R = np.array([[0.1]])
    cost = QuadraticCost.from_system(plant, Q=Q, R=np.diag([0.1, 0.0, 0.0, 0.0, 0.0, 0.0]), x_bar=x_up)
    problem = PlanningProblem(plant, x0=plant.x0, cost=cost, horizon=8.0, disturbances={
        "d": WhiteNoise(1, psd=w, sample_period=0.01, seed=1),
        "n": WhiteNoise(4, psd=v, sample_period=0.01, seed=2),
    })
    compensator = lqg(plant, Q, R, Q_n, R_n, x_bar=x_up)

    def run():
        runs = problem.evaluate(compensator, dt=0.01, backend="jax", n_trials=200, key=1)
        return float(np.mean(np.asarray(getattr(runs, "J", getattr(runs, "costs", np.nan)))))

    return run, 5, "200 trials, 800 steps"


def player_bench(kind):
    import tempfile
    from unittest import mock

    import matplotlib

    matplotlib.rcParams["animation.embed_limit"] = 200
    loop = cartpole_lqr_loop()
    traj = loop.compute_trajectory(tf=10.0)
    folder = tempfile.mkdtemp()

    def run():
        clip = loop.animate(traj, show=False)
        if kind == "player":
            if INTEGRATED:
                html = clip.figure.to_jshtml()
            else:
                shown = {}
                with mock.patch("IPython.display.display", lambda h: shown.update(html=h.data)):
                    clip.clip.show("inline")
                html = shown["html"]
            size = len(html)
        else:
            path = Path(folder, "clip.gif")
            if INTEGRATED:
                clip.figure.save(path, writer="pillow", dpi=100)
            else:
                clip.save(path)
            size = path.stat().st_size
        import matplotlib.pyplot as plt

        plt.close("all")
        return float(size)

    return run, 3, "cart-pole, 10 s"


BENCHES = {
    "f_numpy": lambda: f_bench("numpy"),
    "f_jax": lambda: f_bench("jax"),
    "simulate_numpy": simulate_bench,
    "rollout_jax": lambda: rollout_bench(False),
    "rollout_grad_jax": lambda: rollout_bench(True),
    "vi_numpy": lambda: vi_bench("numpy"),
    "vi_jax": lambda: vi_bench("jax"),
    "trajopt_jax": trajopt_bench,
    "mpc_solve_jax": mpc_solve_bench,
    "mpc_loop_jax": mpc_loop_bench,
    "mppi_jax": mppi_bench,
    "rl_jax": rl_bench,
    "judge_mc_jax": judge_bench,
    "player": lambda: player_bench("player"),
    "gif": lambda: player_bench("gif"),
}


def main():
    name = sys.argv[1]
    out = sys.argv[sys.argv.index("--out") + 1] if "--out" in sys.argv else None
    np.random.seed(0)
    run, repeats, info = BENCHES[name]()
    if "--quick" in sys.argv:
        repeats = 2

    start = time.perf_counter()
    value = run()
    cold = time.perf_counter() - start
    warm, values = [], []
    for _ in range(repeats - 1):
        start = time.perf_counter()
        values.append(run())
        warm.append(time.perf_counter() - start)

    record = {
        "bench": name,
        "side": "integrated" if INTEGRATED else "today",
        "jax": jax is not None,
        "cold_s": cold,
        "warm_s": statistics.median(warm) if warm else None,
        "warm_all_s": warm,
        "value": value,
        "values": values,
        "info": info,
    }
    print(json.dumps(record, default=str))
    if out:
        Path(out).write_text(json.dumps(record, indent=1, default=str))


if __name__ == "__main__":
    main()
