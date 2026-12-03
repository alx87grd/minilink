"""The one-class Gymnasium prototype against today's ``Sys2Gym`` and ``ProblemEnv``.

    MINILINK_HEADLESS=1 PYTHONPATH=$PWD python cleanroom/round3/gaps-spatial/test_gym.py

Each environment runs three episodes (seeds 0, 1, 2) under one seeded sequence of random
actions on today's class and on the prototype; every observation, reward and end flag is
compared to the byte. ``check_env`` runs on each prototype environment.

1. GRO860 ``gymnasium_interface``: the pendulum swing-up problem, ``from_problem(problem,
   dt, solver="euler", backend="numpy")``;
2. the same notebook's drone: ``Sys2Gym(drone, hover, dt, x0=Gaussian(...))``;
3. GRO860 ``pendulum_value_iteration_vs_lqr_vs_ppo_sb3``: ``Sys2Gym(plant, cost, dt,
   episode_length, x0=Uniform(...))``, with the automatic backend (JAX when the plant traces);
4. the failure and horizon branches of ``from_problem`` (the particle lab's case: ``X`` the
   state box, ``penalize_failure``, a failure cost; and a finite horizon with ``h``), on the
   pendulum with a narrow ``X``;
5. today's two paths are one environment: ``Sys2Gym(sys, cost, x0=law)`` against today's
   ``from_problem(PlanningProblem(sys, cost=cost, x0=law), episode_length)``;
6. ``SB3Controller`` on a duck-typed model: ports, bounds, labels and its output;
7. today's ``from_problem`` against ``Sys2GymOnRollout``, the view written on the RL
   environment's pure ``reset`` and ``step`` (four problems: infinite, two failures, finite).
"""

import json
import sys
import warnings
from pathlib import Path

import numpy as np
from gymnasium.utils.env_checker import check_env

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

from prototype import gym as proto  # noqa: E402

import minilink as ml  # noqa: E402
from minilink.core.sets import BoxSet  # noqa: E402
from minilink.interfaces import gymnasium as today  # noqa: E402

RESULTS = {}


def record(name, value):
    RESULTS[name] = value
    print(f"{name}: {value}")


def rollout(env, n_episodes=3, max_steps=400):
    """Every (y, r, terminated, truncated) of ``n_episodes`` under seeded random actions."""
    rng = np.random.default_rng(7)
    out = []
    for seed in range(n_episodes):
        y, _ = env.reset(seed=seed)
        out.append(("reset", y.tobytes()))
        for _ in range(max_steps):
            a = rng.uniform(env.action_space.low, env.action_space.high).astype(np.float32)
            y, r, term, trunc, _ = env.step(a)
            out.append((y.tobytes(), float(r), term, trunc))
            if term or trunc:
                break
    return out


def compare(a, b):
    ends_a = [s for s in a if s[0] != "reset" and (s[2] or s[3])]
    return {
        "identical": a == b,
        "steps": len(a),
        "terminated": sum(1 for s in ends_a if s[2]),
        "truncated": sum(1 for s in ends_a if s[3]),
        "return_sum": sum(s[1] for s in a if s[0] != "reset"),
    }


def swing_up():
    plant = ml.Pendulum()
    plant.inputs["u"].lower = np.array([-4.0])
    plant.inputs["u"].upper = np.array([4.0])
    plant.state.lower = np.array([-4 * np.pi, -20.0])
    plant.state.upper = np.array([4 * np.pi, 20.0])

    class SwingUpCost(ml.CostFunction):
        def g(self, x, u, t=0.0, params=None):
            theta, dtheta = x
            return (1.0 + np.cos(theta)) + 0.01 * dtheta**2 + 0.01 * u[0] ** 2

        def h(self, x, t=0.0, params=None):
            return 0.0

    return plant, SwingUpCost()


def case_swing_up():
    plant, cost = swing_up()
    problem = ml.PlanningProblem(plant, cost=cost, horizon=np.inf, x0=ml.Uniform([-np.pi, -1.0], [np.pi, 1.0]), U=plant.input_box)
    a = today.Sys2Gym.from_problem(problem, dt=0.05, solver="euler", backend="numpy")
    b = proto.Sys2Gym.from_problem(problem, dt=0.05, solver="euler", backend="numpy")
    with warnings.catch_warnings():
        warnings.simplefilter("ignore")
        check_env(b)
    record("1 gymnasium_interface: swing-up from_problem", compare(rollout(a), rollout(b)))


class NormalizedDrone2D(ml.Drone2D):
    def __init__(self):
        super().__init__()
        self.params["mass"] = 1.0
        self.params["inertia"] = 0.1
        self.inputs["u"].lower = np.array([-1.0, -1.0])
        self.inputs["u"].upper = np.array([+1.0, +1.0])
        self.weight = self.params["gravity"] * self.params["mass"]
        self.thrust2weight = 1.2
        self.state.upper = np.array([10, 10, 2 * np.pi, 10, 10, 10])
        self.state.lower = -self.state.upper

    def thrust(self, u):
        return self.weight * ((self.thrust2weight - 1.0) * u + np.array([0.5, 0.5]))

    def f(self, x, u, t=0.0, params=None):
        return super().f(x, self.thrust(u), t, params)


class HoverCost(ml.CostFunction):
    Q = np.diag([1.0, 1.0, 6.0, 0.1, 0.1, 0.1])
    R = np.diag([0.001, 0.001])

    def g(self, x, u, t=0.0, params=None):
        return x @ self.Q @ x + u @ self.R @ u

    def h(self, x, t=0.0, params=None):
        return 0.0


def case_drone():
    out = {}
    law = ml.Gaussian(np.zeros(6), [5.0, 5.0, 1.0, 1.0, 1.0, 0.2])
    runs = {}
    for name, lib in (("today", today), ("proto", proto)):
        drone = NormalizedDrone2D()
        drone.x0 = np.zeros(6)
        env = lib.Sys2Gym(drone, HoverCost(), dt=0.05, x0=law)
        try:
            with warnings.catch_warnings():
                warnings.simplefilter("ignore")
                check_env(env)
            out[f"{name} check_env"] = "passes"
        except AssertionError as exc:
            out[f"{name} check_env"] = f"fails: {str(exc)[:110]}"
        runs[name] = rollout(env)
        out[f"{name} backend"] = env.backend
    out.update(compare(runs["today"], runs["proto"]))
    record("2 gymnasium_interface: drone Sys2Gym(sys, cost, x0=Gaussian)", out)


def case_inverted():
    out, runs = {}, {}
    for name, lib in (("today", today), ("proto", proto)):
        plant = ml.InvertedPendulum()
        plant.params.update({"m": 0.1, "l": 0.5, "I": 1.0 / 12.0 * 0.1, "gravity": 9.81, "d": 0.0})
        plant.state.lower = np.array([-2.0 * np.pi, -12])
        plant.state.upper = np.array([+2.0 * np.pi, +12])
        plant.inputs["u"].lower = np.array([-1.0])
        plant.inputs["u"].upper = np.array([+1.0])
        plant.x0 = np.array([-np.pi, 0.0])
        cost = ml.QuadraticCost.from_system(plant, x_bar=np.zeros(2), Q=np.eye(2), R=np.eye(1))
        env = lib.Sys2Gym(plant, cost, dt=0.05, episode_length=10.0, x0=ml.Uniform([-np.pi, -6.0], [np.pi, 6.0]))
        env.clipping_states = False
        runs[name] = rollout(env)
        out[f"{name} backend"] = env.backend
    out.update(compare(runs["today"], runs["proto"]))
    record("3 vi_vs_lqr_vs_ppo_sb3: Sys2Gym(plant, cost, episode_length, x0=Uniform), automatic backend", out)


def case_failure_and_horizon():
    out = {}
    plant, cost = swing_up()
    narrow = BoxSet(np.array([-1.0, -3.0]), np.array([1.0, 3.0]))
    problems = {
        "failure (X, penalize_failure, failure_cost)": ml.PlanningProblem(
            plant, cost=cost, horizon=np.inf, X=narrow, penalize_failure=True, failure_cost=123.0,
            x0=ml.Uniform([-0.5, -0.5], [0.5, 0.5]), U=plant.input_box,
        ),
        "finite horizon with h": ml.PlanningProblem(
            plant, cost=ml.QuadraticCost.from_system(plant, Q=np.eye(2), R=np.eye(1), S=5.0 * np.eye(2)),
            horizon=2.0, x0=ml.Uniform([-0.5, -0.5], [0.5, 0.5]), U=plant.input_box,
        ),
    }
    for label, problem in problems.items():
        with warnings.catch_warnings():
            warnings.simplefilter("ignore")
            a = today.Sys2Gym.from_problem(problem, dt=0.05, episode_length=20.0, solver="euler")
            b = proto.Sys2Gym.from_problem(problem, dt=0.05, episode_length=20.0, solver="euler")
            out[label] = compare(rollout(a), rollout(b))
    record("4 from_problem's failure and horizon branches", out)


def case_two_paths_today():
    law = ml.Gaussian(np.zeros(6), [5.0, 5.0, 1.0, 1.0, 1.0, 0.2])
    drone = NormalizedDrone2D()
    drone.x0 = np.zeros(6)
    a = today.Sys2Gym(drone, HoverCost(), dt=0.05, x0=law, backend="numpy")
    problem = ml.PlanningProblem(drone, cost=HoverCost(), x0=law)
    b = today.Sys2Gym.from_problem(problem, dt=0.05, episode_length=10.0, backend="numpy")
    record("5 today: Sys2Gym(sys, cost) == from_problem(PlanningProblem(sys, cost))", compare(rollout(a), rollout(b)))


class FakeModel:
    """The stable-baselines3 face ``SB3Controller`` reads: two spaces and ``predict``."""

    def __init__(self, env):
        self.observation_space = env.observation_space
        self.action_space = env.action_space

    def predict(self, obs, deterministic=True):
        return np.tanh(np.asarray(obs)[:1]) * 0.5, None


def case_sb3():
    plant, cost = swing_up()
    env = today.Sys2Gym(plant, cost, dt=0.05, backend="numpy")
    model = FakeModel(env)
    out = {}
    for sys_arg in (None, plant):
        a = today.SB3Controller(model, sys=sys_arg)
        b = proto.SB3Controller(model, sys=sys_arg)
        x = np.array([0.3, -0.2])
        same_ports = all(
            np.array_equal(np.asarray(getattr(pa, k)), np.asarray(getattr(pb, k)))
            for pa, pb in ((a.inputs["x"], b.inputs["x"]), (a.outputs["u"], b.outputs["u"]))
            for k in ("lower", "upper", "labels", "units")
        )
        out["with sys" if sys_arg is not None else "no sys"] = {
            "ports identical": bool(same_ports),
            "output identical": bool(np.array_equal(a.ctl(None, x), b.ctl(None, x))),
        }
    record("6 SB3Controller", out)


def case_on_rollout():
    """7. ``from_problem`` today against the same view written on the RL environment's step."""
    out = {}
    plant, cost = swing_up()
    narrow = BoxSet(np.array([-1.0, -3.0]), np.array([1.0, 3.0]))
    problems = {
        "swing-up, infinite": ml.PlanningProblem(
            plant, cost=cost, horizon=np.inf, x0=ml.Uniform([-np.pi, -1.0], [np.pi, 1.0]), U=plant.input_box
        ),
        "failure, failure_cost=123": ml.PlanningProblem(
            plant, cost=cost, horizon=np.inf, X=narrow, penalize_failure=True, failure_cost=123.0,
            x0=ml.Uniform([-0.5, -0.5], [0.5, 0.5]), U=plant.input_box,
        ),
        "failure, failure_cost=None (the cost bound)": ml.PlanningProblem(
            plant, cost=cost, horizon=np.inf, X=narrow, penalize_failure=True,
            x0=ml.Uniform([-0.5, -0.5], [0.5, 0.5]), U=plant.input_box,
        ),
        "finite horizon with h": ml.PlanningProblem(
            plant, cost=ml.QuadraticCost.from_system(plant, Q=np.eye(2), R=np.eye(1), S=5.0 * np.eye(2)),
            horizon=2.0, x0=ml.Uniform([-0.5, -0.5], [0.5, 0.5]), U=plant.input_box,
        ),
    }
    for label, problem in problems.items():
        with warnings.catch_warnings():
            warnings.simplefilter("ignore")
            a = today.Sys2Gym.from_problem(problem, dt=0.05, episode_length=20.0, solver="euler", backend="numpy")
            b = proto.Sys2GymOnRollout(problem, dt=0.05, episode_length=20.0, solver="euler")
            ra, rb = rollout(a), rollout(b)
        row = compare(ra, rb)
        steps = [(x, y) for x, y in zip(ra, rb) if x[0] != "reset"]
        row["max |r_today − r_rollout|"] = max(abs(x[1] - y[1]) for x, y in steps)
        row["observations identical"] = all(x[0] == y[0] for x, y in zip(ra, rb))
        out[label] = row
    record("7 from_problem today vs the view on the RL environment's step", out)


if __name__ == "__main__":
    case_swing_up()
    case_drone()
    case_inverted()
    case_failure_and_horizon()
    case_two_paths_today()
    case_sb3()
    case_on_rollout()
    (HERE / "test_gym.json").write_text(json.dumps(RESULTS, indent=1, default=str))
