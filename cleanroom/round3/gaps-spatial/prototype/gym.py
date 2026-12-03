"""The Gymnasium view of a planning problem, from scratch: one class, then the same view on the RL environment's step.

An environment step is the problem's step model at the period ``dt``, the action held::

    x_{k+1} = Φ(x_k, u_k)          (RK4 or Euler on the compiled plant, ``substeps`` per period)
    r_k     = −g(x_k, u_k, t_k) dt

and the episode ends as the RL environment ends it: leaving ``X`` is a failure
(terminated, charged the failure cost), the end of a finite horizon is charged ``h``
(terminated), leaving the plant's state box or passing ``episode_length`` is a truncation. ``reset``
draws ``x0`` from the problem's start law with the environment's generator.

``Sys2Gym(sys, cost, x0=law)`` is the same environment on the problem
``PlanningProblem(sys, cost=cost, x0=law)``: no ``X``, an infinite horizon, so only the
truncations end an episode. ``SB3Controller`` brings a trained model back as a block.
"""

from __future__ import annotations

import gymnasium as gym
import numpy as np
from gymnasium import spaces

from minilink.core.compile.compiler import compile_auto
from minilink.core.system import System
from minilink.planning.problems import PlanningProblem, require_cost


class Sys2Gym(gym.Env):
    """A planning problem as a ``gymnasium.Env``: ``reward = −g dt``, failures and horizon as the RL environment counts them."""

    metadata = {"render_modes": ["human"]}

    def __init__(self, sys, cost, *, dt=0.05, episode_length=10.0, t0=0.0, x0=None, **options):
        problem = PlanningProblem(sys, cost=cost, x0=sys.x0 if x0 is None else x0, t0=t0)
        self.setup(problem, dt, episode_length, **options)

    @classmethod
    def from_problem(cls, problem, dt=0.05, episode_length=None, **options):
        """The environment of ``problem``: a finite horizon is the episode's length, else ``episode_length`` (10 s)."""
        env = cls.__new__(cls)
        finite = problem.horizon_kind() == "finite"
        length = float(problem.horizon) if finite else float(episode_length or 10.0)
        env.setup(problem, dt, length, **options)
        return env

    def setup(self, problem, dt, episode_length, *, solver="rk4", substeps=1, backend=None, render_mode=None):
        self.problem, self.sys = problem, problem.sys
        self.cost = require_cost(problem)
        self.dt, self.t0, self.episode_length = dt, float(problem.t0), episode_length
        self.solver, self.substeps = solver, int(substeps)
        if backend is None:
            self.backend, self.evaluator = compile_auto(self.sys)
        else:
            self.backend, self.evaluator = backend, self.sys.compile(backend=backend, verbose=False)

        # The spaces: the state box observed (state feedback), the input box acted on
        box_x, box_u = self.sys.state.box, self.sys.input_box.box
        self.x_lb, self.x_ub = box_x.lower.astype(np.float32), box_x.upper.astype(np.float32)
        self.u_lb, self.u_ub = box_u.lower.astype(np.float32), box_u.upper.astype(np.float32)
        self.observation_space = spaces.Box(self.x_lb, self.x_ub)
        self.action_space = spaces.Box(self.u_lb, self.u_ub)
        self.clipping_inputs, self.clipping_states = True, False

        # The episode's rule: leaving X fails, a finite horizon ends with h
        self.finite_horizon = problem.horizon_kind() == "finite"

        self.render_mode, self.animator = render_mode, None
        self.x, self.u, self.t = np.asarray(self.sys.x0, float).copy(), self.sys.u_nominal, self.t0

    def observe(self):
        y = np.asarray(self.sys.h(self.x, self.u, self.t), dtype=self.observation_space.dtype)
        return y, {"state": self.x, "action": self.u}

    def reset(self, seed=None, options=None):
        super().reset(seed=seed)
        self.x = np.asarray(self.problem.sample_x0(self.np_random), dtype=float)
        self.u, self.t = self.sys.u_nominal, self.t0
        if self.animator is not None:
            self.animator.forget_kinematic_geometry()
        return self.observe()

    def step(self, u):
        u = np.asarray(u, dtype=float).reshape(-1)
        if self.clipping_inputs:
            u = np.clip(u, self.u_lb, self.u_ub)
        x, t, dt = self.x, self.t, self.dt

        # x_{k+1} = Φ(x_k, u_k), and r_k = −g(x_k, u_k, t_k) dt
        x_next = np.asarray(self.evaluator.step(x, u, t, dt=dt, solver=self.solver, substeps=self.substeps), dtype=float)
        if self.clipping_states:
            x_next = np.clip(x_next, self.x_lb, self.x_ub)
        r = -float(self.cost.g(x, u, t)) * dt
        self.x, self.t, self.u = x_next, t + dt, u

        # The episode's end: a failure, the horizon's end, the time limit or the box
        failed = not self.problem.X.contains(x_next, self.t, None)
        ended = self.t >= self.t0 + self.episode_length - 0.5 * dt
        out_of_box = bool(np.any(x_next < self.x_lb) or np.any(x_next > self.x_ub))
        if failed:
            r -= float(self.problem.failure_cost_at(self.episode_length, dt=dt))
        if self.finite_horizon and ended:
            r -= float(self.cost.h(x_next, self.t))
        terminated = bool(failed or (self.finite_horizon and ended))
        truncated = bool(not terminated and (ended or out_of_box))

        if self.render_mode == "human":
            self.render()
        return (*self.observe()[:1], r, terminated, truncated, self.observe()[1])

    def render(self):
        if self.render_mode != "human":
            return
        if self.animator is None:
            from minilink.graphical.animation.animator import Animator, make_renderer

            self.animator = Animator(self.sys)
            self.renderer = make_renderer("matplotlib", self.animator)
            self.animator.open_live_scene(self.renderer, self.x, self.u, self.t)
        else:
            self.animator.update_live_frame(self.renderer, self.x, self.u, self.t)


class SB3Controller(System):
    """``u = π(x)``: a trained model's deterministic ``predict`` as a feedback block, ports labelled from ``sys``."""

    def __init__(self, model, sys=None, name=None):
        super().__init__()
        if name is not None:
            self.name = name
        self.model = model
        n, m = int(model.observation_space.shape[0]), int(model.action_space.shape[0])
        obs, act = model.observation_space, model.action_space
        x_port = dict(lower=np.asarray(obs.low, float), upper=np.asarray(obs.high, float))
        u_port = dict(lower=np.asarray(act.low, float), upper=np.asarray(act.high, float))
        if sys is not None:
            x_port = dict(labels=list(sys.state.labels), units=list(sys.state.units), lower=sys.state.lower, upper=sys.state.upper)
            if "u" in sys.inputs:
                port = sys.inputs["u"]
                u_port = dict(labels=list(port.labels), units=list(port.units), lower=port.lower, upper=port.upper)
        self.add_input_port("x", dim=n, **x_port)
        self.add_output_port("u", dim=m, function=self.ctl, dependencies=("x",), **u_port)

    def ctl(self, x, u, t=0, params=None):
        """``u = π(x)``; the ``x`` input port carries the plant state in ``u``."""
        action, _ = self.model.predict(np.asarray(u, dtype=np.float32), deterministic=True)
        return np.asarray(action, dtype=float).reshape(-1)


###############################################################################
# The same view on the RL environment's step: one owner of an episode's rules
###############################################################################


class Sys2GymOnRollout(gym.Env):
    """``from_problem``'s environment as a stateful face of the RL environment's pure ``reset`` and ``step``."""

    def __init__(self, problem, dt=0.05, episode_length=None, *, solver="rk4", substeps=1):
        from minilink.planning.environment import RolloutEnvironment

        self.env = RolloutEnvironment(
            problem, dt=dt, episode_length=episode_length, solver=solver, substeps=substeps, backend="numpy"
        )
        self.sys = problem.sys
        box_x, box_u = self.sys.state.box, self.sys.input_box.box
        self.observation_space = spaces.Box(box_x.lower.astype(np.float32), box_x.upper.astype(np.float32))
        self.action_space = spaces.Box(box_u.lower.astype(np.float32), box_u.upper.astype(np.float32))

    def reset(self, seed=None, options=None):
        super().reset(seed=seed)
        self.x, self.t = np.asarray(self.env.reset(self.np_random), dtype=float), self.env.t0
        return self.observe(), {"state": self.x}

    def step(self, u):
        u = np.clip(np.asarray(u, dtype=float).reshape(-1), self.action_space.low, self.action_space.high)
        self.x, self.t, r, terminated, truncated = self.env.step(self.x, u, self.t, None)
        self.x = np.asarray(self.x, dtype=float)
        return self.observe(), float(r), bool(terminated), bool(truncated), {"state": self.x}

    def observe(self):
        return np.asarray(self.sys.h(self.x, self.sys.u_nominal, self.t), dtype=np.float32)
