"""The step model of a problem: ``transition(x, u, k, params) -> (x_next, c_k)``, the evaluator its step problem delegates to."""

from __future__ import annotations

import numpy as np

from minilink.core.backends import array_module
from minilink.core.compile.evaluators.base import member_params
from minilink.core.costs import SampledCost
from minilink.core.system import System
from minilink.core.trajectory import Trajectory
from minilink.planning.evaluation import Evaluation
from minilink.planning.evaluator import EPISODE_LENGTH
from minilink.planning.policies import policy_from_block
from minilink.planning.problems import (
    PlanningProblem,
    at_design_point,
    require_cost,
)
from minilink.planning.step_problems import (
    StepPlanningProblem,
    require_no_period_on_ticks,
    sampled_cost_bound,
)

###############################################################################
# Public API
###############################################################################


class StepModel:
    """
    The step model of a problem: one tick of its plant and its stage cost, the one evaluator the step tools read.

    ``transition(x, u, k, params) -> (x_next, c_k)`` advances the plant one
    tick from ``x`` under ``u`` and returns the stage cost of the tick:

    - for a continuous problem at ``dt`` (``problem.discretize(dt)``),
      the plant stepped over one period, the input held, with
      ``c_k = ∫₀^dt e^{−ρτ} g dτ`` integrated beside the state by the same
      scheme and substeps (under one Euler step ``g dt`` to the last bit);
    - for a :class:`~minilink.planning.step_problems.StepPlanningProblem`, its
      system's ``step`` and its cost's ``c`` (a discretized problem's
      :class:`~minilink.core.costs.SampledCost` fused into the same one step,
      so its model equals the continuous problem's).

    ``J = Σ_{k<N} γᵏ c_k + γᴺ h(x_N)``. :attr:`n_steps` (``N``) is the horizon in ticks
    (``None`` infinite), :attr:`gamma` the discount per tick, :attr:`params`
    the tree every call reads (``params=None``: these numbers),
    :meth:`time_of` the time of tick ``k`` (``t0 + k dt``, or the tick for
    a native problem), :meth:`terminal` the terminal cost, :attr:`X`,
    :attr:`U` and :attr:`Xf` the sets. Value iteration, the RL environment and
    the judge read this model only; the step problem's ``transition``,
    ``terminal`` and ``rollout`` delegate to it.
    """

    def __init__(self, problem, *, dt=None, solver="rk4", substeps=1):
        self.problem = problem
        self.sys = problem.sys
        self.n = int(problem.sys.n)
        self.m = int(problem.sys.m)

        # A step problem: its own horizon, discount and stage
        if isinstance(problem, StepPlanningProblem):
            self.dt = problem.dt
            self.n_steps = problem.n_steps
            self.gamma = problem.gamma
            self.solver = None
            self.substeps = None
            cost = problem.cost
            self.stage = cost if isinstance(cost, SampledCost) else None

        # A continuous problem at dt: N = tf / dt, γ = e^{−ρ dt}, the stage its SampledCost
        else:
            require_period(dt)
            # Lazy import: the evaluator's grid helper loads with the first model
            from minilink.planning.evaluator import steps_of

            self.dt = float(dt)
            self.solver = solver
            self.substeps = int(substeps)
            rho = problem.discount_rate
            finite = problem.horizon_kind() == "finite"
            self.n_steps = steps_of(problem.horizon, self.dt) if finite else None
            self.gamma = float(np.exp(-rho * self.dt))
            self.stage = None
            if problem.cost is not None:
                self.stage = SampledCost(
                    problem.cost,
                    problem.sys,
                    self.dt,
                    solver=solver,
                    substeps=substeps,
                    discount_rate=rho,
                    t0=problem.t0,
                )

    @property
    def params(self) -> dict:
        """The numbers every call reads: ``plant`` (a random plant at its mean), ``cost``, the sets ``X`` and ``U``, ``x0``, ``t0``, and the discount; a set holding the plant reads it at its mean too."""
        problem = self.problem
        continuous = is_continuous(problem)

        # The design point, a random plant at its mean: a continuous problem's, the one
        # a discretized problem samples, or a native step problem's own
        source = problem if continuous or problem.origin is None else problem.origin
        tree = {
            "plant": problem.sys.params,
            "cost": None if problem.cost is None else problem.cost.params,
            "X": problem.X.params,
            "U": problem.U.params,
            "x0": np.asarray(problem.x0, dtype=float),
            "t0": problem.t0,
        }
        if continuous:
            tree["discount_rate"] = problem.discount_rate

        return at_design_point(tree, source)

    @property
    def period(self) -> float:
        """The length of one tick in the problem's time: ``dt`` (seconds), or ``1`` for a native problem's tick."""
        if self.dt is None:
            return 1.0

        return float(self.dt)

    @property
    def X(self):
        return self.problem.X

    @property
    def U(self):
        return self.problem.U

    @property
    def Xf(self):
        return self.problem.Xf

    @property
    def t0(self):
        return self.problem.t0

    def time_of(self, k, params=None):
        """The time of tick ``k``: ``t0 + k dt`` (seconds), or ``t0 + k`` (a native problem's ticks)."""
        t0 = self.t0 if params is None else params["t0"]
        dt = self.dt

        # A native problem counts ticks
        if dt is None:
            t_k = t0 + k
            return t_k

        t_k = t0 + k * dt

        return t_k

    def transition(self, x, u, k, params=None):
        """``(x_{k+1}, c_k)``: tick ``k`` of the plant and its stage cost."""
        t_k = self.time_of(k, params)

        return self.transition_at(x, u, t_k, params)

    def transition_at(self, x, u, t, params=None):
        """``(x_next, c)`` of the tick that starts at time ``t`` (a native problem's tick index)."""
        params = self.params if params is None else params
        require_cost(self.problem)

        # A continuous plant: the plant and its stage cost in one step
        if self.stage is not None:
            rho = params.get("discount_rate")
            return self.stage.stage_at(
                x, u, t, params["cost"], params["plant"], discount_rate=rho
            )

        # A native step system: its step and its cost's c
        x_next = self.sys.step(x, u, t, params["plant"])
        c = self.problem.cost.c(x, u, t, params["cost"])

        return x_next, c

    def step_at(self, x, u, t, plant_params=None):
        """``x_next`` alone of the tick that starts at ``t``: the plant over one period (no cost evaluated), on ``plant_params`` (``None``: the model's)."""
        plant = self.params["plant"] if plant_params is None else plant_params

        # A native step system: its own step at the tick
        if self.stage is None and not is_continuous(self.problem):
            return self.sys.step(x, u, t, plant)

        # A continuous plant (a discretized problem's too): the step model over one
        # period from the absolute time t, the input held
        # Lazy import: the step model loads with the first step
        from minilink.core.compile.evaluators.stepping import step_body

        if self.stage is not None:
            f, dt = self.stage.plant.f, self.stage.dt
            solver, substeps = self.stage.solver, self.stage.substeps
        else:
            f, dt, solver, substeps = self.sys.f, self.dt, self.solver, self.substeps

        def dynamics(x, u, tau):
            return f(x, u, tau, plant)

        return step_body(dynamics, x, u, u, t, dt, solver, substeps)

    def horizon_end(self):
        """The time of the horizon's end, ``t0 + horizon`` (ticks: ``t0 + N``); ``None`` for an infinite one."""
        if self.n_steps is None:
            return None
        t0 = self.t0

        if is_continuous(self.problem):
            t_end = t0 + self.problem.horizon
            return t_end

        t_end = self.time_of(self.n_steps)

        return t_end

    def stage_cost_at(self, x, u, t, params=None):
        """``c`` alone of the tick that starts at ``t``: :meth:`transition_at`'s cost, the plant not stepped where the scheme allows."""
        params = self.params if params is None else params
        require_cost(self.problem)

        if self.stage is not None:
            rho = params.get("discount_rate")
            return self.stage.stage_cost_at(
                x, u, t, params["cost"], params["plant"], discount_rate=rho
            )

        return self.problem.cost.c(x, u, t, params["cost"])

    def stage_cost_law(self, t, params=None):
        """``c(x, u)``: :meth:`stage_cost_at` of the tick that starts at ``t`` as a function of the pair, its laws built once (a table's cost)."""
        params = self.params if params is None else params
        cost = require_cost(self.problem)

        if self.stage is not None:
            rho = params.get("discount_rate")
            return self.stage.stage_cost_law(
                t, params["cost"], params["plant"], discount_rate=rho
            )

        # A native step cost: c(x, u, t) on its own numbers
        def native(x, u):
            return cost.c(x, u, t, params["cost"])

        return native

    def terminal(self, x, t=None, params=None):
        """The terminal cost ``h(x)`` at the horizon's end (or at ``t``); ``0`` on an infinite horizon."""
        params = self.params if params is None else params
        xp = array_module(x)
        if self.n_steps is None and t is None:
            return xp.asarray(0.0)

        t = self.time_of(self.n_steps, params) if t is None else t

        # A sampled stage: the continuous cost's h at the time t
        if self.stage is not None:
            h_N = self.stage.terminal_at(x, t, params["cost"])
            return h_N

        # A native step cost: its h at the tick t
        h_N = self.problem.cost.h(x, t, params["cost"])

        return h_N

    def gamma_at(self, params=None):
        """The discount per tick the tree gives: ``e^{−ρ dt}`` at its ``discount_rate`` (a continuous problem), else :attr:`gamma`."""
        params = self.params if params is None else params
        rho = params.get("discount_rate")
        if rho is None:
            return self.gamma
        xp = array_module(rho)
        dt = self.dt

        # γ = e^{−ρ dt}
        gamma = xp.exp(-rho * dt)

        return gamma

    @property
    def cost_bound(self) -> float:
        """
        The model's one cost bound: its own sum with the maxima, ``g_max dt Σ_{k<N} γᵏ + γᴺ h_max``.

        It bounds every stage, ``c_k ≤ g_max dt``; the infinite horizon is its
        geometric limit ``g_max dt / (1 − γ)``, no ``h``; a native step
        problem's is ``Σ γᵏ c_max + γᴺ h_max``. The judge on the model, the RL
        environment and value iteration read it.
        """
        return self.cost_bound_over(self.n_steps, self.gamma)

    @property
    def failure_cost(self) -> float:
        """What a failure is charged on the model: the problem's ``failure_cost`` when a number, else :attr:`cost_bound`."""
        return self.failure_cost_over(self.n_steps, self.gamma)

    def cost_bound_over(self, N, gamma) -> float:
        """
        The model's sum with the maxima over ``N`` ticks (``None``: its geometric limit) at the discount ``gamma`` per tick.

        One formula, each tool over the horizon its own sum runs: the RL
        environment over its episode, value iteration over its sweeps (to
        convergence: the geometric limit), the model's own over :attr:`n_steps`.
        """
        problem = self.problem

        # A continuous problem, or a discretized one: the continuous cost's sum at dt
        if is_continuous(problem):
            return sampled_cost_bound(problem, N, gamma, self.dt)
        if problem.origin is not None:
            return sampled_cost_bound(problem.origin, N, gamma, self.dt)

        # A native step problem: Σ_{k<N} γᵏ c_max + γᴺ h_max (N = None: its own horizon)
        return problem.cost_bound(N, gamma=gamma)

    def failure_cost_over(self, N, gamma) -> float:
        """What a failure is charged over ``N`` ticks at ``gamma``: the problem's ``failure_cost`` when a number, else :meth:`cost_bound_over`."""
        failure_cost = self.problem.failure_cost
        if failure_cost is None:
            return self.cost_bound_over(N, gamma)

        return failure_cost

    def rollout(self, policy, x0=None, params=None, n_steps=None) -> Trajectory:
        """
        The model's rollout under a law ``u = policy(x, t)``: a :class:`~minilink.core.trajectory.Trajectory` on the ticks.

        ``policy`` is a function or a controller block (its state on its
        measurement port, its other inputs at their nominal values).
        ``n_steps`` (``N``) defaults to the model's :attr:`n_steps`. The
        samples sit at the ticks' times ``t_k`` (:meth:`time_of`), ``x``
        ``(n, N + 1)``, ``u`` ``(m, N + 1)`` with the last input held at the
        final state; the signal ``"J"`` ``(1, N + 1)`` is the running sum
        ``J_k = Σ_{j<k} γʲ c_j``, the terminal ``γᴺ h(x_N)`` added at the last
        sample, so its last value is ``J``: the one sum every tool's score is.
        """
        params = self.params if params is None else params
        if isinstance(policy, System):
            policy = policy_from_block(policy)
        x = np.asarray(params["x0"] if x0 is None else x0, dtype=float)
        N = self.n_steps if n_steps is None else int(n_steps)
        require_horizon(N)
        gamma = float(self.gamma_at(params))
        m = self.m

        xs, us, Js = [x], [], [0.0]
        J = 0.0
        for k in range(N):
            t_k = self.time_of(k, params)
            u = np.asarray(policy(x, t_k), dtype=float).reshape(m)

            # x_{k+1}, c_k = transition(x_k, u_k, k); J += γᵏ c_k
            x, c = self.transition_at(x, u, t_k, params)
            J = J + gamma**k * float(c)
            xs.append(np.asarray(x, dtype=float))
            us.append(u)
            Js.append(J)

        # J += γᴺ h(x_N), at the last sample
        J = J + gamma**N * float(self.terminal(x, params=params))
        Js[-1] = J

        # The ticks t_0 … t_N, the last input held at the final state
        t = np.array([self.time_of(k, params) for k in range(N + 1)], dtype=float)
        u = np.stack([*us, us[-1]], axis=1)
        traj = Trajectory(
            t=t,
            x=np.stack(xs, axis=1),
            u=u,
            signals={"J": np.asarray(Js, dtype=float).reshape(1, -1)},
        )

        return traj


def step_model_of(problem, dt=None, *, solver="rk4", substeps=1) -> StepModel:
    """The problem's step model: a continuous problem's at ``dt`` on ``solver``, a step problem's own (it ticks on its own clock: no ``dt``)."""
    if is_continuous(problem):
        return StepModel(problem, dt=dt, solver=solver, substeps=substeps)

    require_no_period_on_ticks(problem, dt)

    return StepModel(problem)


def is_continuous(problem) -> bool:
    """Whether a problem is a continuous one (``PlanningProblem``, a running cost ``g``, compiled at a period), not a step problem."""
    return isinstance(problem, PlanningProblem)


def step_evaluation(
    problem, controller, n_trials=None, *, key=0, episode_length=None
) -> Evaluation:
    """
    The :class:`~minilink.planning.evaluation.Evaluation` of a controller on a step problem: its model's rollouts, scored.

    One run on a deterministic problem, ``n_trials`` draws of
    ``problem.realize(key, n_trials)`` otherwise, each the model's
    ``J = Σ γᵏ c_k + γᴺ h`` over its horizon (an infinite one over an episode
    of ``episode_length`` ticks, 10 by default), with the judge's facts: the
    least margin of ``x_k`` to ``X`` and of ``u_k`` to ``U``, the margin of
    ``x_N`` to ``Xf``, and with ``penalize_failure`` the model's failure cost
    (a run not finite: the model's cost bound and it).
    """
    model = step_model_of(problem)
    N = episode_ticks_of(model, episode_length)
    n = 1 if n_trials is None else int(n_trials)
    draws = problem.realize(key if problem.is_stochastic else None, n)
    one_run = problem.params
    failure_cost = model.failure_cost
    bound = model.cost_bound

    rows = []
    for i in range(n):
        params = member_params(draws, one_run, i)

        # The model's run: x_0 … x_N, u_0 … u_{N−1}, raw_cost = Σ γᵏ c_k + γᴺ h, the
        # running cost's last value
        traj = model.rollout(controller, params=params, n_steps=N)
        xs = traj.x.T
        us = traj.u[:, :N].T
        raw_cost = traj.signals["J"][0, -1]
        t = [model.time_of(k, params) for k in range(N + 1)]

        # The judge's facts: finite, the least margin to X and U, the margin to Xf,
        # each set on the trial's numbers
        finite = bool(np.all(np.isfinite(xs)) and np.all(np.isfinite(us)))
        X_params = params["X"]
        U_params = params["U"]
        margin_X = min(
            float(np.min(problem.X.margin(x, t_k, X_params))) for x, t_k in zip(xs, t)
        )
        margin_U = min(
            float(np.min(problem.U.margin(u, x, t_k, U_params)))
            for u, x, t_k in zip(us, xs, t)
        )
        feasibility_margin = min(margin_X, margin_U)
        failed = not finite or feasibility_margin < 0.0
        reachability_margin = np.inf
        if problem.Xf is not None:
            reachability_margin = float(
                np.min(problem.Xf.margin(xs[-1], t[-1], params.get("Xf")))
            )
        reached = finite and reachability_margin >= 0.0

        # J = raw_cost, or with the failure charged raw_cost + failure_cost · (failed or
        # not reached), and the cost bound + failure_cost for a run not finite
        raw_cost = float(raw_cost) if finite else np.inf
        J = raw_cost
        if problem.penalize_failure:
            charged = failure_cost if failed or not reached else 0.0
            J = (raw_cost if finite else bound) + charged

        rows.append(
            (
                raw_cost,
                J,
                feasibility_margin,
                failed,
                reachability_margin,
                reached,
                xs[0],
            )
        )

    return Evaluation(
        raw_cost=np.array([row[0] for row in rows]),
        J=np.array([row[1] for row in rows]),
        feasibility_margin=np.array([row[2] for row in rows]),
        failed=np.array([row[3] for row in rows]),
        reachability_margin=np.array([row[4] for row in rows]),
        reached=np.array([row[5] for row in rows]),
        x0=np.stack([row[6] for row in rows]),
        criterion=problem.criterion,
    )


###############################################################################
# Internal machinery
###############################################################################


def require_period(dt):
    """Refuse a continuous problem's step model without its period."""
    if dt is None:
        raise ValueError(
            "a continuous problem's step model needs its period: problem.discretize(dt)"
        )


def require_horizon(N):
    """Refuse a rollout with no number of ticks, or with none to roll."""
    if N is None:
        raise ValueError("an infinite horizon needs n_steps= for a rollout")
    if N < 1:
        raise ValueError(f"a rollout runs at least one tick, got n_steps={N}")


def episode_ticks_of(model, episode_length=None) -> int:
    """The ticks of a model's rollout: its horizon ``N``, else an episode of ``episode_length`` (10 by default) in its time."""
    if model.n_steps is not None:
        return int(model.n_steps)

    length = EPISODE_LENGTH if episode_length is None else float(episode_length)

    return max(1, int(round(length / model.period)))
