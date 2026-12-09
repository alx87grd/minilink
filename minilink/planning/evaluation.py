"""The scores of a run: the problem's failure cost, its margins, and the Evaluation record of a batch."""

from __future__ import annotations

import math
import warnings
from dataclasses import dataclass
from functools import lru_cache

import numpy as np

from minilink.core.backends import (
    array_module,
    ensure_jax_x64,
)
from minilink.core.sets import InputSet
from minilink.core.trajectory import Trajectory

PROBLEM_FAILURE_COST = "problem"  # evaluation_row's failure cost read from the problem


# The run's discounted running cost, integrated with the state: the evaluator's recorded signal
RUNNING_COST = "plant:running_cost"

###############################################################################
# Public API
###############################################################################


@dataclass(frozen=True)
class Evaluation:
    """
    The scores of the runs of one evaluation: one row per run, and their statistics.

    A pytree record (traceable inside a trace, plain arrays outside), each field
    of shape ``(n_trials,)``:

    - ``raw_cost``: ``∫_{t0}^{tf} e^{−ρ(t − t0)} g dt + e^{−ρ(tf − t0)} h(x(tf))``,
      ``tf`` the run's end, ``+inf`` for a run that is not finite;
    - ``J``: the raw cost, plus the problem's failure cost when the run failed or
      missed the goal (with ``penalize_failure`` on);
    - ``feasibility_margin``: the least margin of ``x`` to ``X`` and of ``u`` to
      ``U`` along the run, and ``failed`` (not finite, or a negative margin);
    - ``reachability_margin``: the margin of ``x(tf)`` to ``Xf`` (``+inf`` without
      ``Xf``), and ``reached`` (a finite run ending in ``Xf``);
    - ``x0``: the starts, ``(n_trials, n)``.

    :attr:`objective` is the problem's criterion over ``J``: the one number a
    program minimizes.
    """

    raw_cost: object
    J: object
    feasibility_margin: object
    failed: object
    reachability_margin: object
    reached: object
    x0: object
    trajectories: list | None = None
    criterion: object = "expectation"

    @property
    def n_trials(self) -> int:
        """Number of runs."""
        return int(np.shape(self.J)[0])

    @property
    def objective(self):
        """The criterion over the runs' ``J``: the mean, a CVaR or the worst."""
        return reduce_criterion(self.J, self.criterion)

    @property
    def mean(self):
        """Mean of ``J`` over the runs."""
        return array_module(self.J).mean(self.J)

    @property
    def std(self):
        """Standard deviation of ``J`` over the runs."""
        return array_module(self.J).std(self.J)

    @property
    def worst(self):
        """Largest ``J`` over the runs."""
        return array_module(self.J).max(self.J)

    def cvar(self, alpha):
        """Mean of the worst ``ceil(alpha · n)`` values of ``J``."""
        return reduce_criterion(self.J, ("cvar", alpha))

    @property
    def feasibility_rate(self):
        """Fraction of the runs that stayed finite, in ``X`` and in ``U``."""
        return array_module(self.J).mean(~self.failed)

    @property
    def reachability_rate(self):
        """Fraction of the runs that ended in ``Xf``."""
        return array_module(self.J).mean(self.reached)

    @property
    def success_rate(self):
        """Fraction of the runs that stayed feasible and ended in ``Xf``."""
        return array_module(self.J).mean(self.reached & ~self.failed)

    # Display

    def __str__(self) -> str:
        if self.n_trials == 1:
            notes = []
            if bool(self.failed[0]):
                notes.append("failed")
            if not bool(self.reached[0]):
                notes.append("goal missed")
            note = f" ({', '.join(notes)})" if notes else ""
            return (
                f"J = {float(self.J[0]):.4g}{note}, raw cost = {float(self.raw_cost[0]):.4g}, "
                f"feasibility margin = {float(self.feasibility_margin[0]):.3g}"
            )

        return (
            f"J over {self.n_trials} runs: objective {float(self.objective):.4g}, "
            f"mean {float(self.mean):.4g}, std {float(self.std):.4g}, "
            f"worst {float(self.worst):.4g}; feasible {100 * float(self.feasibility_rate):.0f}%, "
            f"reached {100 * float(self.reachability_rate):.0f}%"
        )


def evaluation_row(
    problem,
    traj: Trajectory,
    *,
    horizon=None,
    params=None,
    failure_cost=PROBLEM_FAILURE_COST,
    cost_bound=None,
    running_cost=None,
) -> dict:
    """
    The scores of one plant run under the problem: the formula every evaluation reports.

    ``traj`` is the plant's run (its state and its input on a time grid). On the
    trajectory's array module, so it traces under JAX::

        finite              = every x_k and u_k finite
        feasibility_margin  = min over the run of X.margin(x_k, t_k), U.margin(u_k, x_k, t_k)
                              (−inf when not finite)
        failed              = feasibility_margin < 0
        reachability_margin = Xf.margin(x(t_end), t_end)  (−inf when not finite)
        reached             = reachability_margin ≥ 0  (no Xf: finite)
        raw_cost            = ∫ e^{−ρ(t − t0)} g dt + e^{−ρ horizon} h(x(t_end), t_end)
                              (+inf when not finite), t_end = t0 + horizon
        J                   = raw_cost, or with penalize_failure on
                              raw_cost + failure_cost · (failed or not reached)   finite
                              cost_bound + failure_cost                       not finite

    A run that is not finite is in no set: its two margins are ``−inf``, read
    after the sets are evaluated on zeros (a safe ``where``), and with
    the failure charged its cost term is the problem's cost bound, the largest cost a finite
    run can reach: its ``J`` stays finite and above that of any finite run. Its
    gradient is not defined, since the rollout itself overflowed before the
    ``where``. ``running_cost`` is the run's integral of
    ``e^{−ρ(t − t0)} g`` carried with the state by the step model (the
    evaluator's), ``(N + 1,)``; without it, a logged run, the integral is
    the trapezoid on the samples. ``horizon`` is the run's length (by default the
    run's own, ``t[-1] − t0``) and ``t0`` its start. ``params`` overrides
    the problem's own leaves (``"cost"``, the sets' by role, ``"t0"``,
    ``"discount_rate"``); ``None`` reads the problem's. ``failure_cost``
    is the cost of a failure (``None``: not charged); by default the problem's.
    ``cost_bound`` is the cost bound of a run not finite; by default the one
    :func:`failure_charge` resolves with the failure cost, the problem's
    ``cost_bound(horizon)``, its ``1e6`` fallback when the boxes bound no cost.
    """
    params = problem_leaves(problem) if params is None else params
    xp = array_module(traj.x)

    cost_fn = problem.cost
    rho = params.get("discount_rate", problem.discount_rate)
    t0 = params.get("t0", problem.t0)
    finite_horizon = problem.horizon_kind() == "finite"
    X = problem.X
    U = problem.U
    cost_params = params.get("cost")
    X_params = params.get("X")
    U_params = params.get("U")
    Xf_params = params.get("Xf")

    t = traj.t
    x = traj.x.T
    u = traj.u.T
    horizon = t[-1] - t0 if horizon is None else horizon
    t_end = t0 + horizon
    if cost_bound is None:
        failure_cost, cost_bound = failure_charge(
            problem, horizon, failure_cost=failure_cost
        )
    elif failure_cost is PROBLEM_FAILURE_COST:
        failure_cost, _ = failure_charge(problem, horizon)

    # Finite: every sample, then the run on zeros where it is not (the safe where)
    finite = xp.all(xp.isfinite(x)) & xp.all(xp.isfinite(u))
    x = xp.where(finite, x, 0.0)
    u = xp.where(finite, u, 0.0)

    # The least margin to X and U along the run, the margin of x(t_end) to Xf
    feasibility_margin = xp.minimum(
        least_margin(lambda xk, uk, tk: X.margin(xk, tk, X_params), x, u, t),
        least_margin(lambda xk, uk, tk: U.margin(uk, xk, tk, U_params), x, u, t),
    )
    if problem.Xf is None:
        reachability_margin = xp.asarray(xp.inf)
    else:
        reachability_margin = xp.min(problem.Xf.margin(x[-1], t_end, Xf_params))

    # raw_cost = ∫ e^{−ρ(t − t0)} g dt + e^{−ρ horizon} h(x(t_end), t_end): the
    # integral the run carried, or the trapezoid on a logged run's samples; 0
    # without a cost, the run judged on X, U and Xf only
    if cost_fn is None:
        raw_cost = xp.zeros(())
    else:
        if running_cost is None:
            safe_traj = Trajectory(t=t, x=x.T, u=u.T)
            _, running = cost_fn.integrate(
                safe_traj, discount_rate=rho, params=cost_params, t0=t0
            )
        else:
            running = xp.where(finite, running_cost, 0.0)
        raw_cost = running[-1]
        if finite_horizon:
            raw_cost = raw_cost + xp.exp(-rho * horizon) * cost_fn.h(
                x[-1], t_end, cost_params
            )

    return verdict(
        finite,
        feasibility_margin,
        reachability_margin,
        raw_cost,
        failure_cost,
        cost_bound,
    )


def verdict(
    finite, feasibility_margin, reachability_margin, raw_cost, failure_cost, cost_bound
) -> dict:
    """
    One trajectory's row from its facts: the judge of a continuous trajectory and of a step model's.

    ``finite`` says every sample is; the two margins and ``raw_cost`` are the
    trajectory's own (of any value when it is not finite). ``failure_cost``
    is the cost of a failure (``None``: not charged), ``cost_bound`` the cost
    of a trajectory that is not finite. On the facts' array module.
    """
    xp = array_module(finite, feasibility_margin, reachability_margin, raw_cost)
    finite = xp.asarray(finite)

    # A trajectory that is not finite is in no set: both margins −inf, its cost +inf
    feasibility_margin = xp.where(finite, feasibility_margin, -xp.inf)
    reachability_margin = xp.where(finite, reachability_margin, -xp.inf)
    raw_cost = xp.where(finite, raw_cost, xp.inf)

    # failed: it left X or U; reached: it ends in Xf
    failed = feasibility_margin < 0.0
    reached = reachability_margin >= 0.0

    # J = raw_cost, or with the failure charged raw_cost + failure_cost · (failed or
    # not reached), and cost_bound + failure_cost for a trajectory not finite
    if failure_cost is None:
        J = raw_cost
    else:
        charged = xp.where(failed | ~reached, failure_cost, 0.0)
        J = xp.where(finite, raw_cost, cost_bound) + charged

    return {
        "raw_cost": raw_cost,
        "J": J,
        "feasibility_margin": feasibility_margin,
        "failed": failed,
        "reachability_margin": reachability_margin,
        "reached": reached,
    }


def evaluate_trajectory(problem, traj: Trajectory) -> Evaluation:
    """
    The :class:`Evaluation` of a trajectory you already hold: one row, by :func:`evaluation_row`.

    A loop's run is projected to the plant's by its ``plant`` role
    (``traj.of("plant")``); a trajectory without roles is the plant's own only
    when its ``x`` and ``u`` have the plant's sizes and it records no signals
    (a logged run). A loop's run from the evaluator carries its running cost,
    the stage cost integrated with the state, so its score is the
    evaluator's; a logged run, which has none, is scored by the trapezoid on
    its samples. On the trajectory's array module.
    """
    run = plant_trajectory_of(traj, problem)
    xp = array_module(run.x)

    # A loop's run carries its running cost: its score is the evaluator's;
    # a logged run is scored on its samples by the trapezoid
    running = traj.signals.get(RUNNING_COST)
    row = evaluation_row(
        problem, run, running_cost=None if running is None else running[0]
    )

    return Evaluation(
        **{name: xp.reshape(value, (1,)) for name, value in row.items()},
        x0=xp.reshape(run.x[:, 0], (1, -1)),
        trajectories=[traj],
        criterion=criterion_of(problem),
    )


def least_margins(constraints: dict, traj: Trajectory) -> dict:
    """
    Each named set's least margin along a run you already hold: below zero, the run left it.

    ``constraints`` maps a name to a state set (``margin(x, t)``) or an input set
    (``margin(u, x, t)``); each entry of the result is ``min_k min mᵢ(z_k)`` over the
    run's samples and the set's rows, ``+inf`` for a set with no rows. A loop's run is
    read on its plant (``traj.of("plant")``), a logged run as it is. A read after the
    run, which no evaluation computes: the evaluation's single ``feasibility_margin`` is
    the least of these when the sets are the members of ``X`` and ``U``. Plain floats
    for a run on NumPy, so the result prints as numbers; JAX scalars for a run on JAX,
    so it traces.
    """
    run = traj
    if "plant" in traj.roles:
        require_recorded_input(traj, "plant")
        run = traj.of("plant")

    t = run.t
    x = run.x.T
    u = run.u.T
    on_numpy = array_module(x) is np

    # The least margin of each set over the samples, min_k min mᵢ(x_k, u_k, t_k)
    margins = {}
    for name, set_ in constraints.items():
        least = least_margin(margin_function_of(set_), x, u, t)
        margins[name] = float(least) if on_numpy else least

    return margins


###############################################################################
# Internal machinery
###############################################################################


def plant_trajectory_of(traj, problem=None):
    """The plant's trajectory in ``traj``: its ``plant`` role, else ``traj`` itself, a logged plant trajectory (checked against ``problem``'s plant when one is given)."""
    if "plant" in traj.roles:
        require_recorded_input(traj, "plant")
        return traj.of("plant")
    if problem is None:
        return traj

    plant = problem.sys
    sizes = (int(traj.x.shape[0]), int(traj.u.shape[0]))
    if traj.signals:
        raise ValueError(
            "a trajectory with recorded signals and no 'plant' role: score a loop's "
            "run as its diagram returned it (it names its plant), and the plant's own "
            "run, a planner's plan included, without its signals: "
            "Trajectory(traj.t, traj.x, traj.u)"
        )
    if sizes != (int(plant.n), int(plant.m)):
        raise ValueError(
            f"the trajectory's (n, m) = {sizes} is not the plant's "
            f"({int(plant.n)}, {int(plant.m)}): pass the plant's run"
        )

    return traj


def least_margin(margin, x, u, t):
    """``min_k min margin(x_k, u_k, t_k)`` over the run (``+inf`` for no rows)."""
    xp = array_module(x)
    if xp is np:
        rows = [xp.reshape(margin(xk, uk, tk), (-1,)) for xk, uk, tk in zip(x, u, t)]
        values = xp.concatenate(rows) if rows else xp.zeros(0)
    else:
        jax = ensure_jax_x64()
        values = jax.vmap(lambda xk, uk, tk: xp.reshape(margin(xk, uk, tk), (-1,)))(
            x, u, t
        )

    if values.size == 0:
        return xp.asarray(xp.inf)

    least = xp.min(values)

    return least


def problem_leaves(problem) -> dict:
    """The problem's own leaves of a run's tree: ``"cost"``, the sets' parameters by role, ``"x0"``, ``"t0"``, ``"discount_rate"``."""
    leaves = {"cost": problem.cost.params if problem.cost is not None else None}
    for role in ("X", "U", "Xf"):
        set_params = getattr(getattr(problem, role), "params", None)
        if set_params:
            leaves[role] = set_params
    leaves["x0"] = problem.x0
    leaves["t0"] = problem.t0
    leaves["discount_rate"] = problem.discount_rate

    return leaves


def failure_charge(
    problem,
    horizon,
    cost_params=None,
    discount_rate=None,
    *,
    failure_cost=PROBLEM_FAILURE_COST,
):
    """
    ``(failure_cost, cost_bound)``: what a failed or missed run of length ``horizon`` is charged, and what a run that is not finite is charged in place of its cost.

    Both ``None`` with the failure not charged. The failure cost is the
    problem's ``failure_cost``, else its cost bound; a given ``failure_cost``
    (``None``: not charged) is taken as it is. The cost bound is the problem's
    :meth:`cost_bound`: the failure cost itself when that is the bound, else
    computed here, once, its ``1e6`` fallback not announced, the failure cost
    being the problem's own number. ``cost_params`` are the cost's numbers the
    bound is taken at (an evaluation's overridden weights; ``None`` reads the
    cost's own), ``discount_rate`` the evaluation's rate (``None``: the
    problem's).
    """
    if failure_cost is PROBLEM_FAILURE_COST:
        failure_cost = None
        if problem.penalize_failure:
            failure_cost = problem.failure_cost_at(
                horizon, discount_rate=discount_rate, params=cost_params
            )
    if failure_cost is None:
        return None, None
    if problem.failure_cost is None:
        return failure_cost, failure_cost

    with warnings.catch_warnings():
        warnings.simplefilter("ignore")
        cost_bound = problem.cost_bound(
            horizon, discount_rate=discount_rate, params=cost_params
        )

    return failure_cost, cost_bound


def criterion_of(problem):
    """The criterion over the runs: the problem's, or the expectation of one run."""
    return getattr(problem, "criterion", "expectation")


def reduce_criterion(J, criterion):
    """The criterion over ``J``: ``"expectation"``, ``"worst_case"`` or ``("cvar", α)``."""
    xp = array_module(J)

    # E[J], max J, or CVaR_α: the mean of the worst ⌈α n⌉ runs
    if criterion == "expectation":
        objective = xp.mean(J)
    elif criterion == "worst_case":
        objective = xp.max(J)
    else:
        _, alpha = criterion
        n = J.shape[0]
        k = max(
            1, math.ceil(round(float(alpha) * n, 9))
        )  # 0.07 · 100 is 7.000000000000001
        worst = xp.sort(J)[n - k :]
        objective = xp.mean(worst)

    return objective


@lru_cache(maxsize=None)
def register_evaluation_pytree():
    """Register :class:`Evaluation` as a JAX pytree: the arrays as children, the criterion static."""
    jax = ensure_jax_x64()

    fields = (
        "raw_cost",
        "J",
        "feasibility_margin",
        "failed",
        "reachability_margin",
        "reached",
        "x0",
        "trajectories",
    )

    def flatten(record):
        return [getattr(record, name) for name in fields], record.criterion

    def unflatten(criterion, children):
        return Evaluation(**dict(zip(fields, children)), criterion=criterion)

    jax.tree_util.register_pytree_node(Evaluation, flatten, unflatten)


def require_recorded_input(traj, role):
    """Refuse a block's run whose input the run did not record: a score of it needs the input."""
    if traj.roles[role]["u"] is None:
        raise ValueError(
            f"this run records no input for {role!r}: simulate with "
            f"record=({role + ':u'!r},), or score the loop with "
            f"loop.compute_cost(cost, of={role!r})"
        )


def margin_function_of(set_):
    """The set's margin as ``(x, u, t) → rows``: an input set reads ``u`` at ``(x, t)``, a state set ``x``."""
    if isinstance(set_, InputSet):
        return lambda xk, uk, tk: set_.margin(uk, xk, tk)

    return lambda xk, uk, tk: set_.margin(xk, tk)
