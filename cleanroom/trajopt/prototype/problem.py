"""The planning problem: a system, its sets, a cost and a horizon, stochastic by its parts."""

from __future__ import annotations

import copy
import math

import numpy as np

from minilink.core.distributions import Distribution
from minilink.core.sets import BoxInputSet, BoxSet, SingletonSet


class PlanningProblem:
    """
    min J = ∫_{t0}^{t0+T} e^{−ρ(t−t0)} g(x, u, t) dt + e^{−ρT} h(x(t0+T))
    s.t. ẋ = f(x, u, t; p),  x ∈ X,  u ∈ U,  x(t0) = x0,  x(t0+T) ∈ Xf.

    ``x0`` is a point or a ``Distribution``; ``horizon`` ``None`` or ``inf`` is the
    infinite horizon; ``failure_cost`` a number charges a run that leaves ``X``
    or ``U``, is not finite, or misses ``Xf`` (``None``: no charge);
    ``disturbances`` are source blocks on the plant's ports, ``distributions``
    laws in the shape of the plant's parameter tree.
    """

    def __init__(
        self,
        sys,
        *,
        x0=None,
        cost=None,
        horizon=None,
        X=None,
        U=None,
        Xf=None,
        t0=0.0,
        discount_rate=0.0,
        failure_cost=None,
        disturbances=None,
        distributions=None,
    ):
        self.sys = sys
        self.x0_law = x0 if isinstance(x0, Distribution) else None
        self.x0 = start_point_of(sys, x0)
        self.cost = cost
        self.horizon = None if horizon is None or math.isinf(horizon) else float(horizon)
        self.X = X
        self.U = BoxInputSet(U) if isinstance(U, BoxSet) else U
        self.Xf = SingletonSet(Xf) if isinstance(Xf, (np.ndarray, list, tuple)) else Xf
        self.t0 = float(t0)
        self.discount_rate = float(discount_rate)
        self.failure_cost = failure_cost
        self.disturbances = {} if disturbances is None else dict(disturbances)
        self.distributions = {} if distributions is None else distributions

    @property
    def is_stochastic(self):
        return self.x0_law is not None or bool(self.distributions) or bool(self.disturbances)

    @property
    def params(self):
        """The numbers by role: the start, the start time, the plant's, the cost's."""
        params = {
            "x0": np.array(self.x0),
            "t0": self.t0,
            "plant": copy.deepcopy(self.sys.params),
            "cost": {} if self.cost is None else copy.deepcopy(self.cost.params),
        }
        return params

    def replace(self, **changes):
        """A derived problem, this one untouched."""
        fields = {
            "x0": self.x0_law if self.x0_law is not None else self.x0,
            "cost": self.cost,
            "horizon": self.horizon,
            "X": self.X,
            "U": self.U,
            "Xf": self.Xf,
            "t0": self.t0,
            "discount_rate": self.discount_rate,
            "failure_cost": self.failure_cost,
            "disturbances": self.disturbances,
            "distributions": self.distributions,
        }
        fields.update(changes)
        return PlanningProblem(self.sys, **fields)

    def sample_x0(self, key, n=None):
        """Draws of the start: ``(n, state_dim)``; the point repeated on a deterministic start."""
        if self.x0_law is None:
            return self.x0 if n is None else np.tile(self.x0, (n, 1))
        return self.x0_law.sample(key, n)

    # The one judge (judge.py)

    def compile(self, controller, dt=None, **options):
        from judge import ProblemEvaluator

        return ProblemEvaluator(self, controller, dt, **options)

    def evaluate(self, controller, dt=None, *, n_trials=None, key=0, trajectories=False, **options):
        J = self.compile(controller, dt, **options)
        return J.evaluate(J.realize(key, n_trials), trajectories=trajectories)

    def compare(self, dt=None, *, n_trials=None, key=0, **entries_and_options):
        from judge import compare

        return compare(self, dt, n_trials, key, **entries_and_options)


###############################################################################
# Internal machinery
###############################################################################


def start_point_of(sys, x0):
    """The start as a point: the law's mean, the given point, or the system's own start."""
    if x0 is None:
        return np.asarray(sys.x0, dtype=float).copy()
    if isinstance(x0, Distribution):
        return np.asarray(x0.mean, dtype=float).copy()
    return np.asarray(x0, dtype=float).reshape(-1).copy()
