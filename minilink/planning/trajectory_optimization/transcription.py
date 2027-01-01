"""Transcriptions: a planning problem as a finite-dimensional program, and back."""

from abc import ABC, abstractmethod

import numpy as np

from minilink.core.backends import (
    BACKEND_JAX,
    BACKEND_NUMPY,
    array_module,
    ensure_jax_x64,
    normalize_backend,
)
from minilink.core.costs import per_sample
from minilink.core.sets import SingletonSet
from minilink.core.trajectory import Trajectory
from minilink.optimization.mathematical_program import (
    MathematicalProgram,
    OptimizationResult,
)
from minilink.planning.problems import (
    PlanningProblem,
    at_design_point,
    require_cost,
    require_finite_horizon,
)

###############################################################################
# Public API
###############################################################################


class Transcription(ABC):
    """
    Base class for finite-dimensional trajectory transcriptions.

    A transcription maps a continuous planning problem to a finite-dimensional
    mathematical program, then reconstructs a trajectory from the optimizer
    output.
    """

    @abstractmethod
    def transcribe(
        self,
        problem: PlanningProblem,
        *,
        backend: str = BACKEND_NUMPY,
        dynamics=None,
    ) -> MathematicalProgram:
        """Convert ``problem`` into a finite-dimensional mathematical program; ``dynamics`` the compiled plant ``f(x, u, t, plant)`` when the caller holds one."""
        ...

    @abstractmethod
    def pack_initial_guess(
        self,
        problem: PlanningProblem,
        guess: np.ndarray | Trajectory | None,
    ) -> np.ndarray:
        """Pack a trajectory or array guess into the transcription decision vector."""
        ...

    @abstractmethod
    def reconstruct_result(
        self,
        result: OptimizationResult,
        *,
        problem: PlanningProblem,
        backend: str = BACKEND_NUMPY,
        dynamics=None,
    ) -> Trajectory:
        """Convert an optimizer result back into a trajectory; ``dynamics`` the plant's ``f(x, u, t, plant)`` when the caller holds one."""
        ...

    @abstractmethod
    def initial_guess_time_grid(self, problem: PlanningProblem) -> np.ndarray:
        """Return the time grid used by generic trajectory guesses."""
        ...


class FixedGridTranscription(Transcription):
    """A transcription on a uniform grid: ``n_steps`` intervals ``N`` on ``problem.horizon``, ``N + 1`` knots."""

    def __init__(self, *, n_steps: int):
        require_interval_count(n_steps)
        self.n_steps = int(n_steps)

    @property
    def n_knots(self) -> int:
        """The knot count, ``N + 1``: the knots ``t_0 … t_N`` bound the ``N`` intervals."""
        return self.n_steps + 1

    def t(self, problem: PlanningProblem) -> np.ndarray:
        """The time grid on the horizon ``[t0, t0 + tf]``: ``t0`` plus ``linspace(0, tf, N + 1)``."""
        t = problem.t0 + fixed_grid_t(require_finite_horizon(problem), self.n_steps)

        return t

    def offsets(self, problem: PlanningProblem) -> np.ndarray:
        """The knots' offsets from the horizon's start, ``linspace(0, tf, N + 1)``: ``t_k = t0 + offset_k``."""
        return fixed_grid_t(require_finite_horizon(problem), self.n_steps)

    def dt(self, problem: PlanningProblem) -> float:
        """The step ``tf / N`` from the finite ``problem.horizon`` and the ``N`` intervals."""
        return fixed_grid_dt(require_finite_horizon(problem), self.n_steps)


# Shared transcription math: the trapezoidal quadrature of the running cost
# every fixed-grid transcription needs


def trajectory_cost(cost, x, u, t, dt, params):
    """Sampled Bolza objective on a uniform grid, discounted from the horizon's start.

    ``x`` and ``u`` are knot matrices with shape ``(dim, N)`` and ``params`` the
    program's tree; the running cost is integrated with the trapezoid rule.
    """
    # J = Σ dt/2 (w_k g_k + w_{k+1} g_{k+1}) + w_N h(x_N, t_N)
    g = discounted_running_cost(cost, x, u, t, params)
    J = trapezoid_integral(g, dt) + discounted_terminal_cost(cost, x, t, params)

    return J


def discounted_running_cost(cost, x, u, t, params):
    """``w_k g(x_k, u_k, t_k)`` at each sample, the discount ``w_k = e^{−ρ(t_k − t0)}``."""
    xp = array_module(x, t)
    w = xp.exp(-params["discount_rate"] * (t - params["t0"]))

    return w * per_sample(cost.g, x.T, u.T, t, params["cost"])


def discounted_terminal_cost(cost, x, t, params):
    """``w_N h(x_N, t_N)`` at the last knot, the discount ``w_N = e^{−ρ(t_N − t0)}``."""
    xp = array_module(x, t)
    w_N = xp.exp(-params["discount_rate"] * (t[-1] - params["t0"]))

    return w_N * cost.h(x[:, -1], t[-1], params=params["cost"])


def trapezoid_integral(values, dt):
    """Trapezoid rule on a uniform grid."""
    xp = array_module(values)

    # ∫ v dt ≈ Σ dt/2 (v_k + v_{k+1})
    integral = xp.sum(0.5 * dt * (values[:-1] + values[1:]))

    return integral


def constraints_of(problem, roles, knots, *, pin_start):
    """
    The boundary and path constraints as functions of ``(z, params)``: ``(equalities, inequalities)``.

    ``knots(z, params) -> (t, x, u)`` reads the times, the states and the inputs of the
    knots (the decision vector's, or the states rolled out from it). With ``pin_start``
    the start's singleton ``X0`` is ``x_0 − x0 = 0`` on the program's ``x0``; the
    terminal set is ``x_N − point = 0`` for a singleton, else its margins; then the
    margins of each set in ``roles`` (``X0``, ``X`` and ``U``, the sets not lowered to
    the decision bounds). Each set reads its numbers from ``params`` by role.
    """
    equalities = []
    inequalities = []

    # x_0 − x0 = 0: the start is the program's parameter
    if pin_start and isinstance(problem.X0, SingletonSet):

        def initial_residual(z, params):
            _, x, _ = knots(z, params)
            residual = x[:, 0] - params["x0"]
            return residual.reshape(-1)

        equalities.append(initial_residual)
    if "X0" in roles:
        inequalities.append(knot_margin(problem.X0, "X0", 0, knots))

    # The terminal set: x_N on its point, or inside it
    Xf = problem.Xf
    if isinstance(Xf, SingletonSet):

        def terminal_residual(z, params):
            _, x, _ = knots(z, params)
            return Xf.residual(x[:, -1], params["Xf"])

        equalities.append(terminal_residual)
    elif Xf is not None:
        inequalities.append(knot_margin(Xf, "Xf", -1, knots))

    # The path: a set not lowered to the bounds contributes its margins
    if "X" in roles:
        inequalities.append(state_margins(problem.X, knots))
    if "U" in roles:
        inequalities.append(input_margins(problem.U, knots))

    return equalities, inequalities


def knots_read(problem, roles, n_steps, *, pin_start):
    """The first and last knot each row of :func:`constraints_of` reads, in its order: ``(equalities, inequalities)``, an array ``(n_rows, 2)`` a constraint."""
    x0 = np.asarray(problem.x0, dtype=float)
    u0 = np.zeros(problem.sys.m)
    t0 = problem.t0
    Xf = problem.Xf
    path = np.arange(n_steps + 1)

    def rows_on(knots, value):
        """A constraint of the size of ``value`` on each knot."""
        rows = np.repeat(knots, np.size(value))
        return np.column_stack([rows, rows])

    equalities = []
    inequalities = []
    if pin_start and isinstance(problem.X0, SingletonSet):
        equalities.append(rows_on(0, x0))
    if "X0" in roles:
        inequalities.append(rows_on(0, problem.X0.margin(x0, t=t0)))

    if isinstance(Xf, SingletonSet):
        equalities.append(rows_on(n_steps, Xf.residual(x0)))
    elif Xf is not None:
        inequalities.append(rows_on(n_steps, Xf.margin(x0, t=t0)))

    if "X" in roles:
        inequalities.append(rows_on(path, problem.X.margin(x0, t=t0)))
    if "U" in roles:
        inequalities.append(rows_on(path, problem.U.margin(u0, x=x0, t=t0)))

    return equalities, inequalities


def knot_margin(set_, role, index, knots):
    """``margin(x_i, t_i) ≥ 0`` at one knot, the set's numbers from ``params[role]``."""

    def margin(z, params):
        t, x, _ = knots(z, params)
        return set_.margin(x[:, index], t=t[index], params=params[role])

    return margin


def state_margins(X, knots):
    """``X.margin(x_k, t_k) ≥ 0`` at every knot, ``X``'s numbers from ``params["X"]``."""

    def margin(x_k, t_k, params_X):
        return native_concatenate([X.margin(x_k, t=t_k, params=params_X)], x_k)

    def margins(z, params):
        t, x, _ = knots(z, params)
        c = knot_map(margin, (x, t), params["X"])
        return c.T.reshape(-1)

    return margins


def input_margins(U, knots):
    """``U.margin(u_k, x_k, t_k) ≥ 0`` at every knot, ``U``'s numbers from ``params["U"]``."""

    def margin(u_k, x_k, t_k, params_U):
        return native_concatenate([U.margin(u_k, x=x_k, t=t_k, params=params_U)], u_k)

    def margins(z, params):
        t, x, u = knots(z, params)
        c = knot_map(margin, (u, x, t), params["U"])
        return c.T.reshape(-1)

    return margins


###############################################################################
# Internal machinery
###############################################################################


def program_backend_for_compile(backend: str) -> str:
    """Return the mathematical-program evaluator backend for a transcription."""
    key = normalize_backend(backend, allow_direct=True)
    return BACKEND_JAX if key == BACKEND_JAX else BACKEND_NUMPY


def program_array_module(backend: str):
    """The array module a transcription's program is built on: ``jax.numpy`` (its float64 policy applied) for ``"jax"``, NumPy for ``"numpy"`` and ``"direct"``."""
    if normalize_backend(backend, allow_direct=True) == BACKEND_JAX:
        return ensure_jax_x64().numpy

    return np


def knot_map(function, columns, shared):
    """
    ``function(c_k…, shared)`` at every knot ``k``, its values the columns of one matrix.

    A matrix of ``columns`` is read column by column, a vector entry by
    entry; ``shared`` (the plant's numbers) goes whole to every call. NumPy
    loops over the knots; JAX maps them with ``vmap``.
    """
    # NumPy: one call per knot
    if array_module(*columns) is np:
        n_knots = columns[0].shape[-1]
        values = [
            function(
                *(c[:, k] if c.ndim == 2 else float(c[k]) for c in columns), shared
            )
            for k in range(n_knots)
        ]
        stacked = np.column_stack(values)
        return stacked

    # JAX: one call mapped over the knots
    jax = ensure_jax_x64()
    in_axes = tuple(1 if c.ndim == 2 else 0 for c in columns) + (None,)
    stacked = jax.vmap(function, in_axes=in_axes, out_axes=1)(*columns, shared)

    return stacked


def scan(body, carry, inputs):
    """
    The outputs of ``carry, y_k = body(carry, inputs_k)`` over the rows of ``inputs``, stacked along the first axis.

    ``inputs`` is a tuple of arrays read row by row. JAX runs ``lax.scan``;
    NumPy loops over the rows.
    """
    # NumPy: one call per row
    if array_module(carry, *inputs) is np:
        outputs = []
        for k in range(inputs[0].shape[0]):
            carry, y_k = body(carry, tuple(a[k] for a in inputs))
            outputs.append(y_k)
        stacked = np.stack(outputs)
        return stacked

    # JAX: the loop traced once
    jax = ensure_jax_x64()
    _, stacked = jax.lax.scan(body, carry, inputs)

    return stacked


def plant_function(problem: PlanningProblem, backend: str):
    """
    The plant's ``f(x, u, t, plant)``, as a program and its read-back call it.

    ``"numpy"`` compiles the plant; ``"jax"`` reads the system's own ``f``,
    traced inside the compiled program; ``"direct"`` calls ``system.f`` without
    compiling (escape hatch for systems that cannot be compiled). ``plant`` is
    the plant's parameters, ``None`` for its own numbers.
    """
    key = normalize_backend(backend, allow_direct=True)

    # The plant compiled now, on NumPy; the system's own f otherwise
    if key == BACKEND_NUMPY:
        f = problem.sys.compile(backend=key).f
    else:
        f = problem.sys.f

    return f


def program_tree(problem, roles) -> dict:
    """A program's tree: ``x0``, ``t0``, the plant's (a random plant's at its mean), the cost's, the discount rate, and each set in ``roles`` with its numbers."""
    tree = {
        "x0": np.asarray(problem.x0, dtype=float),
        "t0": float(problem.t0),
        "plant": problem.sys.params,
        "cost": require_cost(problem).params,
        "discount_rate": float(problem.discount_rate),
    }
    for role in roles:
        tree[role] = getattr(problem, role).params

    return at_design_point(tree, problem)


def native_concatenate(values, like):
    """Concatenate vector pieces with the array module used by ``like``.

    A scalar piece (a set margin written as a Python float) counts as one entry.
    """
    xp = array_module(like)

    # Each piece flattened, a scalar as one entry
    pieces = []
    for value in values:
        pieces.append(xp.reshape(xp.asarray(value), (-1,)))

    # No piece: the empty vector
    if not pieces:
        empty = xp.array([])
        return empty

    stacked = xp.concatenate(pieces)

    return stacked


def stack_parametric(constraints):
    """One native constraint vector of ``(z, params)`` from a list of vector functions, ``None`` for none."""
    if not constraints:
        return None

    def stacked(z, params):
        values = native_concatenate(
            (constraint(z, params) for constraint in constraints), z
        )
        return values

    return stacked


def require_fixed_duration(problem, method):
    """Refuse a problem whose final time is free, where ``method`` takes a fixed one."""
    if problem.horizon_set is not None:
        raise NotImplementedError(
            f"{method} plans on a fixed horizon, and this problem's final time is "
            "free: pass problem.replace(horizon_set=None)"
        )


def require_interval_count(n_steps):
    """Refuse a fixed grid of fewer than one interval (two knots)."""
    if n_steps < 1:
        raise ValueError("n_steps must be at least 1")


def fixed_grid_t(tf: float, n_steps: int) -> np.ndarray:
    """Uniform time knots on ``N`` intervals: ``linspace(0, tf, N + 1)``."""
    tf = float(tf)
    require_fixed_grid_horizon(tf)

    t = np.linspace(0.0, tf, int(n_steps) + 1)

    return t


def fixed_grid_dt(tf: float, n_steps: int) -> float:
    """Uniform step on ``N`` intervals: ``tf / N``."""
    tf = float(tf)
    require_fixed_grid_horizon(tf)

    dt = tf / int(n_steps)

    return dt


def require_fixed_grid_horizon(tf):
    """Refuse a fixed-grid horizon that is not positive and finite."""
    if not np.isfinite(tf) or tf <= 0.0:
        raise ValueError("fixed-grid horizon must be positive and finite")
