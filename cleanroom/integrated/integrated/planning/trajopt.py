"""Trajectory optimization: a planning problem transcribed to a mathematical program.

The trajectory-optimization prototype (round 1) on the one compile, with round 2's amendments:

- each transcription written once on ``xp`` (trajopt 3): direct collocation, multiple shooting (the
  middle point, trajopt 2) and single shooting;
- the planner's compiled face kept as a separate object, trimmed (trajopt 1): ``planner.compile()``
  returns ``n_z``, ``params``, ``initial``, ``solve``, ``shift``, ``command``, ``prediction``,
  ``solution``, ``pack``, plus the few attributes today's MPC block reads;
- the planner's parameters (trajopt 7): ``planner.params``, ``solve(params=)``, ``solution.params``
  and ``guess=``; no rebuild machinery: the program reads every number from its tree ``p``;
- the swing-up's default iteration cap raised (defect 1, pick (a)): SLSQP runs at most 500.

The plant's ``f`` is the one compile's (``integrated.core.compile``); the default guess is today's
(``default_initial_trajectory``, borrowed).
"""

from __future__ import annotations

import copy
from dataclasses import dataclass

import numpy as np

from integrated.core.compile import compile_system
from integrated.optimization.program import MathematicalProgram, Optimizer
from minilink.core.backends import array_module
from minilink.core.sets import BoxSet, SingletonSet
from minilink.core.trajectory import Trajectory
from minilink.planning.initial_guess import default_initial_trajectory
from minilink.planning.planner import Planner, open_loop_controller_of, problem_with
from minilink.planning.results import PlanningSolution

TRANSCRIPTIONS = ("direct_collocation", "multiple_shooting", "single_shooting")
#: SLSQP's iteration cap when the caller gives none (defect 1: 100 stops the swing-up short)
DEFAULT_MAXITER = 500
#: The tree's problem leaves, the ones the program reads
PROBLEM_KEYS = ("x0", "t0", "plant", "cost", "discount_rate")

###############################################################################
# Public API
###############################################################################


@dataclass(frozen=True)
class TrajectoryOptimizationRecord:
    """The solve's account: the objective, the verdict, the residuals, the plan vector."""

    J: float
    success: bool
    optimizer_success: bool
    n_iterations: int
    solve_time_s: float | None
    max_equality_violation: float
    min_inequality_margin: float | None
    feasibility_tol: float
    z: np.ndarray
    message: str = ""

    @property
    def feasible(self) -> bool:
        return self.success

    def __str__(self):
        return (f"trajectory optimization: J = {self.J:.4f}, success {self.success}, "
                f"{self.n_iterations} iterations, max |h| = {self.max_equality_violation:.2e}")


class TrajectoryOptimizationPlanner(Planner):
    """
    min  Σ_{k<N} (h/2)(w_k g_k + w_{k+1} g_{k+1}) + w_N h(x_N),   w_k = e^{−ρ(t_k − t0)}
    s.t. x_0 = x0,  dynamics on every interval,  x_N ∈ Xf,  x_k ∈ X,  u_k ∈ U

    on ``N + 1`` knots ``h = T / N`` apart, the input linear between knots. The dynamics rows by
    transcription:

    - ``"direct_collocation"``: ``x_{k+1} − x_k − (h/2)(f_k + f_{k+1}) = 0``, states and inputs in ``z``;
    - ``"multiple_shooting"``: ``x_{k+1} − RK4(x_k, u_k, u_{k+1}) = 0``, states and inputs in ``z``;
    - ``"single_shooting"``: the states rolled out by RK4 from the input knots, inputs alone in ``z``.
    """

    def __init__(self, problem, *, n_steps, transcription="direct_collocation", method="slsqp",
                 backend="numpy", n_iterations=None, feasibility_tol=1e-6, guess=None, options=None,
                 **method_numbers):
        super().__init__(problem)
        if transcription is None:
            transcription = "direct_collocation"
        if transcription not in TRANSCRIPTIONS:
            raise ValueError(f"transcription {transcription!r}: one of {TRANSCRIPTIONS}")
        self.n_steps = int(n_steps)
        self.transcription = transcription
        self.method = method
        self.backend = backend
        self.n_iterations = n_iterations
        self.feasibility_tol = float(feasibility_tol)
        self.guess = guess
        self.options = dict(options or {})
        if method == "slsqp":
            self.options.setdefault("maxiter", DEFAULT_MAXITER)
        self.method_numbers = method_numbers_of(method, method_numbers)

    @property
    def dt(self) -> float:
        """The knot spacing ``h = T / N``."""
        return float(self.problem.horizon) / self.n_steps

    @property
    def params(self) -> dict:
        """The tree the program reads: ``x0``, ``t0``, the plant's, the cost's, the discount; ``"method"``, ``"seed"``."""
        tree = {key: self.problem.params[key] for key in PROBLEM_KEYS}
        return copy.deepcopy({**tree, "method": dict(self.method_numbers), "seed": None})

    def compile(self, backend=None):
        """The planner's pure face, its solve as functions of ``(params, z)``."""
        return TrajectoryFace(self, self.backend if backend is None else backend)

    def solve(self, *, params=None, guess=None, verbose=False, callback=None, live_plot=False):
        """The plan from the guess (``guess=``, else the planner's, else the default) on ``params`` (``None``: the problem's)."""
        if live_plot:
            raise NotImplementedError("live_plot: graphics' program live plot (stage C3), passed as a callback")
        face = self.compile()
        guess = self.guess if guess is None else guess
        z0 = None if guess is None else face.pack(guess, params)
        z, status = face.solve(params, z0=z0, callback=callback)
        solution = face.solution(z, params, status)
        if verbose:
            print(solution.record)

        return self.store_solution(solution)


class TrajectoryFace:
    """
    The planner's pure face, ``pv = planner.compile()``: its solve as functions of ``(P, z)``.

    ``z`` is the knots, row after row (collocation and multiple shooting: the state rows then the
    input rows; single shooting: the input rows), each row ``N + 1`` long, with the plan's origin
    ``t0`` appended. ``P`` is the planner's tree. The program is built once; every number it reads
    comes from ``P``, so a new start, a new weight or a new plant number needs no rebuild.
    """

    def __init__(self, planner, backend):
        problem = planner.problem
        self.planner = planner
        self.problem = problem
        self.backend = backend
        self.transcription = planner.transcription
        self.n = int(problem.sys.n)
        self.m = int(problem.sys.m)
        self.N = planner.n_steps
        self.knot_spacing = planner.dt
        self.offsets = self.knot_spacing * np.arange(self.N + 1)
        self.predicts = self.transcription != "single_shooting"
        self.defaults = planner.params

        # The plant's f, one compile; the program and its optimizer, once
        self.plant = compile_system(problem.sys, backend=backend)
        self.program = self.transcribed()
        self.optimizer = Optimizer(self.program, method=planner.method, options=planner.options,
                                   n_iterations=planner.n_iterations, **planner.method_numbers)
        self.n_z = self.program.n_z + 1

    @property
    def params(self) -> dict:
        return copy.deepcopy(self.defaults)

    def initial(self, params=None):
        """The default guess in ``z`` form at ``P``: today's guess (a cubic for a mechanical plant, else a line), the nominal input."""
        P = self.defaults if params is None else params
        if not self.predicts:
            # Single shooting: the nominal input at every knot, which reads no start
            xp = array_module(P["x0"], P["t0"])
            u = xp.asarray(self.problem.sys.u_nominal, dtype=float)
            rows = xp.repeat(xp.reshape(u, (self.m, 1)), self.N + 1, axis=1)
            return xp.concatenate([xp.reshape(rows, (-1,)), xp.reshape(xp.asarray(P["t0"], dtype=float), (1,))])
        if is_concrete(P["x0"]) and is_concrete(P["t0"]):
            return self.host_initial(P)

        # Under a trace: the guess is affine in its start, z(x̂) = z(x̄) + M (x̂ − x̄)
        xp = array_module(P["x0"], P["t0"])
        z_bar, M, x_bar = self.start_sensitivity()
        x_hat = xp.reshape(xp.asarray(P["x0"], dtype=float), (-1,))
        z = z_bar[:-1] + M @ (x_hat - x_bar)
        return xp.concatenate([z, xp.reshape(xp.asarray(P["t0"], dtype=float), (1,))])

    def solve(self, params=None, z0=None, callback=None):
        """``(z, status)``: ``z* = argmin J(z; P)`` from ``z0`` (``None``: :meth:`initial`), the origin ``P["t0"]`` appended."""
        P = self.defaults if params is None else params
        z0 = self.initial(P) if z0 is None else z0
        xp = array_module(z0, P["t0"])
        result = self.optimizer.solve(params=P, z0=z0[:-1], callback=callback)
        z = xp.concatenate([xp.asarray(result.z, dtype=float), xp.reshape(xp.asarray(P["t0"], dtype=float), (1,))])
        status = {"success": result.success, "n_iterations": result.n_iterations, "J": result.J}

        return z, status

    def shift(self, z, t, x0=None):
        """The plan rebased to start at ``t``: each knot row read at ``t + k h``, the tail held; with ``x0``, the first state knot pinned at it."""
        xp = array_module(z, t)
        rows = self.rows(z)
        knots = z[-1] + self.offsets
        moved = t + self.offsets

        # r_new(t + k h) = r(t0 + k h) read linearly, held past the end
        shifted = xp.stack([xp.interp(moved, knots, row) for row in rows])
        if x0 is not None and self.predicts:
            shifted = pinned(xp, shifted, x0, self.n)
        return xp.concatenate([xp.reshape(shifted, (-1,)), xp.reshape(xp.asarray(t, dtype=float), (1,))])

    def command(self, z, x, t, params=None):
        """``u(t)``: the plan's input knots, linear between them, held past the end (an open-loop plan reads no ``x``)."""
        xp = array_module(z, t)
        knots = z[-1] + self.offsets
        return xp.stack([xp.interp(t, knots, row) for row in self.rows(z)[-self.m:]])

    def prediction(self, z, t, params=None):
        """The planned ``(x(t), u(t))`` on the state knots (collocation and multiple shooting carry them)."""
        require_state_knots(self)
        xp = array_module(z, t)
        knots = z[-1] + self.offsets
        x = xp.stack([xp.interp(t, knots, row) for row in self.rows(z)[: self.n]])
        return x, self.command(z, x, t, params)

    def predict_start(self, x, u, t, delta, params=None):
        """``x̂(t + Δ)``: the plant from ``x`` under the held ``u``, four RK4 steps a quarter of ``Δ`` each."""
        P = self.defaults if params is None else params
        states, _, _ = self.plant.rollout(x, u, n_steps=4, dt=delta / 4.0, t0=t, params=P["plant"])
        return states[-1]

    def planned_trajectory(self, z, params=None) -> Trajectory:
        """The plan's state and input knots as a trajectory."""
        require_state_knots(self)
        rows = np.asarray(z[:-1], dtype=float).reshape(-1, self.N + 1)
        return Trajectory(t=float(z[-1]) + self.offsets, x=rows[: self.n], u=rows[-self.m:])

    def solution(self, z, params=None, status=None) -> PlanningSolution:
        """The host-side solution of ``z`` on ``P``: the plan (rolled out on single shooting), its residuals, the open-loop source."""
        P = self.defaults if params is None else params
        status = {} if status is None else status
        z_dec = np.asarray(z[:-1], dtype=float)
        X, U = self.knots(z_dec, P)
        t = float(z[-1]) + self.offsets
        trajectory = Trajectory(t=t, x=np.asarray(X).T, u=np.asarray(U).T)
        problem = problem_with(self.problem, {k: P[k] for k in PROBLEM_KEYS}, self.defaults) \
            if params is not None else self.problem
        trajectory = trajectory.with_cost(problem.cost, discount_rate=float(P["discount_rate"]),
                                          params=P["cost"], t0=float(P["t0"]))

        # Feasible to tol: max |h(z*)| ≤ tol and min g(z*) ≥ −tol
        h_max, g_min = residuals_of(self.program, z_dec, P)
        tol = self.planner.feasibility_tol
        feasible = bool(h_max <= tol and (g_min is None or g_min >= -tol))
        J = status.get("J")
        record = TrajectoryOptimizationRecord(
            J=float(self.program.J(z_dec, P)) if J is None else float(J),
            success=feasible,
            optimizer_success=bool(status.get("success", True)),
            n_iterations=status.get("n_iterations"),
            solve_time_s=status.get("solve_time_s"),
            max_equality_violation=h_max,
            min_inequality_margin=g_min,
            feasibility_tol=tol,
            z=np.asarray(z),
        )
        controller = open_loop_controller_of(trajectory, self.problem.sys)

        return PlanningSolution(problem=problem, controller=controller, record=record, trajectory=trajectory,
                                dt=self.knot_spacing, params=host_tree(P))

    def pack(self, guess, params=None):
        """A guess in ``z`` form: a ``Trajectory`` or a solution, resampled on the knots."""
        P = self.defaults if params is None else params
        trajectory = getattr(guess, "trajectory", guess)
        t = float(P["t0"]) + self.offsets
        x = np.stack([np.interp(t, trajectory.t, row) for row in np.atleast_2d(trajectory.x)])
        u = np.stack([np.interp(t, trajectory.t, row) for row in np.atleast_2d(trajectory.u)])
        rows = np.vstack([x, u]) if self.predicts else u
        return np.concatenate([rows.reshape(-1), [float(P["t0"])]])

    ###########################################################################
    # Internal machinery: the program
    ###########################################################################

    def transcribed(self):
        """The program of the transcription: ``J``, ``h``, ``g`` of ``(z, P)``, the boxes as bounds."""
        problem = self.problem
        Xf, X = problem.Xf, problem.X
        point_goal = isinstance(Xf, SingletonSet)
        set_goal = Xf is not None and not point_goal
        path_margins = not self.predicts and X is not None and not is_whole_space(X)
        has_equalities = self.predicts or point_goal

        def J(z, P):
            X_k, U_k = self.knots(z, P)
            return self.objective(X_k, U_k, P)

        def h(z, P):
            X_k, U_k = self.knots(z, P)
            return self.equalities(X_k, U_k, P)

        def g(z, P):
            X_k, U_k = self.knots(z, P)
            return self.inequalities(X_k, U_k, set_goal, path_margins)

        lower, upper = self.bounds()
        n_z = (self.N + 1) * (self.n + self.m if self.predicts else self.m)
        return MathematicalProgram(n_z=n_z, J=J, h=h if has_equalities else None,
                                   g=g if (set_goal or path_margins) else None, lower=lower, upper=upper,
                                   params=self.defaults, backend=self.backend)

    def knots(self, z, P):
        """``(X, U)``, ``(N + 1, n)`` and ``(N + 1, m)``: read from ``z``, or rolled out from its inputs (single shooting)."""
        xp = array_module(z)
        rows = xp.reshape(z, (-1, self.N + 1))
        if self.predicts:
            return rows[: self.n].T, rows[self.n:].T
        U = rows.T
        return self.rolled_out(P["x0"], U, P), U

    def rolled_out(self, x0, U, P):
        """The states from ``x0`` under the input knots, one RK4 step per interval, ``u`` linear between knots."""
        xp = array_module(U, x0)
        t = P["t0"] + xp.asarray(self.offsets)
        x0 = xp.reshape(xp.asarray(x0, dtype=float), (-1,))
        if xp is np:
            X = [x0]
            for k in range(self.N):
                X.append(self.rk4(X[-1], U[k], U[k + 1], t[k], P))
            return np.stack(X)

        import jax

        def step(x, k):
            x_next = self.rk4(x, U[k], U[k + 1], t[k], P)
            return x_next, x_next

        _, X = jax.lax.scan(step, x0, xp.arange(self.N))
        return xp.concatenate([x0[None, :], X])

    def rk4(self, x, u0, u1, t, P):
        """``x_{k+1} = x_k + (h/6)(k₁ + 2k₂ + 2k₃ + k₄)``, the input linear from ``u_k`` to ``u_{k+1}``."""
        h = self.knot_spacing
        u_mid = 0.5 * (u0 + u1)
        f = self.plant.f
        k1 = f(x, u0, t, P["plant"])
        k2 = f(x + 0.5 * h * k1, u_mid, t + 0.5 * h, P["plant"])
        k3 = f(x + 0.5 * h * k2, u_mid, t + 0.5 * h, P["plant"])
        k4 = f(x + h * k3, u1, t + h, P["plant"])
        return x + h / 6.0 * (k1 + 2.0 * k2 + 2.0 * k3 + k4)

    def objective(self, X, U, P):
        xp = array_module(X, U)
        cost = self.problem.cost
        h = self.knot_spacing
        t = P["t0"] + xp.asarray(self.offsets)
        w = xp.exp(-P["discount_rate"] * (t - P["t0"]))
        g = per_knot(lambda x, u, t_k: cost.g(x, u, t_k, params=P["cost"]), X, U, t)

        # Σ_{k<N} (h/2)(w_k g_k + w_{k+1} g_{k+1}) + w_N h(x_N)
        running = 0.5 * h * xp.sum(w[:-1] * g[:-1] + w[1:] * g[1:])
        terminal = w[-1] * cost.h(X[-1], t[-1], params=P["cost"])
        return running + terminal

    def equalities(self, X, U, P):
        xp = array_module(X, U)
        h = self.knot_spacing
        t = P["t0"] + xp.asarray(self.offsets)
        rows = []
        if self.transcription == "direct_collocation":
            f = per_knot(lambda x, u, t_k: self.plant.f(x, u, t_k, P["plant"]), X, U, t)
            # x_{k+1} − x_k − (h/2)(f_k + f_{k+1}) = 0, one row of defects per state
            rows.append(xp.reshape((X[1:] - X[:-1] - 0.5 * h * (f[:-1] + f[1:])).T, (-1,)))
        elif self.transcription == "multiple_shooting":
            # x_{k+1} − RK4(x_k, u_k, u_{k+1}) = 0
            stepped = per_interval(lambda x, u0, u1, t_k: self.rk4(x, u0, u1, t_k, P), X[:-1], U[:-1], U[1:], t[:-1])
            rows.append(xp.reshape((X[1:] - stepped).T, (-1,)))
        if self.predicts:
            # x_0 = x0
            rows.append(X[0] - xp.reshape(xp.asarray(P["x0"], dtype=float), (-1,)))
        if isinstance(self.problem.Xf, SingletonSet):
            # x_N = x_f
            rows.append(X[-1] - xp.asarray(self.problem.Xf.point, dtype=float))
        return xp.concatenate(rows)

    def inequalities(self, X, U, set_goal, path_margins):
        xp = array_module(X, U)
        rows = []
        if set_goal:
            rows.append(xp.reshape(self.problem.Xf.margin(X[-1]), (-1,)))
        if path_margins:
            rows.append(xp.reshape(per_knot(lambda x, u, t: self.problem.X.margin(x), X, U,
                                            xp.zeros(X.shape[0])), (-1,)))
        return xp.concatenate(rows)

    def bounds(self):
        """The boxes of ``U`` (every knot) and, where the states are in ``z``, of ``X``."""
        problem = self.problem
        u_lower, u_upper = box_of(problem.U, self.m)
        lower_rows = [np.repeat(u_lower, self.N + 1)]
        upper_rows = [np.repeat(u_upper, self.N + 1)]
        if self.predicts:
            x_lower, x_upper = box_of(problem.X if isinstance(problem.X, BoxSet) else None, self.n)
            lower_rows.insert(0, np.repeat(x_lower, self.N + 1))
            upper_rows.insert(0, np.repeat(x_upper, self.N + 1))
        return np.concatenate(lower_rows), np.concatenate(upper_rows)

    def rows(self, z):
        return z[:-1].reshape(-1, self.N + 1)

    def host_initial(self, P):
        problem = self.problem if P is self.defaults else problem_with(
            self.problem, {k: P[k] for k in PROBLEM_KEYS}, self.defaults)
        guess = default_initial_trajectory(problem, float(P["t0"]) + self.offsets)
        rows = np.vstack([guess.x, guess.u]) if self.predicts else np.asarray(guess.u)
        return np.concatenate([rows.reshape(-1), [float(P["t0"])]])

    def start_sensitivity(self):
        """``(z(x̄), M, x̄)``: the default guess at the compiled start and its derivative in the start (exact: the guess is affine in it)."""
        if not hasattr(self, "_sensitivity"):
            x_bar = np.asarray(self.defaults["x0"], dtype=float).reshape(-1)
            z_bar = self.host_initial(self.defaults)
            columns = []
            for i in range(x_bar.size):
                x_i = x_bar.copy()
                x_i[i] += 1.0
                columns.append(self.host_initial({**self.defaults, "x0": x_i})[:-1] - z_bar[:-1])
            self._sensitivity = (z_bar, np.stack(columns, axis=1), x_bar)
        return self._sensitivity


###############################################################################
# Internal machinery
###############################################################################


def method_numbers_of(method, numbers):
    """A native method's numbers (``learning_rate``, ``b1``, ``b2``, ``eps``), at their defaults; none for a host method."""
    if method == "adam":
        return {"b1": 0.9, "b2": 0.999, "eps": 1e-8, "learning_rate": 1e-2, **numbers}
    if method == "gd":
        return {"learning_rate": 1e-2, **numbers}
    if numbers:
        raise TypeError(f"method {method!r} takes no numbers {sorted(numbers)}: an external solver's go in options=")
    return {}


def per_knot(fn, X, U, t):
    """``fn(x_k, u_k, t_k)`` at every knot, stacked (a ``vmap`` on JAX, a loop on NumPy)."""
    xp = array_module(X, U)
    if xp is np:
        return np.stack([np.asarray(fn(x, u, t_k)) for x, u, t_k in zip(X, U, t)])
    import jax

    return jax.vmap(fn)(X, U, t)


def per_interval(fn, X, U0, U1, t):
    """``fn(x_k, u_k, u_{k+1}, t_k)`` on every interval, stacked."""
    xp = array_module(X, U0)
    if xp is np:
        return np.stack([fn(x, u0, u1, t_k) for x, u0, u1, t_k in zip(X, U0, U1, t)])
    import jax

    return jax.vmap(fn)(X, U0, U1, t)


def box_of(set_, dim):
    if set_ is None:
        return np.full(dim, -np.inf), np.full(dim, np.inf)
    box = set_.bounding_box()
    return np.asarray(box.lower, dtype=float), np.asarray(box.upper, dtype=float)


def is_whole_space(set_):
    box = set_.bounding_box()
    return bool(np.all(np.isinf(box.lower)) and np.all(np.isinf(box.upper)))


def pinned(xp, rows, x0, n):
    """The state rows with their first knot at ``x0``."""
    x0 = xp.reshape(xp.asarray(x0, dtype=float), (n,))
    if xp is np:
        rows = rows.copy()
        rows[:n, 0] = x0
        return rows
    return rows.at[:n, 0].set(x0)


def residuals_of(program, z, P):
    h_max = 0.0 if program.h is None else float(np.max(np.abs(np.asarray(program.h(z, P)))))
    g_min = None if program.g is None else float(np.min(np.asarray(program.g(z, P))))
    return h_max, g_min


def require_state_knots(face):
    if not face.predicts:
        raise NotImplementedError("single shooting carries no state knots: roll the plan out (solution().trajectory)")


def is_concrete(value) -> bool:
    try:
        np.asarray(value, dtype=float)
    except Exception:  # noqa: BLE001 - a tracer has no value
        return False
    return True


def host_tree(tree):
    if isinstance(tree, dict):
        return {key: host_tree(value) for key, value in tree.items()}
    return None if tree is None else np.asarray(tree)
