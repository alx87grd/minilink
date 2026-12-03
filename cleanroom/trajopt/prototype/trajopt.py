"""Trajectory optimization: a planning problem transcribed to a mathematical program."""

from __future__ import annotations

import time
from dataclasses import dataclass

import numpy as np

from minilink.blocks.sources import TrajectorySource
from minilink.core.backends import array_module
from minilink.core.sets import BallSet, BoxSet, SingletonSet
from minilink.core.trajectory import Trajectory

from program import MathematicalProgram, Optimizer
from solution import Planner, PlanningSolution

FEASIBILITY_TOL = 1e-6


@dataclass(frozen=True)
class TrajectoryOptimizationRecord:
    """The solve's account: the objective, the verdict, the residuals, the plan vector."""

    J: float
    success: bool
    optimizer_success: bool
    n_iterations: int
    solve_time_s: float | None
    max_equality_violation: float
    min_inequality_margin: float
    z: np.ndarray

    def __str__(self):
        return (
            f"trajectory optimization: J = {self.J:.4f}, success {self.success}, "
            f"{self.n_iterations} iterations, max |h| = {self.max_equality_violation:.2e}"
        )


class TrajectoryOptimizationPlanner(Planner):
    """
    min  Σ_{k<N} (h/2)(w_k g_k + w_{k+1} g_{k+1}) + e^{−ρT} h(x_N)
    s.t. x_{k+1} − x_k − (h/2)(f_k + f_{k+1}) = 0,  x_0 = x0,  x_N ∈ Xf,  x_k ∈ X,  u_k ∈ U

    on ``N + 1`` knots ``h = T / N`` apart (``"direct_collocation"``, the
    trapezoid, the input linear between knots), or with the states rolled out
    from the input knots (``"single_shooting"``).

    The pure face, read by a receding-horizon loop: ``initial(p)``,
    ``solve_z(p, z0)``, ``command(z, t)``, ``shift(z, t)``, ``solution(z, p, status)``;
    ``p`` the problem's tree (``"x0"``, ``"t0"``, ``"plant"``, ``"cost"``) and ``z``
    the knots with the plan's start time appended.
    """

    def __init__(
        self,
        problem,
        *,
        n_steps,
        transcription="direct_collocation",
        method="slsqp",
        backend="numpy",
        options=None,
        n_iterations=None,
        **method_numbers,
    ):
        super().__init__(problem)
        self.n_steps = n_steps
        self.transcription = transcription
        self.backend = backend
        self.knot_spacing = problem.horizon / n_steps
        self.plant = problem.sys.compile(backend=backend)
        self.program = self.lowered()
        self.optimizer = Optimizer(self.program, method=method, options=options, n_iterations=n_iterations, **method_numbers)

    @property
    def params(self):
        return self.problem.params

    def solve(self, *, params=None, z0=None, verbose=False):
        params = self.params if params is None else params
        z0 = self.initial(params) if z0 is None else z0

        z, status = self.solve_z(params, z0)
        solution = self.solution(z, params, status)
        self.last_solution = solution
        if verbose:
            print(solution.record)

        return solution

    # The pure face

    def initial(self, params=None):
        """The default guess: the states on the line from the start to the goal, the inputs at zero (in the box)."""
        params = self.params if params is None else params
        n, m, N = self.problem.sys.n, self.problem.sys.m, self.n_steps

        x0 = np.asarray(params["x0"], dtype=float)
        x_goal = goal_of(self.problem.Xf, x0)
        s = np.linspace(0.0, 1.0, N + 1)[:, None]
        X = x0 + s * (x_goal - x0)
        U = np.clip(np.zeros((N + 1, m)), *input_box_of(self.problem, m))
        knots = np.concatenate([X.ravel(), U.ravel()]) if self.transcription == "direct_collocation" else U.ravel()
        z = np.concatenate([knots, [params["t0"]]])

        return z

    def solve_z(self, params, z0):
        """``(z, status)``: the solve as a function of the tree and the guess."""
        start = time.perf_counter()
        result = self.optimizer.solve(params=params, z0=np.asarray(z0)[:-1])
        z = np.concatenate([np.asarray(result.z), [params["t0"]]])

        h_max, g_min = residuals_of(self.program, result.z, params)
        status = {
            "success": bool(h_max <= FEASIBILITY_TOL and g_min >= -FEASIBILITY_TOL),
            "optimizer_success": result.success,
            "n_iterations": result.n_iterations,
            "J": float(result.J),
            "max_equality_violation": h_max,
            "min_inequality_margin": g_min,
            "solve_time_s": time.perf_counter() - start,
        }

        return z, status

    def command(self, z, t):
        """``u(t)``: the plan's input, linear between knots, held past the last."""
        X, U, t0 = self.knots_of(z)
        tk = t0 + self.knot_spacing * np.arange(self.n_steps + 1)
        u = np.array([np.interp(t, tk, U[:, j]) for j in range(U.shape[1])])
        return u

    def shift(self, z, t):
        """The plan rebased to start at ``t``: the knots read at ``t + k h``, the tail held."""
        X, U, t0 = self.knots_of(z)
        tk = t0 + self.knot_spacing * np.arange(self.n_steps + 1)
        t_new = t + self.knot_spacing * np.arange(self.n_steps + 1)
        U_new = np.stack([np.interp(t_new, tk, U[:, j]) for j in range(U.shape[1])], axis=1)
        knots = [U_new.ravel()]
        if X is not None:
            X_new = np.stack([np.interp(t_new, tk, X[:, i]) for i in range(X.shape[1])], axis=1)
            knots = [X_new.ravel(), U_new.ravel()]
        return np.concatenate([*knots, [t]])

    def solution(self, z, params, status):
        X, U, t0 = self.knots_of(z)
        if X is None:
            X = self.rolled_out(np.asarray(z[:-1]), params)
        t = t0 + self.knot_spacing * np.arange(self.n_steps + 1)
        trajectory = Trajectory(t=t, x=np.asarray(X).T, u=np.asarray(U).T)
        controller = TrajectorySource(t, np.asarray(U).T, hold="linear")
        record = TrajectoryOptimizationRecord(
            J=status["J"],
            success=status["success"],
            optimizer_success=status["optimizer_success"],
            n_iterations=status["n_iterations"],
            solve_time_s=status["solve_time_s"],
            max_equality_violation=status["max_equality_violation"],
            min_inequality_margin=status["min_inequality_margin"],
            z=np.asarray(z),
        )
        return PlanningSolution(self.problem, controller, trajectory=trajectory, record=record)

    ###########################################################################
    # Internal machinery
    ###########################################################################

    def knots_of(self, z):
        n, m, N = self.problem.sys.n, self.problem.sys.m, self.n_steps
        z = np.asarray(z)
        if self.transcription == "direct_collocation":
            X = z[: (N + 1) * n].reshape(N + 1, n)
            U = z[(N + 1) * n : -1].reshape(N + 1, m)
            return X, U, float(z[-1])
        return None, z[:-1].reshape(N + 1, m), float(z[-1])

    def lowered(self):
        """The program of the transcription: ``J``, ``h``, ``g`` of ``(z, p)``, the boxes as bounds."""
        problem = self.problem
        n, m, N = problem.sys.n, problem.sys.m, self.n_steps
        collocation = self.transcription == "direct_collocation"
        n_z = (N + 1) * (n + m) if collocation else (N + 1) * m

        unpack = self.collocation_knots if collocation else self.shooting_knots
        has_inequalities = (problem.Xf is not None and not isinstance(problem.Xf, SingletonSet)) or (
            not collocation and problem.X is not None
        )

        def J(z, p):
            X, U = unpack(z, p)
            return self.objective(X, U, p)

        def h(z, p):
            X, U = unpack(z, p)
            return self.equalities(X, U, p, collocation)

        def g(z, p):
            X, U = unpack(z, p)
            return self.inequalities(X, U, p, collocation)

        lower, upper = self.bounds(collocation)
        program = MathematicalProgram(
            n_z=n_z,
            J=J,
            h=h if (collocation or isinstance(problem.Xf, SingletonSet)) else None,
            g=g if has_inequalities else None,
            lower=lower,
            upper=upper,
            params=problem.params,
            backend=self.backend,
        )
        return program

    def collocation_knots(self, z, p):
        n, m, N = self.problem.sys.n, self.problem.sys.m, self.n_steps
        X = z[: (N + 1) * n].reshape(N + 1, n)
        U = z[(N + 1) * n :].reshape(N + 1, m)
        return X, U

    def shooting_knots(self, z, p):
        U = z.reshape(self.n_steps + 1, self.problem.sys.m)
        X = self.plant.rollout(p["x0"], U, p["t0"], self.knot_spacing, p["plant"], hold="linear")
        return X, U

    def rolled_out(self, z, p):
        X, _ = self.shooting_knots(z, p)
        return X

    def objective(self, X, U, p):
        xp = array_module(X, U)

        cost = self.problem.cost
        rho = self.problem.discount_rate
        h = self.knot_spacing
        t0 = p["t0"]

        t = t0 + h * xp.arange(self.n_steps + 1)
        g = per_knot(lambda x, u, t_k: cost.g(x, u, t_k, params=p["cost"]), X, U, t)
        w = xp.exp(-rho * (t - t0))

        # Σ_{k<N} (h/2)(w_k g_k + w_{k+1} g_{k+1}) + e^{−ρT} h(x_N)
        running = 0.5 * h * xp.sum(w[:-1] * g[:-1] + w[1:] * g[1:])
        terminal = w[-1] * cost.h(X[-1], t[-1], params=p["cost"])
        J = running + terminal

        return J

    def equalities(self, X, U, p, collocation):
        xp = array_module(X, U)

        h = self.knot_spacing
        t = p["t0"] + h * xp.arange(self.n_steps + 1)
        Xf = self.problem.Xf
        rows = []

        if collocation:
            f = per_knot(lambda x, u, t_k: self.plant.f(x, u, t_k, p["plant"]), X, U, t)

            # x_{k+1} − x_k − (h/2)(f_k + f_{k+1}) = 0
            defects = X[1:] - X[:-1] - 0.5 * h * (f[:-1] + f[1:])

            # x_0 = x0
            start = X[0] - p["x0"]
            rows += [start, defects.reshape(-1)]
        if isinstance(Xf, SingletonSet):
            # x_N = x_f
            rows.append(X[-1] - Xf.point)

        return xp.concatenate(rows)

    def inequalities(self, X, U, p, collocation):
        xp = array_module(X, U)
        problem = self.problem
        rows = []

        if problem.Xf is not None and not isinstance(problem.Xf, SingletonSet):
            rows.append(problem.Xf.margin(X[-1]))
        if not collocation and problem.X is not None:
            rows.append(per_knot(lambda x, u, t: problem.X.margin(x), X, U, xp.zeros(X.shape[0])).reshape(-1))

        return xp.concatenate(rows)

    def bounds(self, collocation):
        problem = self.problem
        n, m, N = problem.sys.n, problem.sys.m, self.n_steps
        u_lower, u_upper = input_box_of(problem, m)
        U_lower, U_upper = np.tile(u_lower, N + 1), np.tile(u_upper, N + 1)
        if not collocation:
            return U_lower, U_upper
        x_lower = np.full(n, -np.inf) if not isinstance(problem.X, BoxSet) else problem.X.lower
        x_upper = np.full(n, np.inf) if not isinstance(problem.X, BoxSet) else problem.X.upper
        lower = np.concatenate([np.tile(x_lower, N + 1), U_lower])
        upper = np.concatenate([np.tile(x_upper, N + 1), U_upper])
        return lower, upper


###############################################################################
# Internal machinery
###############################################################################


def per_knot(fn, X, U, t):
    """``fn(x_k, u_k, t_k)`` at every knot, stacked (a vmap on JAX, a loop on NumPy)."""
    xp = array_module(X, U)
    if xp is np:
        return np.stack([np.asarray(fn(x, u, t_k)) for x, u, t_k in zip(X, U, t)])
    import jax

    return jax.vmap(fn)(X, U, t)


def input_box_of(problem, m):
    if problem.U is None:
        return np.full(m, -np.inf), np.full(m, np.inf)
    box = problem.U.bounding_box()
    return np.asarray(box.lower, dtype=float), np.asarray(box.upper, dtype=float)


def goal_of(Xf, x0):
    if isinstance(Xf, SingletonSet):
        return np.asarray(Xf.point, dtype=float)
    if isinstance(Xf, BallSet):
        return np.asarray(Xf.center, dtype=float)
    return x0


def residuals_of(program, z, params):
    h_max = 0.0 if program.h is None else float(np.max(np.abs(np.asarray(program.h(np.asarray(z), params)))))
    g_min = np.inf if program.g is None else float(np.min(np.asarray(program.g(np.asarray(z), params))))
    return h_max, g_min
