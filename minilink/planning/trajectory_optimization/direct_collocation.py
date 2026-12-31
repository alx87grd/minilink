"""Direct collocation: a trajectory transcribed as knots joined by trapezoidal defects."""

import numpy as np

from minilink.core.backends import BACKEND_NUMPY
from minilink.core.sets import BoxInputSet, BoxSet, SingletonSet
from minilink.core.trajectory import Trajectory
from minilink.optimization.mathematical_program import (
    MathematicalProgram,
    OptimizationResult,
)
from minilink.planning.problems import (
    PlanningProblem,
    nominal_plant_params,
    require_cost,
)
from minilink.planning.trajectory_optimization.transcription import (
    FixedGridTranscription,
    constraints_of,
    knot_map,
    knots_read,
    plant_function,
    program_array_module,
    program_backend_for_compile,
    program_tree,
    stack_parametric,
    trajectory_cost,
)

###############################################################################
# Public API
###############################################################################


class DirectCollocationTranscription(FixedGridTranscription):
    """
    Trapezoidal direct-collocation transcription on a uniform grid.

    The decision vector packs every sampled state followed by every sampled
    input, both in ``(dim, N)`` row-major order:

    ``z = [x[0, :], ..., x[n-1, :], u[0, :], ..., u[m-1, :]]``.

    On a problem with ``horizon_set``, the duration ``T`` of the trajectory is an
    unknown too and the knots are ``t_k = t0 + k T / N``. It is the last row of ``z``,
    a copy ``T_k`` at each knot with ``T_{k+1} = T_k``, so every constraint still reads
    two neighbouring knots.
    """

    # The transcription's name in a program's metadata
    name = "direct_collocation"

    def transcribe(
        self,
        problem: PlanningProblem,
        *,
        backend: str = BACKEND_NUMPY,
        dynamics=None,
    ) -> MathematicalProgram:
        """
        Build the collocation program on the problem's tree, ``J(z, params)``, ``h(z, params)``, ``g(z, params)``.

        The tree is :meth:`program_params`: the start, its time, the plant's,
        the cost's and the discount, and each set read as a constraint. One
        program is compiled once and solved for any value of them, a moved
        target or a new friction, without a rebuild. The same equations run on
        NumPy (a loop over the knots) and on JAX (``vmap`` over the knots, the
        whole program JIT and autodiff compiled). ``dynamics`` is the plant's
        ``f(x, u, t, plant)`` when the caller holds one.
        """
        xp = program_array_module(backend)
        f = plant_function(problem, backend) if dynamics is None else dynamics

        cost = require_cost(problem)
        N = self.n_steps
        grid = xp.asarray(self.offsets(problem))
        dt = xp.asarray(self.dt(problem))
        s = xp.linspace(0.0, 1.0, N + 1)

        # The times and the step: on the horizon, or on the duration in z, each knot
        # reading its copy T_k
        def times(z, params):
            if problem.horizon_set is None:
                t = params["t0"] + grid
                return t, dt

            # t_k = t0 + k T / N
            T = z[-(N + 1) :]
            t = params["t0"] + s * T
            steps = T[:-1] / N

            return t, steps

        # The knots (t, x, u)
        def knots(z, params):
            x, u = self.unpack(z, problem)
            t, _ = times(z, params)
            return t, x, u

        # The cost on the knots t_k = t0 + k dt, by the transcription's integration rule
        def J(z, params):
            x, u = self.unpack(z, problem)
            t, dt = times(z, params)
            return self.objective(cost, f, x, u, t, dt, params)

        # The dynamics: the defect of every interval vanishes, by the transcription's
        # defect law
        def dynamics_residual(z, params):
            x, u = self.unpack(z, problem)
            t, dt = times(z, params)
            defect = self.defect(f, x, u, t, dt, params["plant"])
            return defect.reshape(-1)

        # Then the boundary and path constraints, and the box bounds on the knots
        equalities, inequalities = constraints_of(
            problem, constrained_roles(problem), knots, pin_start=True
        )
        equalities = [dynamics_residual, *equalities]

        # One duration for the whole trajectory: T_{k+1} − T_k = 0
        if problem.horizon_set is not None:

            def duration_residual(z, params):
                T = z[-(N + 1) :]
                residual = T[1:] - T[:-1]
                return residual

            equalities.append(duration_residual)

        lower, upper = self.decision_bounds(problem)

        return MathematicalProgram(
            n_z=self.decision_dimension(problem),
            J=J,
            h=stack_parametric(equalities),
            g=stack_parametric(inequalities),
            lower=lower,
            upper=upper,
            sparsity=self.sparsity(problem),
            backend=program_backend_for_compile(backend),
            metadata={
                "transcription": self.name,
                "backend": backend,
            },
            params=self.program_params(problem),
        )

    def objective(self, cost, f, x, u, t, dt, params):
        """The discounted cost of the knots by the trapezoid rule. ``params`` is the program's tree, ``f(x, u, t, plant)`` the plant, for a rule that reads it between the knots."""
        # J = Σ dt/2 (w_k g_k + w_{k+1} g_{k+1}) + w_N h(x_N, t_N)
        J = trajectory_cost(cost, x, u, t, dt, params)

        return J

    def defect(self, f, x, u, t, dt, plant):
        """The trapezoidal defect of every interval, ``(n, N)``, the plant ``f(x, u, t, plant)`` at the knots ``x``, ``u``, ``t``."""
        # f_k = f(x_k, u_k, t_k), one column per knot
        dx = knot_map(f, (x, u, t), plant)

        # d_k = x_{k+1} − x_k − dt/2 (f_k + f_{k+1})
        d = x[:, 1:] - x[:, :-1] - 0.5 * dt * (dx[:, :-1] + dx[:, 1:])

        return d

    def reconstruct_result(
        self,
        result: OptimizationResult,
        *,
        problem: PlanningProblem,
        backend: str = BACKEND_NUMPY,
        dynamics=None,
    ) -> Trajectory:
        """
        Read ``(x, u)`` from the optimizer result.

        ``dynamics`` is the plant's ``f(x, u, t, plant)`` when the caller holds
        one; the state rates of the record are read with it at the plant's
        design point.
        """
        x, u = self.unpack(result.z, problem)

        # Public trajectories are NumPy: convert off any JAX optimizer arrays here
        x = np.asarray(x, dtype=float)
        u = np.asarray(u, dtype=float)
        t = np.asarray(self.t(problem), dtype=float)
        if problem.horizon_set is not None:
            # One duration, whatever the residual between its copies
            T = np.mean(np.asarray(result.z[-self.n_knots :], dtype=float))
            T = np.clip(T, problem.horizon_set.lower[0], problem.horizon_set.upper[0])
            t = problem.t0 + np.linspace(0.0, T, self.n_knots)
        f = plant_function(problem, backend) if dynamics is None else dynamics
        plant = nominal_plant_params(problem)

        # ẋ_k = f(x_k, u_k, t_k) at every knot
        dx = np.zeros_like(x)
        for k, t_k in enumerate(t):
            dx[:, k] = np.asarray(f(x[:, k], u[:, k], float(t_k), plant), dtype=float)

        # The trajectory, with the cost signals when the problem has a cost
        traj = Trajectory(t=t, x=x, u=u, signals={"dx": dx})
        if problem.cost is not None:
            params = self.program_params(problem)
            traj = traj.with_cost(
                problem.cost,
                discount_rate=params["discount_rate"],
                params=params["cost"],
                t0=problem.t0,
            )

        return traj

    def decision_dimension(self, problem: PlanningProblem) -> int:
        """Return the packed decision-vector dimension for ``problem``."""
        n = problem.sys.n
        m = problem.sys.m
        n_knots = self.n_knots

        n_rows = n + m + int(problem.horizon_set is not None)
        n_z = int(n_rows * n_knots)

        return n_z

    def pack(
        self, x: np.ndarray, u: np.ndarray, problem: PlanningProblem
    ) -> np.ndarray:
        """Pack sampled state and input matrices into one decision vector."""
        z = np.concatenate((x.reshape(-1), u.reshape(-1)))

        return z

    def unpack(
        self,
        z: np.ndarray,
        problem: PlanningProblem,
    ) -> tuple[np.ndarray, np.ndarray]:
        """Unpack a decision vector into sampled ``(x, u)`` matrices."""
        n = int(problem.sys.n)
        m = int(problem.sys.m)
        n_knots = self.n_knots

        # The states row by row, then the inputs
        split = n * n_knots
        x = z[:split].reshape(n, n_knots)
        u = z[split : split + m * n_knots].reshape(m, n_knots)

        return x, u

    def pack_initial_guess(
        self,
        problem: PlanningProblem,
        guess: np.ndarray | Trajectory | None,
    ) -> np.ndarray:
        """Return a packed initial guess for the mathematical program."""
        require_initial_guess(guess)

        # A trajectory is resampled on the knots, over its own duration when it is free
        if isinstance(guess, Trajectory) and problem.horizon_set is not None:
            t = np.linspace(guess.t[0], guess.t[-1], self.n_knots)
            resampled = guess.resample(t_new=t)
            T = np.full(self.n_knots, t[-1] - t[0])
            return np.append(self.pack(resampled.x, resampled.u, problem), T)
        if isinstance(guess, Trajectory):
            resampled = guess.resample(t_new=self.t(problem))
            return self.pack(resampled.x, resampled.u, problem)

        return guess.reshape(-1)

    def initial_guess_time_grid(self, problem: PlanningProblem) -> np.ndarray:
        """Return the collocation time grid."""
        return self.t(problem)

    def decision_bounds(
        self, problem: PlanningProblem
    ) -> tuple[np.ndarray, np.ndarray]:
        """
        The bounds ``lower ≤ z ≤ upper`` on the packed decision vector: the boxes ``X`` and ``U``, and ``horizon_set`` on a free duration.

        A set that is not a box puts no bound: it is a constraint of the
        program and a leaf of its tree, free to move with its numbers.
        """
        n = int(problem.sys.n)
        n_knots = self.n_knots
        n_z = self.decision_dimension(problem)

        lower = np.full(n_z, -np.inf)
        upper = np.full(n_z, np.inf)

        # The state box on every state knot
        if isinstance(problem.X, BoxSet):
            X_box = problem.X.bounding_box()
            lower[: n * n_knots] = np.repeat(X_box.lower, n_knots)
            upper[: n * n_knots] = np.repeat(X_box.upper, n_knots)

        # The input box on every input knot
        if isinstance(problem.U, BoxInputSet):
            U_box = problem.U.bounding_box()
            inputs = slice(n * n_knots, (n + int(problem.sys.m)) * n_knots)
            lower[inputs] = np.repeat(U_box.lower, n_knots)
            upper[inputs] = np.repeat(U_box.upper, n_knots)

        # T_min ≤ T ≤ T_max
        if problem.horizon_set is not None:
            lower[-n_knots:] = problem.horizon_set.lower[0]
            upper[-n_knots:] = problem.horizon_set.upper[0]

        return lower, upper

    def sparsity(self, problem: PlanningProblem) -> dict:
        """
        Where the program's derivatives can differ from zero: a row reads one or two neighbouring knots.

        The defect and the cost of an interval read its two knots, a boundary or a path
        constraint the knot it is on. A transcription whose defect or cost reads
        more than the two knots of its interval gives its own.
        """
        N = self.n_steps
        n_knots = self.n_knots
        n = int(problem.sys.n)
        dim = self.decision_dimension(problem) // n_knots
        start = np.arange(N)

        # The first and the last knot each row reads: d[i, k] the knots k and k + 1
        defects = np.tile(np.column_stack([start, start + 1]), (n, 1))
        equalities, inequalities = knots_read(
            problem, constrained_roles(problem), N, pin_start=True
        )
        if problem.horizon_set is not None:
            equalities.append(np.column_stack([start, start + 1]))
        rows_h = np.vstack([defects, *equalities])

        # J couples z[i, k] with the unknowns of the knots k − 1, k and k + 1
        knot = np.tile(np.arange(n_knots), dim)
        before = np.column_stack([np.maximum(knot - 1, 0), knot])
        after = np.column_stack([knot, np.minimum(knot + 1, N)])
        rows_J, columns_J = np.hstack(
            [places_of(before, dim, n_knots), places_of(after, dim, n_knots)]
        )

        sparsity = {
            "hess_J": (rows_J, columns_J),
            "jac_h": places_of(rows_h, dim, n_knots),
        }
        if inequalities:
            rows_g = np.vstack(inequalities)
            sparsity["jac_g"] = places_of(rows_g, dim, n_knots)

        return sparsity

    def program_params(self, problem: PlanningProblem) -> dict:
        """
        The program's tree: the problem's leaves it reads.

        ``x0``, ``t0``, the plant's (a random plant's at its mean),
        the cost's and the discount rate; each set it reads as a constraint by
        role (``X`` and ``U`` when not lowered to the decision bounds, ``X0``
        when not the start's singleton, ``Xf``), with its numbers. A box lowered
        to the bounds is the program's structure, not a leaf.
        """
        return program_tree(problem, constrained_roles(problem))


###############################################################################
# Internal machinery
###############################################################################


def constrained_roles(problem) -> tuple[str, ...]:
    """The sets the program reads as constraints, by role: ``X`` and ``U`` not lowered to the bounds, ``X0`` not the start's singleton, ``Xf``."""
    roles = []
    if not isinstance(problem.X, BoxSet):
        roles.append("X")
    if not isinstance(problem.U, BoxInputSet):
        roles.append("U")
    if not isinstance(problem.X0, SingletonSet):
        roles.append("X0")
    if problem.Xf is not None:
        roles.append("Xf")

    return tuple(roles)


def places_of(knots, dim, n_knots):
    """The places ``(rows, columns)`` of rows that read the knots ``knots`` ``(n_rows, 2)``: every entry ``z[i, k] = z[i n_knots + k]`` of theirs."""
    n_rows, n_read = knots.shape

    rows = np.repeat(np.arange(n_rows), n_read * dim)
    columns = knots[:, :, None] + n_knots * np.arange(dim)

    return rows, columns.reshape(-1)


def require_initial_guess(guess):
    """Refuse a collocation solve without an initial guess."""
    if guess is None:
        raise ValueError("Direct collocation requires an initial guess")
