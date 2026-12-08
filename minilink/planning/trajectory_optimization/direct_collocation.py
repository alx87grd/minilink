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
    at_design_point,
    require_cost,
)
from minilink.planning.trajectory_optimization.transcription import (
    FixedGridTranscription,
    constraints_of,
    dynamics_function,
    knot_map,
    plant_functions,
    program_array_module,
    program_backend_for_compile,
    stack_parametric,
    trajectory_cost,
)

###############################################################################
# Public API
###############################################################################


class DirectCollocationTranscription(FixedGridTranscription):
    """
    Fixed-time-grid trapezoidal direct-collocation transcription.

    The decision vector packs every sampled state followed by every sampled
    input, both in ``(dim, N)`` row-major order:

    ``z = [x[0, :], ..., x[n-1, :], u[0, :], ..., u[m-1, :]]``.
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
        f = plant_functions(problem, backend)[0] if dynamics is None else dynamics

        cost = require_cost(problem)
        grid = xp.asarray(self.offsets(problem))
        dt = xp.asarray(self.dt(problem))

        # The knots (x, u), read from z alone
        def knots(z, params):
            return self.unpack(z, problem)

        # J = Σ dt/2 (w_k g_k + w_{k+1} g_{k+1}) + w_N h(x_N, t_N), t_k = t0 + k dt
        def J(z, params):
            x, u = self.unpack(z, problem)
            t = params["t0"] + grid
            return trajectory_cost(
                cost,
                x,
                u,
                t,
                dt,
                params["cost"],
                discount_rate=params["discount_rate"],
                t0=params["t0"],
            )

        # The dynamics: the defect of every interval vanishes, by the transcription's
        # defect law
        def dynamics_residual(z, params):
            x, u = self.unpack(z, problem)
            t = params["t0"] + grid
            defect = self.defect(f, x, u, t, dt, params["plant"])
            return self.defect_rows(defect)

        # Then the boundary and path constraints, and the box bounds on the knots
        equalities, inequalities = constraints_of(
            problem, constrained_roles(problem), knots, grid, pin_start=True
        )
        equalities = [dynamics_residual, *equalities]
        lower, upper = self.decision_bounds(problem, boxes_only=True)

        return MathematicalProgram(
            n_z=self.decision_dimension(problem),
            J=J,
            h=stack_parametric(equalities),
            g=stack_parametric(inequalities),
            lower=lower,
            upper=upper,
            backend=program_backend_for_compile(backend),
            metadata={
                "transcription": self.name,
                "backend": backend,
            },
            params=self.program_params(problem),
        )

    def defect(self, f, x, u, t, dt, plant):
        """The trapezoidal defect of every interval, ``(n, N)``, the plant ``f(x, u, t, plant)`` at the knots ``x``, ``u``, ``t``."""
        # f_k = f(x_k, u_k, t_k), one column per knot
        dx = knot_map(f, (x, u, t), plant)

        # d_k = x_{k+1} − x_k − dt/2 (f_k + f_{k+1})
        d = x[:, 1:] - x[:, :-1] - 0.5 * dt * (dx[:, :-1] + dx[:, 1:])

        return d

    def defect_rows(self, d):
        """The defects ``(n, N)`` as the program's equality rows, state by state."""
        return d.reshape(-1)

    def reconstruct_result(
        self,
        result: OptimizationResult,
        *,
        problem: PlanningProblem,
        backend: str = BACKEND_NUMPY,
        dynamics=None,
        params=None,
    ) -> Trajectory:
        """Read ``(x, u)`` from the optimizer result.

        Prefer a compiled ``dynamics`` callable (a compiled face's);
        otherwise build one via ``backend``. ``params``, the tree a compiled
        program was solved with, gives the cost's numbers and the discount of
        the cost signals; ``None`` reads the program's own tree.
        """
        x, u = self.unpack(result.z, problem)

        # Public trajectories are NumPy: convert off any JAX optimizer arrays here
        x = np.asarray(x, dtype=float)
        u = np.asarray(u, dtype=float)
        t = np.asarray(self.t(problem), dtype=float)
        if dynamics is None:
            dynamics = dynamics_function(problem, backend)

        # f_k = f(x_k, u_k, t_k) at every knot
        dx = np.zeros_like(x)
        for k, t_k in enumerate(t):
            dx[:, k] = np.asarray(dynamics(x[:, k], u[:, k], float(t_k)), dtype=float)

        # The trajectory, with the cost signals when the problem has a cost
        traj = Trajectory(t=t, x=x, u=u, signals={"dx": dx})
        if problem.cost is not None:
            params = self.program_params(problem) if params is None else params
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

        n_z = int((n + m) * n_knots)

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
        u = z[split:].reshape(m, n_knots)

        return x, u

    def pack_initial_guess(
        self,
        problem: PlanningProblem,
        guess: np.ndarray | Trajectory | None,
    ) -> np.ndarray:
        """Return a packed initial guess for the mathematical program."""
        require_initial_guess(guess)

        # A trajectory is resampled on the knots
        if isinstance(guess, Trajectory):
            resampled = guess.resample(t_new=self.t(problem))
            return self.pack(resampled.x, resampled.u, problem)

        return guess.reshape(-1)

    def initial_guess_time_grid(self, problem: PlanningProblem) -> np.ndarray:
        """Return the collocation time grid."""
        return self.t(problem)

    def decision_bounds(
        self, problem: PlanningProblem, *, boxes_only=False
    ) -> tuple[np.ndarray, np.ndarray]:
        """Build box bounds on the packed decision vector when sets expose boxes.

        ``boxes_only``: the bounds of a true box only (the program, whose other
        sets are leaves of its tree: a moved set's compile-time box would stay
        in the bounds).
        """
        n = int(problem.sys.n)
        n_knots = self.n_knots
        n_z = self.decision_dimension(problem)

        lower = np.full(n_z, -np.inf)
        upper = np.full(n_z, np.inf)

        # The state box on every state knot
        X_box = box_bounds(problem.X, BoxSet, boxes_only)
        if X_box is not None:
            lower[: n * n_knots] = np.repeat(X_box.lower, n_knots)
            upper[: n * n_knots] = np.repeat(X_box.upper, n_knots)

        # The input box on every input knot
        U_box = box_bounds(problem.U, BoxInputSet, boxes_only)
        if U_box is not None:
            start = n * n_knots
            lower[start:] = np.repeat(U_box.lower, n_knots)
            upper[start:] = np.repeat(U_box.upper, n_knots)

        return lower, upper

    def program_params(self, problem: PlanningProblem) -> dict:
        """
        The program's tree: the problem's leaves it reads.

        ``x0``, ``t0``, the plant's (a random plant's at its mean),
        the cost's and the discount rate; each set it reads as a constraint by
        role (``X`` and ``U`` when not lowered to the decision bounds, ``X0``
        when not the start's singleton, ``Xf``), with its numbers. A box lowered
        to the bounds is the program's structure, not a leaf.
        """
        tree = {
            "x0": np.asarray(problem.x0, dtype=float),
            "t0": float(problem.t0),
            "plant": problem.sys.params,
            "cost": require_cost(problem).params,
            "discount_rate": float(problem.discount_rate),
        }
        for role in constrained_roles(problem):
            tree[role] = getattr(problem, role).params

        return at_design_point(tree, problem)


###############################################################################
# Internal machinery
###############################################################################


def box_bounds(set_, box_type, boxes_only):
    """The set's bounding box for the decision bounds: any set's, or with ``boxes_only`` a true box's (else ``None``)."""
    if boxes_only and not isinstance(set_, box_type):
        return None

    return set_.bounding_box()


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


def require_initial_guess(guess):
    """Refuse a collocation solve without an initial guess."""
    if guess is None:
        raise ValueError("Direct collocation requires an initial guess")
