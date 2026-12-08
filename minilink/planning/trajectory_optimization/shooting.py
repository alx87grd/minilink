"""Single shooting: a trajectory transcribed as input knots, its states rolled out by RK4."""

import numpy as np

from minilink.core.backends import (
    BACKEND_DIRECT,
    BACKEND_NUMPY,
    array_module,
    normalize_backend,
)
from minilink.core.compile.evaluators.stepping import step_body
from minilink.core.sets import BoxInputSet, BoxSet
from minilink.core.trajectory import Trajectory
from minilink.optimization.mathematical_program import (
    MathematicalProgram,
    OptimizationResult,
)
from minilink.planning.problems import (
    PlanningProblem,
    at_design_point,
    nominal_plant_params,
    require_cost,
)
from minilink.planning.trajectory_optimization.transcription import (
    FixedGridTranscription,
    constraints_of,
    dynamics_function,
    plant_functions,
    program_array_module,
    program_backend_for_compile,
    scan,
    stack_parametric,
    trajectory_cost,
)

###############################################################################
# Public API
###############################################################################


class ShootingTranscription(FixedGridTranscription):
    """
    Fixed-grid single-shooting transcription.

    The decision vector contains input knots only:
    ``z = [u[0, :], ..., u[m-1, :]]``. States are reconstructed by RK4 rollout.
    """

    def transcribe(
        self,
        problem: PlanningProblem,
        *,
        backend: str = BACKEND_NUMPY,
        dynamics=None,
    ) -> MathematicalProgram:
        """
        Build the input-knot program on the problem's tree, ``J(z, params)``.

        The tree is :meth:`program_params`: the rollout starts at
        ``params["x0"]`` at ``params["t0"]`` on the plant's numbers, the cost
        reads the cost's and the discount, the sets their own. The same
        equations run on NumPy (a loop over the intervals) and on JAX (a
        ``lax.scan``). With no terminal set and no state or input set beyond
        the input box, the program is box-bounded: the native methods solve it.
        ``dynamics`` is the plant's ``f(x, u, t, plant)`` when the caller holds
        one.
        """
        xp = program_array_module(backend)
        f = plant_functions(problem, backend)[0] if dynamics is None else dynamics

        cost = require_cost(problem)
        grid = xp.asarray(self.offsets(problem))
        dt = xp.asarray(self.dt(problem))

        # x_{k+1} = RK4(x_k, u_k, u_{k+1}) from x_0 = x0, scanned over the intervals
        def rollout(u, params):
            t = params["t0"] + grid
            plant = params["plant"]
            x0 = params["x0"]

            def dynamics(x, u_k, t_k):
                return f(x, u_k, t_k, plant)

            def body(x, inputs):
                u0, u1, t_k = inputs
                x_next = step_body(dynamics, x, u0, u1, t_k, dt, "rk4", 1)
                return x_next, x_next

            xs = scan(body, x0, (u[:, :-1].T, u[:, 1:].T, t[:-1]))
            x = xp.concatenate((x0[:, None], xs.T), axis=1)

            return x

        # The knots: the input knots of z and the states they roll out
        def knots(z, params):
            u = self.unpack(z, problem)
            x = rollout(u, params)
            return x, u

        # J = Σ dt/2 (w_k g_k + w_{k+1} g_{k+1}) + w_N h(x_N, t_N), on the rolled-out
        # states, w_k = e^{−ρ(t_k − t0)}
        def J(z, params):
            u = self.unpack(z, problem)
            x = rollout(u, params)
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

        # The terminal and path constraints on the rolled-out states (a state box too:
        # the states are not decision variables), the input box in the decision bounds
        equalities, inequalities = constraints_of(
            problem, shooting_roles(problem), knots, grid, pin_start=False
        )
        lower, upper = self.decision_bounds(problem)

        return MathematicalProgram(
            n_z=self.decision_dimension(problem),
            J=J,
            h=stack_parametric(equalities),
            g=stack_parametric(inequalities),
            lower=lower,
            upper=upper,
            backend=program_backend_for_compile(backend),
            metadata={
                "transcription": "shooting",
                "backend": backend,
            },
            params=self.program_params(problem),
        )

    def reconstruct_result(
        self,
        result: OptimizationResult,
        *,
        problem: PlanningProblem,
        backend: str = BACKEND_NUMPY,
        dynamics=None,
    ) -> Trajectory:
        """Roll out the optimized input sequence."""
        # The program's rollout, and the dynamics for the state rates
        if dynamics is None:
            dynamics = dynamics_function(problem, backend)
        rollout = self.make_rollout(problem, backend, dynamics)

        # The optimized input knots, and the states they roll out
        u = self.unpack(result.z, problem)
        x = rollout(u)

        # ẋ_k = f(x_k, u_k, t_k) at every knot
        dx = np.zeros_like(x)
        for k, t_k in enumerate(self.t(problem)):
            dx[:, k] = dynamics(x[:, k], u[:, k], float(t_k))

        # The trajectory, with the cost's signals when the problem has a cost
        traj = Trajectory(t=self.t(problem), x=x, u=u, signals={"dx": dx})
        if problem.cost is not None:
            params = self.program_params(problem)
            traj = traj.with_cost(
                problem.cost,
                discount_rate=params["discount_rate"],
                params=params["cost"],
                t0=problem.t0,
            )

        return traj

    def initial_guess_time_grid(self, problem: PlanningProblem) -> np.ndarray:
        """Return the shooting input-knot grid."""
        return self.t(problem)

    def decision_dimension(self, problem: PlanningProblem) -> int:
        """Return the input-only decision-vector dimension."""
        return int(problem.sys.m * self.n_knots)

    def pack(self, u: np.ndarray, problem: PlanningProblem) -> np.ndarray:
        """Pack sampled input knots into one decision vector."""
        return u.reshape(-1)

    def unpack(self, z: np.ndarray, problem: PlanningProblem) -> np.ndarray:
        """Unpack a decision vector into sampled input knots."""
        return z.reshape(problem.sys.m, self.n_knots)

    def decision_bounds(
        self, problem: PlanningProblem
    ) -> tuple[np.ndarray, np.ndarray]:
        """Build box bounds for input-knot decision variables."""
        n_z = self.decision_dimension(problem)
        n_knots = self.n_knots

        # Unbounded, unless the input set has a bounding box
        lower = np.full(n_z, -np.inf)
        upper = np.full(n_z, np.inf)

        # u_min ≤ u_k ≤ u_max at every knot: each input's bound along its row of z
        U_box = problem.U.bounding_box()
        if U_box is not None:
            lower[:] = np.repeat(U_box.lower, n_knots)
            upper[:] = np.repeat(U_box.upper, n_knots)

        return lower, upper

    def pack_initial_guess(
        self,
        problem: PlanningProblem,
        guess: np.ndarray | Trajectory | None,
    ) -> np.ndarray:
        """Return a packed input-knot guess for the mathematical program."""
        require_initial_guess(guess)

        # A trajectory gives its inputs, resampled on the knots
        if isinstance(guess, Trajectory):
            resampled = guess.resample(t_new=self.t(problem))
            return self.pack(resampled.u, problem)

        return guess.reshape(-1)

    ###########################################################################
    # Internal machinery
    ###########################################################################

    def program_params(self, problem: PlanningProblem) -> dict:
        """The program's tree: ``x0``, ``t0``, the plant's, the cost's, the discount, and each set it reads by role."""
        tree = {
            "x0": np.asarray(problem.x0, dtype=float),
            "t0": float(problem.t0),
            "plant": problem.sys.params,
            "cost": require_cost(problem).params,
            "discount_rate": float(problem.discount_rate),
        }
        for role in shooting_roles(problem):
            tree[role] = getattr(problem, role).params

        return at_design_point(tree, problem)

    def make_rollout(
        self,
        problem: PlanningProblem,
        backend: str,
        dynamics=None,
    ):
        """``rollout(u) -> x``: the compiled RK4 integrator, or the knot loop (direct mode, system params) on ``dynamics``."""
        x0 = self.initial_state(problem)
        key = normalize_backend(backend, allow_direct=True)

        # A compiled system without explicit params: its own integrator over the grid
        if key != BACKEND_DIRECT and nominal_plant_params(problem) is None:
            evaluator = problem.sys.compile(backend=key)
            params = None  # the plant's frozen form, on its own numbers

            def rollout(u):
                t0 = float(self.t(problem)[0])
                dt = self.dt(problem)

                # x_{k+1} = RK4(x_k, u_k, u_{k+1}), one row per knot, turned to columns
                x_samples = evaluator.rollout(x0, u.T, t0, dt, params, hold="linear")
                x = x_samples.T

                return x

            return rollout

        # Direct mode or explicit system params: step the dynamics per knot
        f = dynamics_function(problem, backend) if dynamics is None else dynamics
        return lambda u: self.rollout_loop(f, u, x0, problem)

    def initial_state(self, problem: PlanningProblem) -> np.ndarray:
        """The rollout's start: the problem's ``x0``, which a singleton ``X0`` is derived from."""
        return problem.x0

    def rollout_loop(self, f, u, x0, problem: PlanningProblem) -> np.ndarray:
        """The state knots of the input knots ``u`` from ``x0``, one RK4 step per interval."""
        xp = array_module(u)

        n = int(problem.sys.n)
        N = self.n_steps
        t = self.t(problem)
        dt = self.dt(problem)

        # x_{k+1} = RK4(x_k, u_k, u_{k+1}) from x_0, k = 0 … N − 1
        x_k = xp.asarray(x0).reshape(n)
        x_samples = [x_k]
        for k in range(N):
            x_k = step_body(f, x_k, u[:, k], u[:, k + 1], float(t[k]), dt, "rk4", 1)
            x_samples.append(x_k)

        # The state knots, one column per knot
        x = xp.stack(x_samples, axis=1)

        return x


###############################################################################
# Internal machinery
###############################################################################


def shooting_roles(problem) -> tuple[str, ...]:
    """The sets the shooting program reads as constraints, by role: ``X`` unless the whole space, ``U`` unless an input box, ``Xf``."""
    roles = []
    if not whole_space(problem.X):
        roles.append("X")
    if not isinstance(problem.U, BoxInputSet):
        roles.append("U")
    if problem.Xf is not None:
        roles.append("Xf")

    return tuple(roles)


def whole_space(set_) -> bool:
    """Whether a set is the whole space: a box with no finite bound, which constrains nothing."""
    return (
        isinstance(set_, BoxSet)
        and not np.any(np.isfinite(set_.lower))
        and not np.any(np.isfinite(set_.upper))
    )


def require_initial_guess(guess):
    """Refuse a shooting solve without an initial input guess."""
    if guess is None:
        raise ValueError("Shooting requires an initial input guess")
