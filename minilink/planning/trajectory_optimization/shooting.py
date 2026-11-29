"""Single shooting: a trajectory transcribed as input knots, its states rolled out by RK4."""

import numpy as np

from minilink.core.backends import (
    BACKEND_DIRECT,
    BACKEND_JAX,
    BACKEND_NUMPY,
    array_module,
    ensure_jax_x64,
    normalize_backend,
)
from minilink.core.compile.evaluators.stepping import step_body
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
    ConstraintFunction,
    FixedGridTranscription,
    dynamics_function,
    native_concatenate,
    program_backend_for_compile,
    program_tree,
    stack_constraints,
    stack_parametric,
    tie_inputs,
    tied_program_params,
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
        """Build the input-knot nonlinear program."""
        # The JAX backend builds the same program, its rollout scanned over the knots
        if normalize_backend(backend, allow_direct=True) == BACKEND_JAX:
            return self.transcribe_jax(problem, backend=backend)

        require_cost(problem)

        # The states are not decision variables: each function of z rolls them out
        rollout = self.make_rollout(problem, backend, dynamics)
        params = tied_program_params(self, problem)
        equalities: list[ConstraintFunction] = []
        inequalities: list[ConstraintFunction] = []

        # The terminal and path constraints on the rolled-out states, and the box
        # bounds on the input knots
        self.add_terminal_constraints(
            problem,
            params,
            rollout=rollout,
            equalities=equalities,
            inequalities=inequalities,
        )
        self.add_path_constraints(
            problem, params, rollout=rollout, inequalities=inequalities
        )
        lower, upper = self.decision_bounds(problem)

        return MathematicalProgram(
            n_z=self.decision_dimension(problem),
            J=lambda z: self.objective(z, problem, params, rollout),
            h=stack_constraints(equalities),
            g=stack_constraints(inequalities),
            lower=lower,
            upper=upper,
            backend=program_backend_for_compile(backend),
            metadata={
                "transcription": "shooting",
                "backend": backend,
            },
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
            params = tied_program_params(self, problem)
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

    def transcribe_jax(
        self,
        problem: PlanningProblem,
        *,
        backend: str,
    ) -> MathematicalProgram:
        """
        Build the JAX scan-based single-shooting program on the problem's tree, ``J(z, params)``.

        The tree is :meth:`program_params`, a shared part at its first path
        (``tied_program_params``): the rollout starts at
        ``params["x0"]`` at ``params["t0"]`` on the plant's numbers,
        the cost reads the cost's and the discount, the sets their own.
        With no terminal set and no state or input set beyond the input box, the
        program is box-bounded: the native methods solve it.
        """
        jax = ensure_jax_x64()
        jnp = jax.numpy

        cost = require_cost(problem)
        grid = jnp.asarray(self.offsets(problem))
        dt = jnp.asarray(self.dt(problem))
        n_knots = int(self.n_knots)
        m = int(problem.sys.m)

        # The input knots packed in z, one input's row after another
        def unpack_jax(z):
            return z.reshape(m, n_knots)

        # x_{k+1} = RK4(x_k, u_k, u_{k+1}) from x_0 = x0, scanned over the intervals
        def rollout(u, params):
            t = params["t0"] + grid
            plant = params["plant"]
            x0 = params["x0"]

            def f(x, u_k, t_k):
                return problem.sys.f(x, u_k, t_k, plant)

            def body(x, inputs):
                u0, u1, t_k = inputs
                x_next = step_body(f, x, u0, u1, t_k, dt, "rk4", 1)
                return x_next, x_next

            _, xs = jax.lax.scan(body, x0, (u[:, :-1].T, u[:, 1:].T, t[:-1]))
            x = jnp.concatenate((x0[:, None], xs.T), axis=1)

            return x

        # J = Σ dt/2 (w_k g_k + w_{k+1} g_{k+1}) + w_N h(x_N, t_N), on the rolled-out
        # states, w_k = e^{−ρ(t_k − t0)}
        def J(z, params):
            u = unpack_jax(z)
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

        # The terminal and path constraints on the rolled-out states, the input box
        # in the decision bounds
        equalities, inequalities = self.jax_constraints(
            problem, unpack_jax, rollout, grid
        )
        lower, upper = self.decision_bounds(problem)
        params, shared = program_tree(self, problem)

        return MathematicalProgram(
            n_z=self.decision_dimension(problem),
            J=tie_inputs(J, shared),
            h=tie_inputs(stack_parametric(equalities), shared),
            g=tie_inputs(stack_parametric(inequalities), shared),
            lower=lower,
            upper=upper,
            backend=BACKEND_JAX,
            metadata={
                "transcription": "shooting",
                "backend": backend,
            },
            params=params,
        )

    def program_params(self, problem: PlanningProblem) -> dict:
        """The JAX program's tree: ``x0``, ``t0``, the plant's, the cost's, the discount, and each set it reads by role."""
        tree = {
            "x0": np.asarray(problem.x0, dtype=float),
            "t0": float(problem.t0),
            "plant": problem.sys.params,
            "cost": require_cost(problem).params,
            "discount_rate": float(problem.discount_rate),
        }
        for role in shooting_roles(problem):
            tree[role] = getattr(problem, role).params

        return tree

    def jax_constraints(self, problem, unpack_jax, rollout, grid):
        """The terminal set and the path sets on the rollout as functions of ``(z, params)``: ``(equalities, inequalities)``."""
        equalities = []
        inequalities = []
        roles = shooting_roles(problem)

        # The terminal set: x_N on its point, or inside it at t_N
        Xf = problem.Xf
        if isinstance(Xf, SingletonSet):

            def terminal_residual(z, params):
                x = rollout(unpack_jax(z), params)
                return Xf.residual(x[:, -1], params["Xf"])

            equalities.append(terminal_residual)
        elif Xf is not None:

            def terminal_margin(z, params):
                x = rollout(unpack_jax(z), params)
                t_N = params["t0"] + grid[-1]
                return Xf.margin(x[:, -1], t=t_N, params=params["Xf"])

            inequalities.append(terminal_margin)

        # m_X(x_k, t_k) ≥ 0 at every knot of the rollout (a state box too: the states
        # are not decision variables); the whole space constrains nothing
        if "X" in roles:
            X = problem.X

            def state_margins(z, params):
                x = rollout(unpack_jax(z), params)
                t = params["t0"] + grid
                values = [
                    X.margin(x[:, k], t=t[k], params=params["X"])
                    for k in range(x.shape[1])
                ]
                return native_concatenate(values, z)

            inequalities.append(state_margins)

        # m_U(u_k, x_k, t_k) ≥ 0 at every knot; an input box is in the decision bounds
        if "U" in roles:
            U = problem.U

            def input_margins(z, params):
                u = unpack_jax(z)
                x = rollout(u, params)
                t = params["t0"] + grid
                values = [
                    U.margin(u[:, k], x=x[:, k], t=t[k], params=params["U"])
                    for k in range(x.shape[1])
                ]
                return native_concatenate(values, z)

            inequalities.append(input_margins)

        return equalities, inequalities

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

    def add_terminal_constraints(
        self,
        problem: PlanningProblem,
        params: dict,
        *,
        rollout,
        equalities: list[ConstraintFunction],
        inequalities: list[ConstraintFunction],
    ) -> None:
        """Add the terminal set on the last rolled-out state, its numbers from ``params["Xf"]``."""
        boundary = problem.Xf
        if boundary is None:
            return

        # A point: the equality x_N − x_f = 0
        if isinstance(boundary, SingletonSet):

            def residual(z, boundary=boundary):
                x = rollout(self.unpack(z, problem))
                return boundary.residual(x[:, -1])

            equalities.append(residual)
            return

        # Any other set: its margins at the final knot, m(x_N, t_N) ≥ 0
        def margin(z, boundary=boundary):
            x = rollout(self.unpack(z, problem))
            return boundary.margin(
                x[:, -1],
                t=float(self.t(problem)[-1]),
                params=params["Xf"],
            )

        inequalities.append(margin)

    def add_path_constraints(
        self,
        problem: PlanningProblem,
        params: dict,
        *,
        rollout,
        inequalities: list[ConstraintFunction],
    ) -> None:
        """Add the state and input set margins at every knot of the rollout, each set's numbers from ``params`` by role."""
        # m_X(x_k, t_k) ≥ 0 at every knot; the states are not decision variables, so
        # even a state box enters as margins
        if problem.X is not None:

            def state_margins(z):
                x = rollout(self.unpack(z, problem))
                margins = []
                for k, t_k in enumerate(self.t(problem)):
                    margin = problem.X.margin(
                        x[:, k],
                        t=float(t_k),
                        params=params.get("X"),
                    )
                    margins.append(margin)
                return native_concatenate(margins, z)

            inequalities.append(state_margins)

        # m_U(u_k, x_k, t_k) ≥ 0 at every knot. Lowering (RULES 4.3): an input box is
        # already in the decision bounds
        if problem.U is not None and not isinstance(problem.U, BoxInputSet):

            def input_margins(z):
                u = self.unpack(z, problem)
                x = rollout(u)
                margins = []
                for k, t_k in enumerate(self.t(problem)):
                    margin = problem.U.margin(
                        u[:, k],
                        x=x[:, k],
                        t=float(t_k),
                        params=params["U"],
                    )
                    margins.append(margin)
                return native_concatenate(margins, z)

            inequalities.append(input_margins)

    def objective(
        self,
        z: np.ndarray,
        problem: PlanningProblem,
        params: dict,
        rollout,
    ):
        """Bolza objective ``J(z)`` of the input knots, the states rolled out, the cost's numbers from ``params``."""
        cost = require_cost(problem)
        u = self.unpack(z, problem)
        x = rollout(u)
        t = self.t(problem)
        dt = self.dt(problem)

        # J = Σ dt/2 (w_k g_k + w_{k+1} g_{k+1}) + w_N h(x_N, t_N), w_k = e^{−ρ(t_k − t0)}
        J = trajectory_cost(
            cost,
            x,
            u,
            t,
            dt,
            params["cost"],
            discount_rate=problem.discount_rate,
            t0=problem.t0,
        )

        return J


###############################################################################
# Internal machinery
###############################################################################


def shooting_roles(problem) -> tuple[str, ...]:
    """The sets the JAX shooting program reads, by role: ``X`` unless the whole space, ``U`` unless an input box, ``Xf``."""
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
