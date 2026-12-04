"""Model predictive path integral control (MPPI): an input sequence moved by its noisy samples, weighted by their cost.

The planners prototype (round 1) with round 2's pick on the information term (defect 8): its
coefficient is Williams et al.'s ``alpha`` under that name, today's numbers kept (1 turns the term
off); the old name ``control_cost`` is refused, so a call written for one reading cannot silently
take the other. The face answers today's MPC block (``n``, ``compile(backend)``, ``samples`` as a
fan record).
"""

from __future__ import annotations

import time
from dataclasses import dataclass

import numpy as np

from minilink.blocks.sources import TrajectorySource
from minilink.core.backends import require_jax, require_jax_numpy
from minilink.core.trajectory import Trajectory
from minilink.planning.planner import Planner
from minilink.planning.results import PlanningSolution

###############################################################################
# Public API
###############################################################################


@dataclass(frozen=True, kw_only=True)
class MPPIRecord:
    """The account of one path-integral solve: the plan's cost, the best sample's, how many samples carried the weight."""

    J: float
    S_min: float
    effective_rollouts: float
    solve_time_s: float | None

    @property
    def success(self) -> bool:
        return bool(np.isfinite(self.J))

    def __str__(self):
        return f"MPPI: J = {self.J:.4g}, S_min = {self.S_min:.4g}, {self.effective_rollouts:.0f} effective rollouts"


class MPPIPlanner(Planner):
    """
    MPPI (Williams et al.): ``U ← U + Σ_k w^k ε^k``, ``w^k ∝ exp(−(S^k − S_min) / λ)``.

    ``U`` holds ``N = horizon / dt`` inputs, each held for ``dt``; ``noise``
    the variances ``Σ`` of the input noise, ``temperature`` ``λ``,
    ``alpha`` the ``α`` of the information term
    ``λ (1 − α) Σ_t U_tᵀ Σ⁻¹ ε_t`` (0 charges it, 1 turns it off). JAX only.
    """

    def __init__(
        self,
        problem,
        *,
        dt,
        n_rollouts=1024,
        temperature=1.0,
        noise=1.0,
        alpha=0.0,
        n_iterations=1,
        seed=0,
        **refused,
    ):
        if "control_cost" in refused:
            raise TypeError("MPPIPlanner: control_cost= is now alpha= (Williams et al.'s α, 1 turns the "
                            "information term off), so a call written for the weight reading fails here")
        if refused:
            raise TypeError(f"MPPIPlanner got unexpected keywords {sorted(refused)}")
        super().__init__(problem)
        self.dt = float(dt)
        self.n_steps = int(round(problem.horizon / self.dt))
        self.n_rollouts = int(n_rollouts)
        self.temperature = float(temperature)
        self.noise = np.broadcast_to(
            np.asarray(noise, dtype=float), (problem.sys.m,)
        ).copy()
        self.alpha = float(alpha)
        self.n_iterations = int(n_iterations)
        self.seed = seed

    def compile(self, backend=None):
        """The planner's pure face: ``solve(params, z0) -> (z, status)``, ``shift``, ``command``."""
        return MPPIFace(self)

    def solve(self, *, verbose=False) -> PlanningSolution:
        pv = self.compile()
        start = time.perf_counter()
        z, status = pv.solve()
        solution = pv.solution(
            z, status=status, solve_time_s=time.perf_counter() - start
        )
        if verbose:
            print(solution.record)
        self.last_solution = solution
        return solution


class MPPIFace:
    """
    The pure face of MPPI: ``z = [U.ravel(), t0]``, the held inputs and the time they start.

    ``solve`` traces under ``jit``; ``samples`` redraws a solve's own samples.
    """

    predicts = False

    def __init__(self, planner):
        jax = require_jax()
        jnp = require_jax_numpy()
        problem = planner.problem
        self.planner = planner
        self.problem = problem
        self.dt = planner.dt
        self.N = planner.n_steps
        self.n_z = self.N * self.m + 1
        box = problem.U.bounding_box()
        self.u_lower = jnp.asarray(box.lower)
        self.u_upper = jnp.asarray(box.upper)
        self.passes = jax.jit(self.passes_of)
        self.rollout_jit = jax.jit(self.rollout)
        self.n_solves = 0

    @property
    def params(self) -> dict:
        planner = self.planner
        method = {
            "temperature": planner.temperature,
            "noise": planner.noise,
            "alpha": planner.alpha,
        }
        return {
            "x0": np.asarray(self.problem.x0, dtype=float),
            "t0": float(self.problem.t0),
            "method": method,
            "seed": planner.seed,
        }

    def initial(self, params=None):
        """The default guess: the plant's nominal input held over the horizon."""
        params = self.params if params is None else params
        u_nominal = np.asarray(self.problem.sys.u_nominal, dtype=float)[: self.m]
        U = np.tile(
            np.clip(u_nominal, np.asarray(self.u_lower), np.asarray(self.u_upper)),
            self.N,
        )
        return np.concatenate([U, [params["t0"]]])

    def solve(self, params=None, z0=None):
        params = self.params if params is None else params
        z0 = self.initial(params) if z0 is None else z0
        U, S, _, J = self.passes(params, z0)
        self.n_solves += 1
        U = np.asarray(U)
        S = np.asarray(S)
        z = np.concatenate([U.reshape(-1), [params["t0"]]])
        weights = np.exp(-(S - S.min()) / params["method"]["temperature"])
        weights = weights / weights.sum()
        status = {
            "success": bool(np.isfinite(S.min())),
            "n_iterations": self.planner.n_iterations,
            "J": float(J),
            "S_min": float(S.min()),
            "effective_rollouts": float(1.0 / np.sum(weights**2)),
        }
        return z, status

    def shift(self, z, t, x0=None):
        """The plan re-read from ``t``: the inputs already applied dropped, the last one held."""
        U = np.asarray(z[:-1]).reshape(self.N, self.m)
        k = int(np.clip(np.round((t - z[-1]) / self.dt), 0, self.N))
        U = np.concatenate([U[k:], np.repeat(U[-1:], k, axis=0)])
        return np.concatenate([U.reshape(-1), [t]])

    def command(self, z, x, t, params=None):
        """The held input ``U_k`` at ``t``, ``k = ⌊(t − t0) / dt⌋``."""
        U = np.asarray(z[:-1]).reshape(self.N, self.m)
        k = int(np.clip(np.floor((t - z[-1]) / self.dt + 1e-9), 0, self.N - 1))
        return U[k]

    @property
    def m(self) -> int:
        return self.problem.sys.m

    @property
    def n(self) -> int:
        return self.problem.sys.n

    def planned_trajectory(self, z, params=None, x0=None):
        """The plan rolled out on the model from ``x0``: ``(t, x, u)`` at its steps."""
        params = self.params if params is None else params
        x0 = params["x0"] if x0 is None else x0
        U = np.asarray(z[:-1]).reshape(self.N, self.m)
        xs, _ = self.rollout_jit(np.asarray(x0, dtype=float), U, float(z[-1]))
        t = z[-1] + self.dt * np.arange(self.N + 1)
        u = np.concatenate([U, U[-1:]]).T
        return Trajectory(t, np.asarray(xs).T, u)

    def samples(self, params, z0, n_shown=32):
        """The fan of the solve at ``(params, z0)``: its ``n_shown`` heaviest samples, their weights, the plan rolled out."""
        U, S, X, _ = self.passes(params, z0)
        S, X = np.asarray(S), np.asarray(X)
        w = np.exp(-(S - S.min()) / params["method"]["temperature"])
        heaviest = np.argsort(-w)[:n_shown]
        plan, _ = self.rollout_jit(np.asarray(params["x0"], dtype=float), U, float(params["t0"]))
        return {"t": float(params["t0"]), "futures": X[heaviest], "weights": w[heaviest] / w.sum(),
                "plan": np.asarray(plan), "inputs": np.asarray(U)}

    def solution(self, z, params=None, status=None, solve_time_s=None):
        params = self.params if params is None else params
        status = self.solve(params, z)[1] if status is None else status
        trajectory = self.planned_trajectory(z, params)
        record = MPPIRecord(
            J=status["J"],
            S_min=status["S_min"],
            effective_rollouts=status["effective_rollouts"],
            solve_time_s=solve_time_s,
        )
        controller = TrajectorySource(trajectory.t, trajectory.u, hold="zoh")
        return PlanningSolution(
            problem=self.problem,
            controller=controller,
            record=record,
            trajectory=trajectory,
            dt=self.dt,
        )

    ###########################################################################
    # Internal machinery
    ###########################################################################

    def passes_of(self, params, z0):
        """The path-integral passes: the algorithm itself, traced."""
        jax = require_jax()
        jnp = require_jax_numpy()

        lam = params["method"]["temperature"]
        sigma2 = jnp.asarray(params["method"]["noise"])
        alpha = params["method"]["alpha"]
        x0 = jnp.asarray(params["x0"])
        t0 = params["t0"]
        K = self.planner.n_rollouts
        N = self.N
        m = self.m

        U = jnp.asarray(z0[:-1]).reshape(N, m)
        key = jax.random.fold_in(
            jax.random.PRNGKey(params["seed"]), jnp.round(t0 / self.dt).astype(int)
        )
        rollouts = jax.vmap(lambda V: self.rollout(x0, V, t0))

        S = jnp.zeros(K)
        X = jnp.zeros((K, N + 1, x0.size))
        for _ in range(self.planner.n_iterations):
            key, draw = jax.random.split(key)

            # V^k = clip(U + ε^k),  ε^k ~ N(0, Σ)
            eps = jnp.sqrt(sigma2) * jax.random.normal(draw, (K, N, m))
            V = jnp.clip(U + eps, self.u_lower, self.u_upper)
            eps = V - U

            # S^k = J(V^k) + λ (1 − α) Σ_t U_tᵀ Σ⁻¹ ε_t^k
            X, J = rollouts(V)
            S = J + lam * (1.0 - alpha) * jnp.sum(U / sigma2 * eps, axis=(1, 2))

            # w^k = exp(−(S^k − S_min) / λ) / η
            w = jnp.exp(-(S - S.min()) / lam)
            w = w / w.sum()

            # U ← U + Σ_k w^k ε^k
            U = jnp.clip(
                U + jnp.einsum("k,knm->nm", w, eps), self.u_lower, self.u_upper
            )

        # The plan's own cost
        _, J = self.rollout(x0, U, t0)

        return U, S, X, J

    def rollout(self, x0, V, t0):
        """``x_{k+1}`` by one RK4 step of ``f`` under the held ``V_k``, the stage cost ``∫ g dt`` beside it; then ``h(x_N)``."""
        jax = require_jax()
        jnp = require_jax_numpy()
        sys = self.problem.sys
        cost = self.problem.cost
        dt = self.dt

        def F(s, u, t):
            x = s[:-1]
            return jnp.concatenate([sys.f(x, u, t), jnp.atleast_1d(cost.g(x, u, t))])

        def step(s, inputs):
            u, t = inputs
            k1 = F(s, u, t)
            k2 = F(s + 0.5 * dt * k1, u, t + 0.5 * dt)
            k3 = F(s + 0.5 * dt * k2, u, t + 0.5 * dt)
            k4 = F(s + dt * k3, u, t + dt)
            s_next = s + dt / 6.0 * (k1 + 2.0 * k2 + 2.0 * k3 + k4)
            return s_next, s_next[:-1]

        t = t0 + dt * jnp.arange(self.N)
        s0 = jnp.concatenate([jnp.asarray(x0, dtype=float), jnp.zeros(1)])
        s_N, xs = jax.lax.scan(step, s0, (V, t))
        X = jnp.concatenate([s0[None, :-1], xs])
        J = s_N[-1] + cost.h(s_N[:-1], t0 + self.N * dt)
        return X, J

    def cost_of(self, params, z):
        U = np.asarray(z[:-1]).reshape(self.N, self.m)
        _, J = self.rollout(np.asarray(params["x0"], dtype=float), U, float(z[-1]))
        return J
