"""Imitation learning as a planner: a policy fitted to demonstrations of a planning problem."""

import time
from dataclasses import dataclass

import numpy as np

from minilink.control.neural import NeuralPolicy
from minilink.core.backends import require_jax, require_jax_numpy
from minilink.core.discrete.sampled_diagram import base_period_of
from minilink.core.roles import command_port
from minilink.learning.imitation.models import Diffusion, Regression
from minilink.learning.imitation.policy import SequencePolicy, require_applied_steps
from minilink.learning.reinforcement_learning.planner import (
    require_finite_input_box,
    snapshot_of,
)
from minilink.optimization.optimizers.first_order import Adam, adam_update
from minilink.planning.planner import Planner, planner_at
from minilink.planning.results import PlanningSolution, solve_time_text

MODELS = {"regression": Regression, "diffusion": Diffusion}

###############################################################################
# Public API
###############################################################################


class ImitationLearningPlanner(Planner):
    """
    Fits ``U ≈ π_θ(x)`` to demonstrations: ``x`` a recorded state, ``U`` the ``N`` inputs that followed.

    The controller is on the clock of the demonstrations: a
    :class:`~minilink.control.neural.NeuralPolicy` for a regression on one
    step, else a :class:`~minilink.learning.imitation.policy.SequencePolicy`.

    Parameters
    ----------
    problem : PlanningProblem
        The task: its system, and the input bounds that normalize ``U``.
    demonstrations : list of Trajectory
        Runs sampled at one period, ``u[:, k]`` applied from ``x[:, k]``.
    method : {"regression", "diffusion"}
        The model of the expert: the mean sequence, or a draw.
    n_steps, n_applied : int
        The length ``N`` of the sequence, and how many of its inputs are
        applied before the next one.
    features, hidden : callable, tuple of int
        The features ``z(x)`` (default: the state, scaled by its bounds when
        they are all finite) and the network's hidden widths.
    n_iterations, batch_size, learning_rate : int, int, float
        Adam steps on random minibatches, the step size falling to zero.
    seed : int
        Seed of the weights, the minibatches and the draws.
    """

    accepts_stochastic = True

    #: The step size of the training, ``params["method"]``
    number_names = ("learning_rate",)

    def __init__(
        self,
        problem,
        demonstrations,
        *,
        method="regression",
        n_steps=1,
        n_applied=1,
        features=None,
        hidden=(64, 64),
        n_iterations=5000,
        batch_size=256,
        learning_rate=1e-3,
        seed=0,
    ):
        super().__init__(problem)
        require_method(method)
        self.dt = require_common_period(demonstrations)
        self.demonstrations = demonstrations
        self.method = method
        self.features = features
        self.hidden = hidden

        # The receding horizon, on clocks the policy can run, checked before the training
        self.n_steps = int(n_steps)
        self.n_applied = int(n_applied)
        require_applied_steps(self.n_applied, self.n_steps)
        base_period_of([self.dt, self.n_applied * self.dt])

        # The training
        require_iterations(n_iterations)
        self.n_iterations = int(n_iterations)
        self.batch_size = int(batch_size)
        self.learning_rate = float(learning_rate)
        self.seed = int(seed)

        # The policy block: the features, the input bounds and the one-step network
        self.actor = NeuralPolicy(
            problem.sys,
            input_box=require_finite_input_box(problem),
            features=features,
            hidden=hidden,
            activation="relu",
            seed=seed,
        )

        # The sequence model on N normalized inputs
        z_dim = self.actor.mlp.inputs["u"].dim
        a_dim = self.n_steps * self.actor.outputs["u"].dim
        self.model = MODELS[method](z_dim, a_dim, hidden=hidden, seed=seed)

    def solve(self, *, params=None) -> PlanningSolution:
        """
        Fit the model to the demonstrations; return the policy as a solution.

        ``params`` (the tree of :attr:`params`, a copy edited) solves the
        planner rebuilt there, this one unchanged.
        """
        # At another tree: the planner there, its solution kept here
        if params is not None:
            return self.store_solution(planner_at(self, params).solve())

        jax = require_jax()
        started = time.perf_counter()

        actor = self.actor
        model = self.model
        N = self.n_steps

        # The samples (x, U), then their normalized forms (z, a): U = u_mid + u_half a
        command = self.problem.sys.get_input_port_slice(command_port(self.problem.sys))
        X, U = samples_of(self.demonstrations, N, command)
        z = jax.vmap(actor.observe)(X)
        a = ((U - actor.u_mid) / actor.u_half).reshape(len(X), -1)

        # θ = argmin E[L(θ; z, a)]
        theta, history = train(
            model.loss,
            model.init(),
            z,
            a,
            n_iterations=self.n_iterations,
            batch_size=self.batch_size,
            learning_rate=self.learning_rate,
            seed=self.seed,
        )

        record = ImitationLearningRecord(
            method=self.method,
            n_pairs=len(X),
            history=history,
            solve_time_s=time.perf_counter() - started,
        )
        solution = PlanningSolution(
            problem=self.problem,
            controller=self.policy_of(theta),
            record=record,
            dt=self.dt,
            params=self.params,
        )

        return self.store_solution(solution)

    ###########################################################################
    # Internal machinery
    ###########################################################################

    def build_kwargs(self) -> dict:
        """The keywords that rebuild this planner on another problem."""
        return dict(
            demonstrations=self.demonstrations,
            method=self.method,
            n_steps=self.n_steps,
            n_applied=self.n_applied,
            features=self.features,
            hidden=self.hidden,
            n_iterations=self.n_iterations,
            batch_size=self.batch_size,
            learning_rate=self.learning_rate,
            seed=self.seed,
        )

    def policy_of(self, theta):
        """The controller at the weights ``theta``."""
        # The mean of one input is a state feedback, u = π_θ(x)
        if self.method == "regression" and self.n_steps == 1:
            policy = snapshot_of(self.actor)
            policy.params["mlp"] = theta

            return policy % self.dt

        policy = SequencePolicy(
            self.actor,
            self.model,
            theta,
            n_steps=self.n_steps,
            n_applied=self.n_applied,
            dt=self.dt,
            seed=self.seed,
        )

        return policy


@dataclass(frozen=True)
class ImitationLearningRecord:
    """The training facts: the number of pairs ``(x, U)`` and the loss of every iteration."""

    method: str
    n_pairs: int
    history: np.ndarray
    solve_time_s: float

    @property
    def success(self) -> bool:
        """The training finished on a finite loss."""
        return bool(np.isfinite(self.history[-1]))

    def __str__(self) -> str:
        loss = np.mean(self.history[-100:])
        return (
            f"{self.method}: {self.n_pairs} pairs (x, U), loss {loss:.4f}"
            f"{solve_time_text(self.solve_time_s)}"
        )


def train(loss, theta, z, a, *, n_iterations, batch_size, learning_rate, seed):
    """
    Minimize ``E[loss(θ, z_i, a_i, key)]`` over the samples by Adam: ``(θ, history)``.

    Each iteration draws ``batch_size`` samples; the step size falls from
    ``learning_rate`` to zero along a half cosine. ``history`` is the loss of
    every minibatch.
    """
    jax, jnp = require_jax(), require_jax_numpy()

    K = n_iterations
    adam = Adam(learning_rate, max_grad_norm=1.0)

    def batch_loss(theta, z, a, keys):
        return jnp.mean(jax.vmap(loss, (None, 0, 0, 0))(theta, z, a, keys))

    def iteration(carry, inputs):
        theta, moments = carry
        key, eta = inputs
        key_batch, key_loss = jax.random.split(key)

        # A minibatch, and its loss and gradient
        i = jax.random.randint(key_batch, (batch_size,), 0, len(z))
        keys = jax.random.split(key_loss, batch_size)
        L, grad = jax.value_and_grad(batch_loss)(theta, z[i], a[i], keys)

        # θ ← θ − η_k Adam(∇L)
        numbers = {**adam.method_params, "learning_rate": eta}
        theta, moments = adam_update(grad, moments, theta, numbers)

        return (theta, moments), L

    # η_k = η (1 + cos(π k / K)) / 2
    k = jnp.arange(K)
    eta = 0.5 * learning_rate * (1.0 + jnp.cos(jnp.pi * k / K))

    z, a = jnp.asarray(z), jnp.asarray(a)
    theta = jax.tree_util.tree_map(jnp.asarray, theta)
    keys = jax.random.split(jax.random.PRNGKey(seed), K)
    (theta, _), history = jax.jit(
        lambda carry: jax.lax.scan(iteration, carry, (keys, eta))
    )((theta, adam.init(theta)))

    return jax.tree_util.tree_map(np.asarray, theta), np.asarray(history)


###############################################################################
# Internal machinery
###############################################################################


def samples_of(demonstrations, N, command):
    """Every recorded state with the ``N`` values of the ``command`` input that follow, ``(S, n)`` and ``(S, N, m)``; the last input is held past the end."""
    X = []
    U = []
    for traj in demonstrations:
        # The final state has no input of its own
        x = traj.x.T[:-1]
        u = traj.u.T[:-1, command]
        k = np.arange(len(u))[:, None] + np.arange(N)
        X.append(x)
        U.append(u[np.minimum(k, len(u) - 1)])

    return np.concatenate(X), np.concatenate(U)


def require_method(method):
    """Refuse a method that names no model."""
    if method not in MODELS:
        raise ValueError(f"method must be one of {sorted(MODELS)}, got {method!r}")


def require_common_period(demonstrations) -> float:
    """The sampling period of the demonstrations; refuses none, an empty run, or several periods."""
    if len(demonstrations) == 0:
        raise ValueError("imitation learning needs at least one demonstration")
    if min(len(traj.t) for traj in demonstrations) < 2:
        raise ValueError("a demonstration needs at least two samples")
    steps = np.concatenate([np.diff(traj.t) for traj in demonstrations])
    if not np.allclose(steps, steps[0]):
        raise ValueError("the demonstrations must be sampled at one common period")

    return float(steps[0])


def require_iterations(n_iterations):
    """Refuse a training with no iteration."""
    if n_iterations < 1:
        raise ValueError(f"n_iterations must be at least 1, got {n_iterations}")
