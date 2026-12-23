"""The controller of a sequence model: predict an input sequence, apply its first inputs, predict again."""

from minilink.core.backends import array_module
from minilink.core.discrete.sampled_diagram import SampledDiagramSystem
from minilink.core.discrete.step_system import StepSystem
from minilink.core.distributions import CounterKey, child_seed, sample_index
from minilink.core.system import System

###############################################################################
# Public API
###############################################################################


class SequencePolicy(SampledDiagramSystem):
    """
    A receding-horizon law on a sequence model, ``U ~ π_θ(U | x)``.

    Two blocks on two clocks. Every ``M dt`` seconds, ``M = n_applied``, the
    ``predictor`` gives a sequence ``U = [u_0, …, u_{N−1}]`` from the measured
    state ``y``. Every ``dt`` the ``follower`` applies its next input:
    ``u_0 … u_{M−1}``, open loop, until the next sequence. The sequence is held
    between two predictions.

    Parameters
    ----------
    actor : NeuralPolicy
        The maps between the plant and the network: the features ``z(x)``, and
        the normalized input ``a`` of ``u = u_mid + u_half a``.
    model : Regression or Diffusion
        The sequence model, on ``N m`` normalized inputs.
    theta : dict
        The model's weights.
    n_steps, n_applied : int
        The sequence's length ``N`` and the number ``M ≤ N`` applied.
    dt : float
        The time between two inputs of the sequence [s].
    seed : int
        The seed of the draws.
    """

    def __init__(self, actor, model, theta, *, n_steps, n_applied, dt, seed=0):
        require_applied_steps(n_applied, n_steps)
        super().__init__()
        self.name = "SequencePolicy"

        # The blocks: the predictor on the slow clock, the follower on the fast one
        period = n_applied * dt
        self.predictor = SequencePredictor(
            actor, model, theta, n_steps=n_steps, sample_period=period, seed=seed
        )
        self.follower = SequenceFollower(
            actor.outputs["u"], n_steps=n_steps, n_applied=n_applied
        )
        self.add_subsystem(self.predictor % period, "predictor")
        self.add_subsystem(self.follower % dt, "follower")

        # The wiring: the state in, the sequence between the blocks, the input out
        y = self.predictor.inputs["y"]
        self.add_input_port("y", dim=y.dim, labels=y.labels, units=y.units)
        self.connect("input", "y", "predictor", "y")
        self.connect("predictor", "U", "follower", "U")
        u = self.follower.outputs["u"]
        self.connect_new_output_port(
            "follower",
            "u",
            "u",
            labels=u.labels,
            units=u.units,
            lower=u.lower,
            upper=u.upper,
        )


class SequencePredictor(System):
    """
    The sequence of inputs that a model gives at the measured state, ``U ~ π_θ(U | y)``.

    A static law: prediction ``k``, at ``t = k sample_period``, draws at the
    counter key ``(seed, k)``. ``U`` is flat, the ``m`` inputs of a step after
    those of the step before.
    """

    def __init__(self, actor, model, theta, *, n_steps, sample_period, seed=0):
        super().__init__()

        # Structure: the model, its length and its clock
        self.actor = actor
        self.model = model
        self.n_steps = int(n_steps)
        self.sample_period = float(sample_period)
        self.is_random = model.is_random

        # Parameters: the weights and the seed of the draws
        self.params = {"theta": theta, "seed": int(seed)}

        # Ports: the measured state in, the sequence out
        x = actor.inputs["x"]
        m = actor.outputs["u"].dim
        self.add_input_port("y", dim=x.dim, labels=x.labels, units=x.units)
        self.add_output_port(
            "U", dim=n_steps * m, function=self.predict, dependencies=("y",)
        )

    def predict(self, x, u, t=0.0, params=None):
        """The sequence at the state ``y`` read on the input, flat."""
        params = self.params if params is None else params

        theta = params["theta"]
        seed = params["seed"]

        k = sample_index(t, self.sample_period)
        z = self.actor.observe(u)

        # a ~ π_θ(a | z), the normalized sequence
        a = self.model.sample(theta, z, CounterKey(seed, k))
        U = self.inputs_of(a).reshape(-1)

        return U

    def inputs_of(self, a):
        """The inputs of flat normalized sequences, ``(…, N m)`` to ``(…, N, m)``, within their bounds."""
        xp = array_module(a)

        N = self.n_steps
        u_mid = self.actor.u_mid
        u_half = self.actor.u_half

        a = xp.reshape(a, (*a.shape[:-1], N, -1))

        # U = u_mid + u_half a, a kept in [−1, 1]
        U = u_mid + u_half * xp.clip(a, -1.0, 1.0)

        return U

    def realize(self, key):
        """The params of one realization: a fresh seed under ``key``; ``None`` keeps the block's own, a sequence model has no mean to return."""
        seed = self.params["seed"] if key is None else child_seed(key, "seed")

        return dict(self.params, seed=seed)


class SequenceFollower(StepSystem):
    """The inputs of a sequence applied in order, ``u = U[j]``; the state is the index ``j``, back to 0 after ``n_applied`` inputs."""

    def __init__(self, u, *, n_steps, n_applied):
        super().__init__(state_dim=1)
        self.state.labels = ["j"]

        # Structure: the sequence's length and the number of inputs applied
        self.n_steps = int(n_steps)
        self.n_applied = int(n_applied)

        # Ports: the sequence in, the input out, as the port ``u`` of the plant
        self.add_input_port("U", dim=n_steps * u.dim)
        self.add_output_port(
            "u",
            dim=u.dim,
            function=self.ctl,
            dependencies=("U",),
            labels=u.labels,
            units=u.units,
            lower=u.lower,
            upper=u.upper,
        )

    def step(self, x, u, k=0, params=None):
        """The index of the next input: ``j_{k+1} = (j_k + 1) mod M``."""
        M = self.n_applied

        x_next = (x + 1) % M

        return x_next

    def ctl(self, x, u, k=0, params=None):
        """The input ``j`` of the sequence."""
        N = self.n_steps

        j = array_module(x, u).asarray(x[0], dtype=int)
        U = u.reshape(N, -1)
        u_j = U[j]

        return u_j


###############################################################################
# Internal machinery
###############################################################################


def require_applied_steps(n_applied, n_steps):
    """Refuse a number of applied inputs outside ``1 … n_steps``."""
    if not 1 <= n_applied <= n_steps:
        raise ValueError(
            f"n_applied must be between 1 and n_steps={n_steps}, got {n_applied}"
        )
