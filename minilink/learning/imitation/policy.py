"""The controller of a sequence model: draw an input sequence, apply its first inputs, draw again."""

from minilink.core.backends import array_module
from minilink.core.discrete.step_system import StepSystem
from minilink.core.distributions import CounterKey, child_seed

###############################################################################
# Public API
###############################################################################


class SequencePolicy(StepSystem):
    """
    A receding-horizon law on a sequence model, ``U ~ π_θ(U | x)``.

    Every ``M = n_applied`` ticks it draws a sequence ``U = [u_0, …, u_{N−1}]``
    from the measured state, and applies ``u_0 … u_{M−1}``, open loop, until
    the next draw. The state is the sequence held between two draws. Its clock
    is given by ``policy % dt``.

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
    seed : int
        The seed of the draws.
    """

    def __init__(self, actor, model, theta, *, n_steps, n_applied, seed=0):
        require_applied_steps(n_applied, n_steps)
        n = actor.inputs["x"].dim
        m = actor.outputs["u"].dim
        super().__init__(state_dim=n_steps * m)

        # Structure: the model and the receding horizon
        self.actor = actor
        self.model = model
        self.n_steps = int(n_steps)
        self.n_applied = int(n_applied)
        self.is_random = model.is_random

        # Parameters: the weights and the seed of the draws
        self.params = {"theta": theta, "seed": int(seed)}

        # Ports: the measured state in, the input out
        self.add_input_port("y", dim=n)
        self.add_output_port("u", dim=m, function=self.ctl, dependencies="all")

    def step(self, x, u, k=0, params=None):
        """The sequence held until the next tick."""
        return self.sequence(x, u, k, params).reshape(-1)

    def ctl(self, x, u, k=0, params=None):
        """The input of tick ``k``: ``u_k = U[k mod M]``."""
        M = self.n_applied

        U = self.sequence(x, u, k, params)
        j = array_module(x, u, k).asarray(k % M, dtype=int)
        u_k = U[j]

        return u_k

    def sequence(self, x, u, k, params=None):
        """The sequence in use at tick ``k``, shape ``(N, m)``: a new draw every ``M`` ticks, else the one held."""
        params = self.params if params is None else params
        xp = array_module(x, u, k)

        theta = params["theta"]
        seed = params["seed"]
        N = self.n_steps
        M = self.n_applied
        u_mid = self.actor.u_mid
        u_half = self.actor.u_half

        U_held = x.reshape(N, -1)
        z = self.actor.observe(u)

        # U = u_mid + u_half a, a ~ π_θ(a | z), a within its bounds
        a = self.model.sample(theta, z, CounterKey(seed, k)).reshape(N, -1)
        U_new = u_mid + u_half * xp.clip(a, -1.0, 1.0)

        # A new sequence at k = 0, M, 2M, …
        U = xp.where(k % M == 0, U_new, U_held)

        return U

    def realize(self, key):
        """The params of one realization: a fresh seed under ``key``; ``None`` keeps the block's own, a sequence model has no mean to return."""
        seed = self.params["seed"] if key is None else child_seed(key, "seed")

        return dict(self.params, seed=seed)


###############################################################################
# Internal machinery
###############################################################################


def require_applied_steps(n_applied, n_steps):
    """Refuse a number of applied inputs outside ``1 … n_steps``."""
    if not 1 <= n_applied <= n_steps:
        raise ValueError(
            f"n_applied must be between 1 and n_steps={n_steps}, got {n_applied}"
        )
