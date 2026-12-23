"""Models of an expert's input sequence given the state: least-squares regression and denoising diffusion."""

from minilink.blocks.neural import MLP
from minilink.core.backends import array_module, require_jax, require_jax_numpy
from minilink.learning.reinforcement_learning.policy import unit_normal

###############################################################################
# Public API
###############################################################################


class Regression:
    """
    Behavior cloning: the mean of the expert's sequence given the features, ``â = E[a | z]``.

    ``a`` is a normalized input sequence, flat, and ``z`` the features of the
    state. Where the expert has two answers, the mean is neither of them.
    """

    is_random = False

    def __init__(self, z_dim, a_dim, *, hidden=(64, 64), seed=0):
        self.mlp = MLP(z_dim, a_dim, hidden=hidden, activation="relu", seed=seed)

    def init(self):
        """The network's initial weights."""
        return self.mlp.params

    def loss(self, theta, z, a, key):
        """The squared error of one sample."""
        jnp = require_jax_numpy()

        a_hat = self.mlp.h(None, z, params=theta)

        # L = ‖a − â‖² / dim a
        L = jnp.mean((a - a_hat) ** 2)

        return L

    def sample(self, theta, z, key):
        """The mean sequence; no draw, so ``key`` is unread."""
        a_hat = self.mlp.h(None, z, params=theta)

        return a_hat


class Diffusion:
    """
    Denoising diffusion: a draw of the expert's sequence given the features, ``a ~ p(a | z)``.

    A sequence is mixed with Gaussian noise at an angle ``φ``, from the clean
    sequence at ``φ = 0`` to pure noise at ``φ = π/2``::

        a_φ = cos φ a + sin φ ε,   ε ~ N(0, I)

    The denoiser ``D(a_φ, z, φ)`` learns the mean of the clean sequence given
    the noisy one. A draw starts from noise and moves ``φ`` to zero in
    ``n_denoise`` steps, so it ends on one of the expert's answers.
    """

    is_random = True

    def __init__(self, z_dim, a_dim, *, hidden=(64, 64), n_denoise=10, seed=0):
        self.a_dim = int(a_dim)
        self.n_denoise = int(n_denoise)
        self.mlp = MLP(
            a_dim + z_dim + 2, a_dim, hidden=hidden, activation="relu", seed=seed
        )

    def init(self):
        """The network's initial weights."""
        return self.mlp.params

    def denoiser(self, theta, a_phi, z, phi):
        """The estimate of the clean sequence behind ``a_phi``."""
        xp = array_module(a_phi, z)

        level = xp.stack([xp.cos(phi), xp.sin(phi)])

        # D(a_φ, z, φ) = MLP([a_φ, z, cos φ, sin φ])
        a_hat = self.mlp.h(None, xp.concatenate([a_phi, z, level]), params=theta)

        return a_hat

    def loss(self, theta, z, a, key):
        """The squared error of one denoised sample, at a random angle and noise."""
        jax, jnp = require_jax(), require_jax_numpy()

        # φ ~ U(0, π/2), ε ~ N(0, I)
        key_phi, key_eps = jax.random.split(key)
        phi = jax.random.uniform(key_phi, maxval=0.5 * jnp.pi)
        eps = jax.random.normal(key_eps, a.shape)

        # a_φ = cos φ a + sin φ ε
        a_phi = jnp.cos(phi) * a + jnp.sin(phi) * eps

        # L = ‖a − D(a_φ, z, φ)‖² / dim a
        a_hat = self.denoiser(theta, a_phi, z, phi)
        L = jnp.mean((a - a_hat) ** 2)

        return L

    def sample(self, theta, z, key):
        """The draw at ``key``: a pure function of its arguments."""
        a = self.path(theta, z, key)[-1]

        return a

    def path(self, theta, z, key):
        """The draw at ``key`` from the noise to the sequence: ``a_φ`` at the :meth:`angles`, ``(n_denoise + 1, dim a)``."""
        xp = array_module(z, key.seed, key.k)

        # Pure noise at φ = π/2
        phis = self.angles(xp)
        a = unit_normal(key, (self.a_dim,))
        path = [a]

        for phi, phi_next in zip(phis[:-1], phis[1:]):
            # The same pair mixed at the next angle: a = cos φ' â + sin φ' ε̂
            a_hat, eps_hat = self.split(theta, a, z, phi)
            a = xp.cos(phi_next) * a_hat + xp.sin(phi_next) * eps_hat
            path.append(a)

        return xp.stack(path)

    def angles(self, xp):
        """The noise angles of a draw, from ``π/2`` to ``0``, in the array library ``xp``."""
        return xp.linspace(0.5 * xp.pi, 0.0, self.n_denoise + 1)

    def split(self, theta, a_phi, z, phi):
        """The clean sequence and the noise that the denoiser sees in ``a_phi``: ``a_φ = cos φ â + sin φ ε̂``."""
        xp = array_module(a_phi, z)

        a_hat = xp.clip(self.denoiser(theta, a_phi, z, phi), -1.0, 1.0)
        eps_hat = (a_phi - xp.cos(phi) * a_hat) / xp.sin(phi)

        return a_hat, eps_hat

    def velocity(self, theta, a_phi, z, phi):
        """The denoising field ``da/dφ``, which a draw follows as ``φ`` falls to zero."""
        xp = array_module(a_phi, z)

        # da/dφ = −sin φ â + cos φ ε̂
        a_hat, eps_hat = self.split(theta, a_phi, z, phi)
        da = -xp.sin(phi) * a_hat + xp.cos(phi) * eps_hat

        return da
