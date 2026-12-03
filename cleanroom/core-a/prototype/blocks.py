"""Standard blocks: each a leaf with its equation in its own body."""

import numpy as np

from prototype.abstraction import LinearSystem
from prototype.backends import array_module
from prototype.system import System

###############################################################################
# Public API
###############################################################################


class Saturation(System):
    """``y = clip(u, lower, upper)``."""

    def __init__(self, lower, upper):
        super().__init__()
        self.params = {"lower": np.atleast_1d(np.asarray(lower, float)),
                       "upper": np.atleast_1d(np.asarray(upper, float))}
        dim = self.params["lower"].size
        self.add_input_port("u", dim)
        self.add_output_port("y", dim, function=self.saturate)

    def saturate(self, x, u, t=0.0, params=None):
        params = self.params if params is None else params
        xp = array_module(u)

        lower = params["lower"]
        upper = params["upper"]

        y = xp.clip(u, lower, upper)

        return y


class Gain(System):
    """``y = K u``."""

    def __init__(self, K):
        super().__init__()
        self.params = {"K": np.atleast_2d(np.asarray(K, float))}
        K = self.params["K"]
        self.add_input_port("u", K.shape[1])
        self.add_output_port("y", K.shape[0], function=self.gain)

    def gain(self, x, u, t=0.0, params=None):
        params = self.params if params is None else params

        K = params["K"]

        y = K @ u

        return y


class Demux(System):
    """One input split into consecutive pieces, each an output named by its slice (``u[0]``, ``y[0:3]``)."""

    def __init__(self, dims, port="u"):
        super().__init__()
        self.add_input_port(port, sum(dims))
        start = 0
        for dim in dims:
            part = slice(start, start + dim)
            id = f"{port}[{start}]" if dim == 1 else f"{port}[{start}:{start + dim}]"
            self.add_output_port(id, dim, function=lambda x, u, t=0.0, params=None, part=part: u[part])
            start += dim


class TransferFunction(LinearSystem):
    """``Y(s) / U(s) = (b₀ sⁿ + … + bₙ) / (sⁿ + a₁ sⁿ⁻¹ + … + aₙ)``, in controllable canonical form."""

    def __init__(self, numerator, denominator):
        den = np.atleast_1d(np.asarray(denominator, float))
        num = np.atleast_1d(np.asarray(numerator, float))
        n = den.size - 1

        # Monic denominator, numerator padded to its degree
        a = den / den[0]
        b = np.concatenate([np.zeros(n + 1 - num.size), num]) / den[0]

        # ẋ = A x + B u with the last row −[aₙ … a₁]; y = (bᵢ − aᵢ b₀) x + b₀ u
        A = np.zeros((n, n))
        A[:-1, 1:] = np.eye(n - 1)
        A[-1, :] = -a[:0:-1]
        B = np.zeros((n, 1))
        B[-1, 0] = 1.0
        C = (b[:0:-1] - a[:0:-1] * b[0])[None, :]
        D = np.array([[b[0]]])

        super().__init__(A, B, C, D)
        self.numerator = num
        self.denominator = den


class WhiteNoise(System):
    """``w_k ~ N(0, psd / Δ)``, held over ``[kΔ, (k+1)Δ)``: the draw of tick ``k`` a function of ``(seed, k)``."""

    is_random = True

    def __init__(self, dim=1, psd=1.0, sample_period=0.01, seed=0):
        super().__init__()
        self.params = {"psd": np.broadcast_to(np.asarray(psd, float), (dim,)).copy(), "seed": int(seed)}
        self.sample_period = float(sample_period)
        self.solver_info = {"sample_period": self.sample_period}
        self.add_output_port("y", dim, function=self.noise, dependencies=())

    def noise(self, x, u, t=0.0, params=None):
        params = self.params if params is None else params

        psd = params["psd"]
        seed = params["seed"]
        delta = self.sample_period

        k = int(np.floor(t / delta + 1e-9))
        z = np.random.default_rng([seed, k]).standard_normal(psd.size)

        # w_k = √(psd / Δ) z_k
        w = np.sqrt(psd / delta) * z

        return w

    def realize(self, key):
        return {**self.params, "seed": int(key)}
