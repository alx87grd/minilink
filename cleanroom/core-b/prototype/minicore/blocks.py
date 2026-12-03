"""The standard blocks the requirement scripts build: noise, saturation, gain, demultiplexer."""

import numpy as np

# The library's counter-based normal draws and the intensity's root, outside the prototype's pages
from minilink.blocks.sources import as_intensity, intensity_root
from minilink.core.distributions import sample_index, standard_normal

from .system import System, array_module  # noqa: F401


class WhiteNoise(System):
    """White noise of intensity ``psd`` held over each ``sample_period``: ``w(t) = (W/Δ)^{1/2} ε_k`` on ``[kΔ, (k+1)Δ)``.

    A pure function of ``t`` and the seed: ``ε_k`` is drawn at the counter key ``(seed, k)``.
    """

    def __init__(self, dim=1, psd=1.0, sample_period=0.01, seed=0):
        super().__init__()
        self.dim = dim
        self.params = {"seed": seed, "sample_period": float(sample_period), "psd": as_intensity(psd, dim)}
        self.add_output_port("y", dim=dim, function=self.h, dependencies=())

    def h(self, x, u, t=0.0, params=None):
        params = self.params if params is None else params


        seed = params["seed"]
        W = params["psd"]
        period = params["sample_period"]
        p = self.dim

        k = sample_index(t, period)

        # Σ = W / Δ, w_k = Σ^{1/2} ε_k
        Sigma = W / period
        L = intensity_root(Sigma, p)
        w = L @ standard_normal(seed, k, p)

        return w


class Saturation(System):
    """``y = clip(u, lower, upper)``."""

    def __init__(self, lower=-1.0, upper=1.0, dim=1):
        super().__init__()
        self.params = {"lower": np.array(lower, dtype=float), "upper": np.array(upper, dtype=float)}
        self.add_input_port("u", dim=dim)
        self.add_output_port("y", dim=dim, function=self.h)

    def h(self, x, u, t=0.0, params=None):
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
        K = np.atleast_2d(np.asarray(K, dtype=float))
        self.params = {"K": K}
        self.add_input_port("u", dim=K.shape[1])
        self.add_output_port("y", dim=K.shape[0], function=self.h)

    def h(self, x, u, t=0.0, params=None):
        params = self.params if params is None else params

        K = params["K"]

        y = K @ u

        return y


class Demux(System):
    """One vector in, its consecutive slices out, each port named by its slice (``u[0]``, ``y[0:3]``)."""

    def __init__(self, dims=(1, 1), port="u"):
        super().__init__()
        self.add_input_port(port, dim=sum(dims))
        start = 0
        for d in dims:
            name = f"{port}[{start}]" if d == 1 else f"{port}[{start}:{start + d}]"
            self.add_output_port(name, dim=d, function=self.slice_of(slice(start, start + d)))
            start += d

    def slice_of(self, sl):
        def compute(x, u, t=0.0, params=None):
            return u[sl]

        return compute
