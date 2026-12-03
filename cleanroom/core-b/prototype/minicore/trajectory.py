"""The trajectory: the sampled evolution ``(t, x, u)`` of a run, and the signals it recorded."""

from dataclasses import dataclass, field

import numpy as np


@dataclass(frozen=True)
class Trajectory:
    """``t (N,)``, ``x (n, N)``, ``u (m, N)``, named signals ``(dim, N)``, and each subsystem's state slice."""

    t: np.ndarray
    x: np.ndarray
    u: np.ndarray
    signals: dict = field(default_factory=dict)
    index: dict = field(default_factory=dict)

    def of(self, path):
        """The trajectory of one subsystem, ``"plant"`` or ``"plant/car"``: its state slice and its input."""
        sl = self.index[path]
        nested = {
            key[len(path) + 1 :]: (s.start - sl.start, s.stop - sl.start)
            for key, s in self.index.items()
            if key.startswith(path + "/")
        }
        nested = {key: slice(a, b) for key, (a, b) in nested.items()}
        signals = {
            name[len(path) + 1 :]: value
            for name, value in self.signals.items()
            if name.startswith(path + "/")
        }
        return Trajectory(self.t, self.x[sl], self.signals[f"{path}:u"], signals, nested)

    def signal(self, name):
        return self.signals[name]

    def at(self, t):
        return np.array([np.interp(t, self.t, row) for row in self.x])
