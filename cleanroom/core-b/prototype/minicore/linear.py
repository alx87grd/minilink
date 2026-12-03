"""The linearization of any system about an operating point: ``δẋ = A δx + B δu``, ``δy = C δx + D δu``."""

import numpy as np

from .compile import compile_system, jacobian


class StateSpace:
    """The matrices ``A, B, C, D`` about ``(x̄, ū)``."""

    def __init__(self, A, B, C, D, x_bar, u_bar):
        self.matrices = (A, B, C, D)
        self.x_bar = x_bar
        self.u_bar = u_bar

    def A(self):
        return self.matrices[0]

    def B(self):
        return self.matrices[1]

    def C(self):
        return self.matrices[2]

    def D(self):
        return self.matrices[3]

    def poles(self):
        return np.linalg.eigvals(self.A())

    def frequency_response(self, s):
        A, B, C, D = self.matrices
        n = A.shape[0]
        return C @ np.linalg.solve(s * np.eye(n) - A, B) + D


def linearize(sys, x_bar=None, u_bar=None, method="auto"):
    compiled = compile_system(sys)
    x_bar = np.array(sys.x0 if x_bar is None else x_bar, dtype=float)
    u_bar = np.array(compiled.u_nominal if u_bar is None else u_bar, dtype=float)

    A = jacobian(compiled, "f", "x", x_bar, u_bar, method=method)
    B = jacobian(compiled, "f", "u", x_bar, u_bar, method=method)
    C = jacobian(compiled, "h", "x", x_bar, u_bar, method=method)
    D = jacobian(compiled, "h", "u", x_bar, u_bar, method=method)

    return StateSpace(A, B, C, D, x_bar, u_bar)
