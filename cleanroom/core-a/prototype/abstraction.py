"""The pages a model is written on: the mechanical page ``H q̈ = τ − C q̇ − g − d``, and linear systems."""

import numpy as np

from prototype.backends import array_module
from prototype.system import DynamicSystem

###############################################################################
# Public API
###############################################################################


class MechanicalSystem(DynamicSystem):
    """``H(q) q̈ + C(q, q̇) q̇ + g(q) + d(q, q̇) = τ``, on the state ``x = [q; q̇]``.

    The plant writes ``H``, ``C`` and ``g``; ``B`` (the actuation map),
    ``d`` (the dissipation) and ``generalized_force`` (``τ = B u``) have
    defaults.
    """

    def __init__(self, dof, actuators=None):
        actuators = dof if actuators is None else actuators
        super().__init__(2 * dof, input_dim=actuators)
        self.dof = dof

    def f(self, x, u, t=0.0, params=None):
        params = self.params if params is None else params
        xp = array_module(x)

        dof = self.dof

        q = x[:dof]
        dq = x[dof:]
        H = self.H(q, params)
        C = self.C(q, dq, params)
        g = self.g(q, params)
        d = self.d(q, dq, u, t, params)
        tau = self.generalized_force(q, dq, u, t, params)

        # H q̈ = τ − C q̇ − g − d
        ddq = xp.linalg.solve(H, tau - C @ dq - g - d)
        dx = xp.concatenate([dq, ddq])

        return dx

    def B(self, q, params=None):
        xp = array_module(q)
        return xp.eye(self.dof, self.inputs["u"].dim)

    def d(self, q, dq, u=None, t=0.0, params=None):
        xp = array_module(q)
        return xp.zeros(self.dof)

    def generalized_force(self, q, dq, u, t=0.0, params=None):
        B = self.B(q, params)

        tau = B @ u

        return tau

    def q2x(self, q, dq):
        return np.concatenate([q, dq])

    def x2q(self, x):
        return x[: self.dof], x[self.dof :]


class LinearSystem(DynamicSystem):
    """``ẋ = A x + B u``, ``y = C x + D u``, in deviations about the point ``(x̄, ū)``."""

    def __init__(self, A, B, C, D, x_bar=None, u_bar=None):
        A, B, C, D = (np.atleast_2d(np.asarray(M, float)) for M in (A, B, C, D))
        super().__init__(A.shape[0], input_dim=B.shape[1], output_dim=C.shape[0])
        self.params = {"A": A, "B": B, "C": C, "D": D}
        self.x_bar = x_bar
        self.u_bar = u_bar
        if np.any(D):
            self.outputs["y"].dependencies = "all"

    def f(self, x, u, t=0.0, params=None):
        params = self.params if params is None else params

        A = params["A"]
        B = params["B"]

        dx = A @ x + B @ u

        return dx

    def h(self, x, u, t=0.0, params=None):
        params = self.params if params is None else params

        C = params["C"]
        D = params["D"]

        y = C @ x + D @ u

        return y

    def A(self):
        return self.params["A"]

    def B(self):
        return self.params["B"]

    def C(self):
        return self.params["C"]

    def D(self):
        return self.params["D"]

    def __str__(self):
        return "\n".join(f"{name} =\n{np.array2string(self.params[name], precision=4)}" for name in "ABCD")


def linearize(sys, x_bar=None, u_bar=None, method="auto", eps=1e-6):
    """The linear model of ``sys`` about ``(x̄, ū)``: the four Jacobians of ``F`` and of its output ``y``."""
    compiled = sys.compile()
    x_bar = compiled.x0 if x_bar is None else np.asarray(x_bar, float)
    u_bar = compiled.u_nominal if u_bar is None else np.asarray(u_bar, float)
    output = "y" if "y" in sys.outputs else "h"

    # A = ∂f/∂x, B = ∂f/∂u, C = ∂h/∂x, D = ∂h/∂u at (x̄, ū)
    A = compiled.jacobian("f", "x", x_bar, u_bar, method=method, eps=eps)
    B = compiled.jacobian("f", "u", x_bar, u_bar, method=method, eps=eps)
    C = compiled.jacobian(output, "x", x_bar, u_bar, method=method, eps=eps)
    D = compiled.jacobian(output, "u", x_bar, u_bar, method=method, eps=eps)

    return LinearSystem(A, B, C, D, x_bar, u_bar)
