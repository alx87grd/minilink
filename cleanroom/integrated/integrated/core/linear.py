"""The linear model: ``ẋ = A x + B u``, ``y = C x + D u``, and the model of a system about a point.

Round 2's pick (core 6 (b)): one ``StateSpaceSystem`` base reading its matrices from
``params`` (a subclass writes ``A(t, params)`` for a time-varying or parametric model), and
``LinearizedSystem``, ruling 11's model in the system's own coordinates,

    ẋ = f(x̄, ū) + A (x − x̄) + B (u − ū),    y = h(x̄, ū) + C (x − x̄) + D (u − ū),

with ``deviation_model()``. The step pair is the same with no period. The verb ``linearize``
is today's (``minilink.analysis.linearization``, borrowed), its derivatives the one compile's. ``LTISystem``,
``DiscreteLTISystem`` and ``ConstantMatrices`` are kept as names only, for the borrowed
analysis and control modules that import them (BORROWED.md).
"""

import numpy as np

from integrated.core.system import DynamicSystem, StepSystem, fastest_time_constant

###############################################################################
# Public API
###############################################################################


class StateSpaceSystem(DynamicSystem):
    """``ẋ = A x + B u``, ``y = C x + D u``: the matrices are ``params`` (``C = I``, ``D = 0`` when omitted)."""

    def __init__(self, A=None, B=None, C=None, D=None, *, state_dim=None, input_dim=None,
                 output_dim=None, feedthrough=None, name=None, declare_ports=True, expose_state=False):
        if A is not None:
            A, B, C, D = completed(A, B, C, D)
            state_dim, input_dim, output_dim = A.shape[0], B.shape[1], C.shape[0]
            feedthrough = bool(np.any(D)) if feedthrough is None else feedthrough
        p = state_dim if output_dim is None else output_dim
        super().__init__(state_dim, input_dim=input_dim if declare_ports else None,
                         output_dim=p if declare_ports else None,
                         y_dependencies=("u",) if feedthrough else ())
        if A is not None:
            self.params = {"A": A, "B": B, "C": C, "D": D}
        if name is not None:
            self.name = name

    def A(self, t=0.0, params=None):
        params = self.params if params is None else params
        return params["A"]

    def B(self, t=0.0, params=None):
        params = self.params if params is None else params
        return params["B"]

    def C(self, t=0.0, params=None):
        params = self.params if params is None else params
        return params["C"] if "C" in params else np.eye(self.n)

    def D(self, t=0.0, params=None):
        params = self.params if params is None else params
        return params["D"] if "D" in params else np.zeros((self.p, self.m))

    @property
    def solver_info(self):
        info = self.own_solver_info
        try:
            info["smallest_time_constant"] = fastest_time_constant(np.linalg.eigvals(np.asarray(self.A(), float)))
        except Exception:  # noqa: BLE001 - a model whose A needs a time or numbers not yet set
            pass
        return info

    @solver_info.setter
    def solver_info(self, value):
        self.own_solver_info = dict(value)

    def f(self, x, u, t=0.0, params=None):
        params = self.params if params is None else params

        A = self.A(t, params)
        B = self.B(t, params)

        dx = A @ x + B @ u

        return dx

    def h(self, x, u, t=0.0, params=None):
        params = self.params if params is None else params

        C = self.C(t, params)
        D = self.D(t, params)

        y = C @ x + D @ u

        return y

    def __str__(self):
        return f"{super().__str__()}\n{matrices_text(self)}"


class LinearizedSystem(StateSpaceSystem):
    """The first-order model of a system about ``(x̄, ū)``, in the system's own coordinates (ruling 11)."""

    def __init__(self, A, B, C, D, *, x_bar, u_bar, y_bar, dx_bar, name=None):
        super().__init__(A, B, C, D, name=name)
        n, m, p = self.n, self.m, self.p
        self.params.update(x_bar=point_component(x_bar, n, "x_bar"), u_bar=point_component(u_bar, m, "u_bar"),
                           y_bar=point_component(y_bar, p, "y_bar"), dx_bar=point_component(dx_bar, n, "dx_bar"))
        self.state.nominal_value = self.params["x_bar"]
        self.x0 = self.params["x_bar"].copy()
        set_input_nominal(self, self.params["u_bar"])

    x_bar = property(lambda self: self.params["x_bar"])
    u_bar = property(lambda self: self.params["u_bar"])
    y_bar = property(lambda self: self.params["y_bar"])

    def f(self, x, u, t=0.0, params=None):
        params = self.params if params is None else params

        A = params["A"]
        B = params["B"]
        x_bar = params["x_bar"]
        u_bar = params["u_bar"]
        dx_bar = params["dx_bar"]

        dx = dx_bar + A @ (x - x_bar) + B @ (u - u_bar)

        return dx

    def h(self, x, u, t=0.0, params=None):
        params = self.params if params is None else params

        C = params["C"]
        D = params["D"]
        x_bar = params["x_bar"]
        u_bar = params["u_bar"]
        y_bar = params["y_bar"]

        y = y_bar + C @ (x - x_bar) + D @ (u - u_bar)

        return y

    def deviation_model(self):
        """``(A, B, C, D)`` in the deviations ``Δx = x − x̄``, ``Δu = u − ū``, ``Δy = y − ȳ``."""
        model = StateSpaceSystem(self.A(), self.B(), self.C(), self.D(), name=f"{self.name} (deviations)")
        model.state.labels = [f"Δ{label}" for label in self.state.labels]
        return model

    def __str__(self):
        return f"{super().__str__()}\n{point_text(self)}"


class DiscreteStateSpaceSystem(StepSystem):
    """``x_{k+1} = A x_k + B u_k``, ``y_k = C x_k + D u_k``: a tick law; ``model % Δ`` puts it on a clock."""

    def __init__(self, A, B, C=None, D=None, *, name=None):
        A, B, C, D = completed(A, B, C, D)
        super().__init__(A.shape[0], input_dim=B.shape[1], output_dim=C.shape[0],
                         y_dependencies=("u",) if np.any(D) else ())
        self.params = {"A": A, "B": B, "C": C, "D": D}
        if name is not None:
            self.name = name

    def A(self, t=0.0, params=None):
        return (self.params if params is None else params)["A"]

    def B(self, t=0.0, params=None):
        return (self.params if params is None else params)["B"]

    def C(self, t=0.0, params=None):
        return (self.params if params is None else params)["C"]

    def D(self, t=0.0, params=None):
        return (self.params if params is None else params)["D"]

    def step(self, x, u, k=0, params=None):
        params = self.params if params is None else params

        A_d = params["A"]
        B_d = params["B"]

        x_next = A_d @ x + B_d @ u

        return x_next

    def h(self, x, u, k=0, params=None):
        params = self.params if params is None else params

        C_d = params["C"]
        D_d = params["D"]

        y = C_d @ x + D_d @ u

        return y


class LinearizedStepSystem(DiscreteStateSpaceSystem):
    """``x_{k+1} = F(x̄, ū) + A_d (x_k − x̄) + B_d (u_k − ū)``: the step twin of :class:`LinearizedSystem`."""

    def __init__(self, A, B, C, D, *, x_bar, u_bar, y_bar, x_next_bar, name=None):
        super().__init__(A, B, C, D, name=name)
        n, m, p = self.n, self.m, self.p
        self.params.update(x_bar=point_component(x_bar, n, "x_bar"), u_bar=point_component(u_bar, m, "u_bar"),
                           y_bar=point_component(y_bar, p, "y_bar"),
                           x_next_bar=point_component(x_next_bar, n, "x_next_bar"))
        self.x0 = self.params["x_bar"].copy()
        set_input_nominal(self, self.params["u_bar"])

    x_bar = property(lambda self: self.params["x_bar"])
    u_bar = property(lambda self: self.params["u_bar"])
    y_bar = property(lambda self: self.params["y_bar"])

    def step(self, x, u, k=0, params=None):
        params = self.params if params is None else params

        A_d = params["A"]
        B_d = params["B"]
        x_bar = params["x_bar"]
        u_bar = params["u_bar"]
        x_next_bar = params["x_next_bar"]

        x_next = x_next_bar + A_d @ (x - x_bar) + B_d @ (u - u_bar)

        return x_next

    def h(self, x, u, k=0, params=None):
        params = self.params if params is None else params

        C_d = params["C"]
        D_d = params["D"]
        x_bar = params["x_bar"]
        u_bar = params["u_bar"]
        y_bar = params["y_bar"]

        y = y_bar + C_d @ (x - x_bar) + D_d @ (u - u_bar)

        return y

    def deviation_model(self):
        return DiscreteStateSpaceSystem(self.A(), self.B(), self.C(), self.D(), name=f"{self.name} (deviations)")

    def __str__(self):
        return f"{super().__str__()}\n  per tick\n{matrices_text(self)}\n{point_text(self)}"


def design_point(model):
    """``(x̄, ū, ȳ)`` of a linearization, the origin of a linear model."""
    if isinstance(model, LINEARIZATIONS):
        return model.x_bar, model.u_bar, model.y_bar
    return np.zeros(model.n), np.zeros(model.m), np.zeros(model.p)


def point_component(value, dim, name):
    """One component of the point as a float vector of length ``dim`` (zeros when ``None``)."""
    if value is None:
        return np.zeros(dim)
    point = np.asarray(value, dtype=float).reshape(-1)
    if point.shape != (dim,):
        raise ValueError(f"{name} must have shape ({dim},), got {point.shape}")
    return point


def require_arrays(**matrices):
    """Refuse a model's matrix method (``sys.A``) given where its matrix (``sys.A()``) goes."""
    for name, matrix in matrices.items():
        if callable(matrix):
            raise TypeError(f"{name} is a method of the model, not its matrix: call it, sys.{name}()")


# The names the borrowed analysis and control modules import (BORROWED.md)
LTISystem = StateSpaceSystem
DiscreteLTISystem = DiscreteStateSpaceSystem
ConstantMatrices = (StateSpaceSystem, DiscreteStateSpaceSystem)
LINEARIZATIONS = (LinearizedSystem, LinearizedStepSystem)
LINEAR_MODELS = (StateSpaceSystem, DiscreteStateSpaceSystem)


###############################################################################
# Internal machinery
###############################################################################


def completed(A, B, C, D):
    A = np.atleast_2d(np.asarray(A, float)) if not hasattr(A, "shape") else A
    B = np.atleast_2d(np.asarray(B, float)) if not hasattr(B, "shape") else B
    n, m = A.shape[0], B.shape[1]
    C = np.eye(n) if C is None else (np.atleast_2d(np.asarray(C, float)) if not hasattr(C, "shape") else C)
    D = np.zeros((C.shape[0], m)) if D is None else (np.atleast_2d(np.asarray(D, float)) if not hasattr(D, "shape") else D)
    if A.shape != (n, n) or B.shape[0] != n or C.shape[1] != n or D.shape != (C.shape[0], m):
        raise ValueError(f"inconsistent shapes A {A.shape}, B {B.shape}, C {C.shape}, D {D.shape}")
    return A, B, C, D


def set_input_nominal(model, u_bar):
    if "u" in model.inputs:
        model.inputs["u"].nominal_value = u_bar


def matrices_text(sys):
    """``A``, ``B``, ``C`` and ``D``, one aligned block each."""
    blocks = []
    for name in "ABCD":
        prefix = f"  {name} = "
        values = np.asarray(getattr(sys, name)(), dtype=float) + 0.0  # -0.0 prints as 0.0
        blocks.append(prefix + np.array2string(values, precision=4, suppress_small=True, prefix=prefix))
    return "\n".join(blocks)


def point_text(sys):
    """The point a linearization carries, one aligned line per vector."""
    lines = []
    for name in ("x_bar", "u_bar", "y_bar", "dx_bar", "x_next_bar"):
        if name in sys.params:
            prefix = f"  {name} = "
            values = np.asarray(sys.params[name], dtype=float) + 0.0
            lines.append(prefix + np.array2string(values, precision=4, suppress_small=True, prefix=prefix))
    return "\n".join(lines)
