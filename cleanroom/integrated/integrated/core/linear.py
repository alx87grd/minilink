"""The linear model: ``ẋ = A x + B u``, ``y = C x + D u``, and the model of a system about a point.

Round 2's pick (core 6 (b)): one ``StateSpaceSystem`` base reading its matrices from
``params`` (a subclass writes ``A(t, params)`` for a time-varying or parametric model), and
``LinearizedSystem``, ruling 11's model in the system's own coordinates,

    ẋ = f(x̄, ū) + A (x − x̄) + B (u − ū),    y = h(x̄, ū) + C (x − x̄) + D (u − ū),

with ``deviation_model()``. The step pair is the same with no period. ``LTISystem``,
``DiscreteLTISystem`` and ``ConstantMatrices`` are kept as names only, for the borrowed
analysis and control modules that import them (BORROWED.md).
"""

import numpy as np

from integrated.core.system import DynamicSystem, StepSystem, fastest_time_constant
from minilink.core.backends import array_module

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
        return f"{super().__str__()}\nx̄ = {self.x_bar}\nū = {self.u_bar}"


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


def linearize(sys, x_bar=None, u_bar=None, t=0.0, params=None, *, of=None, wrt=None, method="auto", eps=None):
    """The model of ``sys`` about ``(x̄, ū)``: ``A = ∂f/∂x``, ``B = ∂f/∂u``, ``C = ∂h/∂x``, ``D = ∂h/∂u`` there.

    ``eps`` given means central differences of that step; else forward mode under JAX,
    central differences without it (round 2, the ``eps`` defect, pick (b)). ``of`` picks the
    output port (``y`` by default), ``wrt`` the input columns (a port, or ``[(port, i), …]``).
    """
    compiled = sys.compile()
    x_bar = np.asarray(sys.state.nominal_value if x_bar is None else x_bar, float).reshape(-1)
    x_bar = np.asarray(sys.x0, float) if x_bar.size != sys.n else x_bar
    u_bar = np.asarray(compiled.u_nominal if u_bar is None else u_bar, float).reshape(-1)
    output = of if of is not None else ("y" if "y" in sys.outputs else None)
    columns = input_columns(sys, wrt)
    is_step = compiled.kind != "continuous"

    # A = ∂F/∂x, B = ∂F/∂u at (x̄, ū), F the flow f or the step
    def F(x, u):
        return compiled.step(x, u, 0, params) if is_step else compiled.f(x, u, t, params)

    def Hy(x, u):
        if output is None:
            return x
        return compiled.output(output, x, u, t, params)

    A = jac(lambda z: F(z, u_bar), x_bar, method, eps)
    B = jac(lambda z: F(x_bar, splice(u_bar, columns, z)), u_bar[columns], method, eps)
    C = jac(lambda z: Hy(z, u_bar), x_bar, method, eps)
    D = jac(lambda z: Hy(x_bar, splice(u_bar, columns, z)), u_bar[columns], method, eps)
    A, B, C, D = (np.atleast_2d(np.asarray(M, float)).reshape(rows, cols) for M, rows, cols in
                  ((A, sys.n, sys.n), (B, sys.n, len(columns)), (C, -1, sys.n), (D, -1, len(columns))))

    # The point: F(x̄, ū) (the drift, or the next state), ȳ = h(x̄, ū)
    point = dict(x_bar=x_bar, u_bar=u_bar[columns], y_bar=np.asarray(Hy(x_bar, u_bar), float).reshape(-1))
    name = f"Linearized {sys.name}"
    if is_step:
        model = LinearizedStepSystem(A, B, C, D, x_next_bar=np.asarray(F(x_bar, u_bar), float), name=name, **point)
    else:
        model = LinearizedSystem(A, B, C, D, dx_bar=np.asarray(F(x_bar, u_bar), float), name=name, **point)
    copy_labels(model, sys, columns, output)
    return model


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


def input_columns(sys, wrt):
    """The input columns a model keeps: all, one port's, or ``[(port, i), …]``."""
    if wrt is None:
        return np.arange(sys.m)
    if isinstance(wrt, str):
        part = sys.get_input_port_slice(wrt)
        return np.arange(part.start, part.stop)
    columns = []
    for item in wrt if isinstance(wrt, (list, tuple)) and not isinstance(wrt[0], str) or isinstance(wrt, list) else [wrt]:
        port, i = item if isinstance(item, tuple) else (item, None)
        if isinstance(port, str):
            part = sys.get_input_port_slice(port)
            columns += list(range(part.start, part.stop)) if i is None else [part.start + i]
        else:
            columns.append(int(port))
    return np.asarray(columns, dtype=int)


def splice(u, columns, z):
    xp = array_module(u, z)
    if xp is np:
        out = np.array(u, dtype=float)
        out[columns] = z
        return out
    return xp.asarray(u).at[columns].set(z)


def jac(g, z, method, eps):
    # A real cycle: the compile holds the derivative rule
    from integrated.core.compile import central_difference, derivative

    if np.size(z) == 0:
        return np.zeros((np.size(g(z)), 0))
    if eps is not None or method == "fd":
        return central_difference(g, z, 1e-6 if eps is None else eps)
    return derivative(g, z, method)


def set_input_nominal(model, u_bar):
    if "u" in model.inputs:
        model.inputs["u"].nominal_value = u_bar


def copy_labels(model, sys, columns, output):
    """The system's labels and units on the model: its state, the kept inputs, the output."""
    model.state.labels = list(sys.state.labels)
    model.state.units = list(sys.state.units)
    labels, units = sys.get_all_input_labels_and_units()
    if "u" in model.inputs and len(labels) >= len(columns):
        model.inputs["u"].labels = [labels[i] for i in columns]
        model.inputs["u"].units = [units[i] for i in columns]
    if output is not None and "y" in model.outputs and output in sys.outputs:
        if len(sys.outputs[output].labels) == model.outputs["y"].dim:
            model.outputs["y"].labels = list(sys.outputs[output].labels)
            model.outputs["y"].units = list(sys.outputs[output].units)
    model.x0 = np.asarray(sys.x0, float).copy() if np.size(sys.x0) == model.n else model.x0


def matrices_text(sys):
    return "\n".join(f"{name} =\n{np.array2string(np.asarray(getattr(sys, name)()), precision=4)}" for name in "ABCD")
