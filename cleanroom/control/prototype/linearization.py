"""Jacobians and the linear model at an operating point: the boundary every linear verb reads."""

import numpy as np

from minilink.core.compile.compiler import compile, compile_auto
from minilink.core.params import float_leaves
from minilink.core.roles import command_port
from minilink.dynamics.abstraction.state_space import (
    LinearizedSystem,
    OperatingPoint,
    StateSpaceSystem,
)

###############################################################################
# Public API
###############################################################################


def jacobian(
    sys,
    of="f",
    wrt="x",
    x_bar=None,
    u_bar=None,
    *,
    t=0.0,
    params=None,
    method="auto",
    eps=1e-6,
):
    """The Jacobian of ``f``, ``h`` or an output port with respect to ``x``, ``u``, an input port, or ``params``.

    The point defaults to the nominal state and input. The derivative is the compiled
    system's own: exact under JAX (``method="jax"``, or ``"auto"`` when the system
    traces), central differences on NumPy (``method="fd"``). With ``wrt="params"`` the
    result is a tree shaped like the parameters, one ``∂f/∂p`` array per leaf.
    """
    x_bar, u_bar = point_of(sys, x_bar, u_bar)
    params = (
        sys.realize(None) if params is None else params
    )  # random blocks at their mean
    evaluator = compiled(sys, method)

    # ∂(of)/∂(wrt) at (x̄, ū, t, p)
    J = evaluator.jacobian(
        "y" if of == "h" else of, wrt, x_bar, u_bar, t, params, eps=eps
    )

    return float_leaves(J)


def linearize(
    sys, x_bar=None, u_bar=None, *, t=0.0, params=None, method="auto", eps=1e-6
):
    """The linear model of ``sys`` at ``(x̄, ū)``: a ``LinearizedSystem`` holding ``A, B, C, D`` and the point.

    A model that already holds constant matrices is read as it is.
    """
    x_bar, u_bar = point_of(sys, x_bar, u_bar)

    # A linear model's own matrices
    if isinstance(sys, StateSpaceSystem):
        return model_as_is(sys, x_bar, u_bar, t, params)

    # A = ∂f/∂x, B = ∂f/∂u, C = ∂h/∂x, D = ∂h/∂u at the point
    options = dict(t=t, params=params, method=method, eps=eps)
    A = jacobian(sys, "f", "x", x_bar, u_bar, **options)
    B = np.zeros((sys.n, sys.m))
    C = np.zeros((0, sys.n))
    D = np.zeros((0, sys.m))
    if sys.m > 0:
        B = jacobian(sys, "f", "u", x_bar, u_bar, **options)
    if "y" in sys.outputs:
        C = jacobian(sys, "h", "x", x_bar, u_bar, **options)
        D = jacobian(sys, "h", "u", x_bar, u_bar, **options) if sys.m > 0 else D

    # The drift and the output at the point
    evaluator = sys.compile()
    dx_bar = evaluator.f(x_bar, u_bar, t, params)
    y_bar = evaluator.outputs(x_bar, u_bar, t, params).get("y", np.zeros(0))

    return LinearizedSystem(
        A, B, C, D, x_bar=x_bar, u_bar=u_bar, y_bar=y_bar, dx_bar=dx_bar
    )


###############################################################################
# Internal machinery
###############################################################################


def command_model(sys, x_bar, u_bar):
    """The linear model from the command input alone (a disturbance or a noise port left out)."""
    if isinstance(sys, OperatingPoint):
        return sys
    full = linearize(sys, x_bar, None)
    port = command_port(sys)
    if len(sys.inputs) == 1:
        return full if u_bar is None else linearize(sys, x_bar, u_bar)

    # The command's columns of B and D, the other inputs at their nominal values
    rows = port_slice(sys, port)
    u_cmd = full.u_bar[rows] if u_bar is None else np.asarray(u_bar, dtype=float)

    return LinearizedSystem(
        full.A(),
        full.B()[:, rows],
        full.C(),
        full.D()[:, rows],
        x_bar=full.x_bar,
        u_bar=u_cmd,
        y_bar=full.y_bar,
        dx_bar=full.params["dx_bar"],
    )


def compiled(sys, method):
    """The compiled system the derivative is read from: JAX when it traces (``"auto"``), else as named."""
    if method == "auto":
        return compile_auto(sys)[1]
    return compile(sys, backend="jax" if method == "jax" else "numpy")


def point_of(sys, x_bar, u_bar):
    """The operating point: the nominal state and input unless given."""
    x_bar = np.asarray(sys.state.nominal_value if x_bar is None else x_bar, dtype=float)
    u_bar = np.asarray(sys.u_nominal if u_bar is None else u_bar, dtype=float)
    return x_bar.reshape(-1), u_bar.reshape(-1)


def model_as_is(sys, x_bar, u_bar, t, params):
    """A state-space model's matrices, at its own point or at the one given."""
    A = np.atleast_2d(sys.A(t, params))
    B = np.atleast_2d(sys.B(t, params))
    C = np.atleast_2d(sys.C(t, params))
    D = np.atleast_2d(sys.D(t, params))
    if isinstance(sys, OperatingPoint):
        return sys
    return LinearizedSystem(
        A,
        B,
        C,
        D,
        x_bar=x_bar,
        u_bar=u_bar,
        y_bar=C @ x_bar + D @ u_bar,
        dx_bar=A @ x_bar + B @ u_bar,
    )


def port_slice(sys, wrt):
    """The rows of the stacked input ``u`` that the input port ``wrt`` holds."""
    start = 0
    for port_id, port in sys.inputs.items():
        if port_id == wrt:
            return slice(start, start + port.dim)
        start += port.dim
    raise ValueError(
        f"{sys.name} has no input {wrt!r}; its inputs are {list(sys.inputs)}."
    )
