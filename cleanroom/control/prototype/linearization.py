"""Jacobians and the linear model at an operating point: the boundary every linear verb reads."""

import numpy as np

from minilink.core.backends import jax_installed, require_jax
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

    ``method="fd"`` takes central differences, ``"jax"`` differentiates the compiled
    system, ``"auto"`` takes JAX when it is installed and the system traces. With
    ``wrt="params"`` the result is a tree shaped like the parameters, one
    ``∂f/∂p`` array per leaf.
    """
    x_bar, u_bar = point_of(sys, x_bar, u_bar)
    params = sys.params if params is None else params

    # The function differentiated, of (x, u, params)
    if method == "auto":
        method = "jax" if jax_installed() and traces(sys) else "fd"
    evaluator = sys.compile(backend="jax" if method == "jax" else "numpy")
    g = function_of(evaluator, of, t)

    # ∂g/∂x, ∂g/∂u (all of it or one port's slice), or ∂g/∂p
    if wrt == "x":
        J = derivative(lambda x: g(x, u_bar, params), x_bar, method, eps)
    elif wrt == "params":
        J = parameter_derivative(lambda p: g(x_bar, u_bar, p), params, method, eps)
    else:
        rows = input_slice(sys, wrt)
        J = derivative(
            lambda v: g(x_bar, with_slice(u_bar, rows, v), params),
            u_bar[rows],
            method,
            eps,
        )

    return J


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
    B = jacobian(sys, "f", "u", x_bar, u_bar, **options)
    C = np.zeros((0, sys.n))
    D = np.zeros((0, sys.m))
    if "y" in sys.outputs:
        C = jacobian(sys, "h", "x", x_bar, u_bar, **options)
        D = jacobian(sys, "h", "u", x_bar, u_bar, **options)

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


def traces(sys):
    """Whether the system compiles and runs on JAX."""
    try:
        evaluator = sys.compile(backend="jax")
        evaluator.f(
            np.asarray(sys.x0, dtype=float), np.asarray(sys.u_nominal, dtype=float)
        )
    except Exception:
        return False
    return True


def function_of(evaluator, of, t):
    """``f``, ``h`` or one output port of the compiled system, as a function of ``(x, u, params)``."""
    if of == "f":
        return lambda x, u, p: evaluator.f(x, u, t, p)
    port = "y" if of == "h" else of
    return lambda x, u, p: evaluator.outputs(x, u, t, p)[port]


def input_slice(sys, wrt):
    """The rows of ``u`` that ``wrt`` names: all of it (``"u"``), or one input port's."""
    if wrt == "u":
        return slice(0, sys.m)
    return port_slice(sys, wrt)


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


def with_slice(u, rows, v):
    """``u`` with the rows ``rows`` replaced by ``v``, on either backend."""
    if type(v).__module__.startswith("jax"):
        return require_jax().numpy.asarray(u).at[rows].set(v)
    u = np.array(u, dtype=float)
    u[rows] = v
    return u


def derivative(g, z, method, eps):
    """``∂g/∂z`` at ``z``: central differences, or forward-mode JAX."""
    if method == "jax":
        jax = require_jax()
        return np.asarray(jax.jacfwd(g)(jax.numpy.asarray(z)))

    # (g(z + ε eᵢ) − g(z − ε eᵢ)) / 2ε, one column per component
    z = np.asarray(z, dtype=float)
    columns = []
    for i in range(z.size):
        dz = np.zeros_like(z)
        dz[i] = eps
        columns.append((np.asarray(g(z + dz)) - np.asarray(g(z - dz))) / (2.0 * eps))
    J = np.stack(columns, axis=-1) if columns else np.zeros((np.size(g(z)), 0))

    return J


def parameter_derivative(g, params, method, eps):
    """``∂g/∂p``, one array per leaf of the parameter tree."""
    if method == "jax":
        jax = require_jax()
        tree = jax.tree_util.tree_map(
            lambda leaf: jax.numpy.asarray(leaf, dtype=float), params
        )
        return jax.tree_util.tree_map(np.asarray, jax.jacfwd(g)(tree))

    # Central differences on each leaf, the rest of the tree held
    def walk(tree, path):
        if isinstance(tree, dict):
            return {key: walk(value, path + (key,)) for key, value in tree.items()}
        leaf = np.asarray(tree, dtype=float)
        return derivative(
            lambda v: g(replaced(params, path, v.reshape(leaf.shape))),
            leaf.reshape(-1),
            "fd",
            eps,
        )

    return walk(params, ())


def replaced(tree, path, value):
    """A copy of ``tree`` with the leaf at ``path`` replaced."""
    if not path:
        return value
    copy = dict(tree)
    copy[path[0]] = replaced(tree[path[0]], path[1:], value)
    return copy
