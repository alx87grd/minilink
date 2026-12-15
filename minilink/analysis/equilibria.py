"""Equilibria and steady motions of :class:`~minilink.core.system.DynamicSystem` models."""

from __future__ import annotations

import numpy as np
from scipy.optimize import fsolve

###############################################################################
# Public API
###############################################################################


def find_equilibrium(sys, x_guess=None, u_bar=None, t=0.0, params=None, *, tol=1e-9):
    """Return a state ``x_eq`` near ``x_guess`` with ``f(x_eq, u_bar, t) ≈ 0``.

    Parameters
    ----------
    sys : DynamicSystem
        Continuous-time model whose ``f`` defines the dynamics (leaf subclass
        or wired diagram with stacked ``f``).
    x_guess : array of shape (n,), optional
        Initial guess for the equilibrium state. Defaults to the nominal state.
    u_bar : array of shape (m,), optional
        Held input. Defaults to the system's nominal port values.
    t : float, optional
        Time at which to evaluate ``f``.
    params : dict, optional
        Parameter set forwarded to ``f``.
    tol : float, optional
        The solver's step tolerance (``xtol``); the root is accepted when
        ``‖f‖ ≤ 10³ tol``.

    Returns
    -------
    x_eq : np.ndarray
        The equilibrium state.

    Raises
    ------
    RuntimeError
        If the solver does not drive ``‖f‖`` to ``10³ tol`` or below.
    """
    # The nominal state and inputs by default, and every random block at its mean
    if x_guess is None:
        x_guess = sys.state.nominal_value
    x_guess = np.asarray(x_guess, dtype=float).reshape(-1)
    if u_bar is None:
        u_bar = sys.u_nominal
    u_bar = np.asarray(u_bar, dtype=float).reshape(-1)
    params = sys.realize(None) if params is None else params

    def residual(x):
        return np.asarray(sys.f(x, u_bar, t, params), dtype=float).reshape(-1)

    # f(x_eq, ū, t) = 0, solved from the guess
    x_eq = fsolve(residual, x_guess, xtol=tol)
    require_converged(residual(x_eq), tol)

    return x_eq


def find_steady_motion(
    sys,
    x_guess=None,
    u_guess=None,
    t=0.0,
    params=None,
    *,
    zero=None,
    free=None,
    tol=1e-9,
):
    """Return ``(x, u)`` near the guesses where the rates named in ``zero`` vanish: a trim.

    A vehicle in steady motion is not an equilibrium, its position keeps
    moving: a car cruising, an aircraft in level flight. Some rates are zero,
    some states and inputs are unknown, and the rest are given: the rates
    ``f_i`` named in ``zero`` are cancelled over the entries of ``(x, u)``
    named in ``free``.

    Parameters
    ----------
    sys : DynamicSystem
        Continuous-time model whose ``f`` defines the dynamics.
    x_guess : array of shape (n,), optional
        The state: the given entries, and the guess of the free ones. Defaults
        to the nominal state.
    u_guess : array of shape (m,), optional
        The input, likewise. Defaults to the system's nominal port values.
    t : float, optional
        Time at which to evaluate ``f``.
    params : dict, optional
        Parameter set forwarded to ``f``.
    zero : sequence of str, optional
        The state labels whose rate vanishes. Defaults to every state.
    free : sequence of str, optional
        The state and input labels solved for, as many as ``zero``. Defaults to
        every state, which is :func:`find_equilibrium` with the input given.
    tol : float, optional
        The solver's step tolerance (``xtol``); the root is accepted when the
        rates of ``zero`` are within ``10³ tol``.

    Returns
    -------
    x, u : np.ndarray
        The state and the input of the steady motion.

    Raises
    ------
    RuntimeError
        If the solver does not drive the rates of ``zero`` to ``10³ tol`` or below.
    """
    # The nominal state and inputs by default, and every random block at its mean
    if x_guess is None:
        x_guess = sys.state.nominal_value
    x_guess = np.asarray(x_guess, dtype=float).reshape(-1)
    if u_guess is None:
        u_guess = sys.u_nominal
    u_guess = np.asarray(u_guess, dtype=float).reshape(-1)
    params = sys.realize(None) if params is None else params

    # The rows of f that vanish, and the entries of z = (x, u) solved for
    state_labels = list(sys.state.labels)
    input_labels, _ = sys.get_all_input_labels_and_units()
    zero = state_labels if zero is None else list(zero)
    free = state_labels if free is None else list(free)
    require_square(zero, free)
    rows = [index_of(label, state_labels, "state") for label in zero]
    entries = [
        index_of(label, state_labels + input_labels, "state or input") for label in free
    ]
    n = sys.n

    def placed(z_free):
        z = np.concatenate([x_guess, u_guess])
        z[entries] = z_free
        return z[:n], z[n:]

    def residual(z_free):
        x, u = placed(z_free)
        return np.asarray(sys.f(x, u, t, params), dtype=float).reshape(-1)[rows]

    # f_i(x, u, t) = 0 for i in zero, solved from the guess
    z_guess = np.concatenate([x_guess, u_guess])[entries]
    z_free = fsolve(residual, z_guess, xtol=tol)
    require_converged(residual(z_free), tol, "find_steady_motion")
    x, u = placed(z_free)

    return x, u


###############################################################################
# Internal machinery
###############################################################################


def require_converged(f_eq, tol, name="find_equilibrium"):
    """Refuse a root whose residual ‖f(x_eq)‖ exceeds 10³ tol."""
    if np.linalg.norm(f_eq) > tol * 1e3:
        raise RuntimeError(f"{name} did not converge to f(x) = 0")


def require_square(zero, free):
    """Refuse a steady motion with more or fewer unknowns than rates to cancel."""
    if len(zero) != len(free):
        raise ValueError(
            f"{len(zero)} rates to cancel ({list(zero)}) need as many unknowns; "
            f"free names {len(free)} ({list(free)})"
        )


def index_of(label, labels, kind):
    """The place of ``label`` in ``labels``; refuse a name that is not there, or there twice."""
    if labels.count(label) != 1:
        raise ValueError(f"{label!r} names no single {kind}: the labels are {labels}")

    return labels.index(label)


if __name__ == "__main__":
    from minilink.dynamics.catalog.pendulum.pendulum import Pendulum

    pendulum = Pendulum()
    # With zero torque, the upright start relaxes to the hanging equilibrium.
    x_eq = find_equilibrium(pendulum, x_guess=[0.3, 0.0])
    print("equilibrium:", x_eq)
