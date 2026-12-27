"""Adaptive SciPy :func:`scipy.integrate.solve_ivp` on the simulation time grid."""

import numpy as np
from scipy.integrate import solve_ivp

###############################################################################
# Public API
###############################################################################


def integrate_scipy(
    evaluator, times, x0, u=None, params=None, *, use_jac=False, **options
):
    """
    Adaptive ``solve_ivp``, its solution reported on the ``times`` grid: ``(x, None, counters)``.

    ``u`` and the result as in :meth:`~minilink.simulation.simulator.Simulator.select_backend`:
    the nominal input and a function of time are one adaptive solve over
    the trajectory (a function read at the solver's own points); a sampled input is
    one solve per sample period, the sample held. ``options`` go to
    ``solve_ivp`` (``method``, ``rtol``, ``atol``); ``use_jac`` supplies
    ``∂f/∂x`` from the evaluator on the nominal simulation. A failed solve raises
    with SciPy's message.
    """
    t0 = times[0]
    tf = times[-1]
    f = evaluator.f
    method = options.get("method", "RK45")

    # The nominal input ū: one solve, with ∂f/∂x from the evaluator when asked
    # (forward mode on JAX, central differences on NumPy)
    if u is None:
        u_nominal = evaluator.nominal_input

        def rhs(t, x):
            return np.asarray(f(x, u_nominal, t, params))

        if use_jac:
            options["jac"] = nominal_jacobian_of(evaluator, params)

        # x(t) = x₀ + ∫ f(x(s), ū, s) ds, solved adaptively and reported on the grid
        sol = solve_ivp(rhs, [t0, tf], x0, t_eval=times, **options)
        require_success(sol, "nominal", method)
        counters = solve_counters(sol, "nominal", method)
        counters["jac_applied"] = bool(use_jac)

        return sol.y, None, counters

    # A function of time, read at the solver's own evaluation points
    if callable(u):

        def rhs(t, x):
            return np.asarray(f(x, u(t), t, params))

        # x(t) = x₀ + ∫ f(x(s), u(s), s) ds, solved adaptively and reported on the grid
        sol = solve_ivp(rhs, [t0, tf], x0, t_eval=times, **options)
        require_success(sol, "forced", method)
        counters = solve_counters(sol, "forced", method)

        return sol.y, None, counters

    # Each sample held over its period: the plant integrated adaptively from
    # sample to sample, x_{k+1} = x_k + ∫ f(x(s), u_k, s) ds over [t_k, t_{k+1}]
    n_pts = times.shape[0]
    x = np.zeros((np.size(x0), n_pts), dtype=float)
    x[:, 0] = x0
    nfev = 0
    for k in range(n_pts - 1):
        u_k = u[:, k]

        def rhs(t, x, u_k=u_k):
            return np.asarray(f(x, u_k, t, params))

        sol = solve_ivp(rhs, [times[k], times[k + 1]], x[:, k], **options)
        require_success(sol, "forced", method)
        x[:, k + 1] = sol.y[:, -1]
        nfev += sol.nfev

    # The simulation's counters: the periods' evaluations summed
    counters = {
        "solver": "scipy",
        "mode": "forced",
        "method": method,
        "success": True,
        "nfev": nfev,
        "n_t": n_pts,
    }

    return x, None, counters


###############################################################################
# Internal machinery
###############################################################################


def require_success(sol, mode, method):
    """Refuse a failed solve, naming the mode, the method and SciPy's message."""
    if not sol.success:
        raise RuntimeError(
            f"SciPy solver failed in {mode} mode with method {method}: {sol.message}"
        )


def solve_counters(sol, mode, method):
    """The counters of one adaptive solve: its evaluations of ``f`` and of ``∂f/∂x``, its LU decompositions."""
    return {
        "solver": "scipy",
        "mode": mode,
        "method": method,
        "success": sol.success,
        "status": sol.status,
        "message": sol.message,
        "nfev": sol.nfev,
        "njev": sol.njev,
        "nlu": sol.nlu,
        "n_t": len(sol.t),
    }


def nominal_jacobian_of(evaluator, params=None):
    """``(t, x) -> ∂f/∂x`` at the nominal input (``params=None``: the compiled ones).

    On JAX, forward mode compiled once per evaluator; on NumPy, the evaluator's
    central differences (:meth:`jacobian`).
    """
    u_nominal = evaluator.nominal_input
    if evaluator.backend != "jax":
        return lambda t, x: evaluator.jacobian("f", "x", x, u_nominal, t, params)

    forms = evaluator.compiled_forms
    if "scipy_jacobian" not in forms:
        jax = evaluator.jax
        f = evaluator.f
        forms["scipy_jacobian"] = jax.jit(
            jax.jacfwd(lambda x, t, p: f(x, u_nominal, t, p), argnums=0)
        )
    jacobian = forms["scipy_jacobian"]
    tree = evaluator.call_tree(params)

    return lambda t, x: np.asarray(
        jacobian(evaluator.jnp.asarray(x), np.float64(t), tree)
    )
