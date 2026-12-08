"""The JAX engine of value iteration: the lookup-table backward step, jitted on device."""

import numpy as np

from minilink.core.backends import ensure_jax_x64
from minilink.planning.dynamic_programming.dp import (
    stage_schedule,
)

###############################################################################
# Public API
###############################################################################


def value_iteration(planner, max_sweeps, stop_on_tol=True, keep_stages=False) -> dict:
    """
    The planner's value iteration, run on device.

    The same backward sweeps as
    :meth:`~minilink.planning.dynamic_programming.dp.DynamicProgrammingPlanner.value_iteration`
    over the lookup tables, with the whole loop compiled as one ``lax`` loop
    (``keep_stages``: one ``lax.scan`` over the ``max_sweeps`` sweeps, every
    stage stacked). A reported or recorded solve runs the planner's own loop
    instead, one jitted step at a time (:func:`device_step`).

    Warning: a solve builds the device tables once, at ``tf``, and reuses
    them for every sweep, so the dynamics ``f``, the running cost ``g`` and a
    callable ``out_of_bound_cost`` must not depend on time. Use the ``"numpy"`` backend on
    a grid with ``precompute=False`` for a time-varying problem.
    """
    jax = ensure_jax_x64()

    # Device tables and the cost-to-go at the final time, built for this solve
    G, coords, in_bounds = device_tables(planner)
    J0 = jax.numpy.asarray(terminal_cost(planner, planner.tf))

    # A finite horizon: its N sweeps in one compiled scan, every stage kept
    if keep_stages:
        return finite_sweeps(planner, J0, G, coords, in_bounds, max_sweeps)

    # All the backward sweeps in one compiled call, the numbers its arguments
    gamma = float(planner.gamma)
    tol = float(planner.tol)
    run = compiled_loop(planner, stop_on_tol, max_sweeps)
    J, pi, k, delta = run(J0, G, coords, in_bounds, gamma, tol)
    jax.block_until_ready(J)

    sweeps = {
        "J": np.array(J),
        "pi": np.array(pi, dtype=int),
        "n_iterations": int(k),
        "delta": float(delta),
        "history": None,
        "schedule": None,
    }

    return sweeps


def device_step(planner, verbose=False):
    """
    ``(step, J, pi)``: the jitted backup bound to this solve's device tables, ``J, pi = step(J_next)``, and the sweeps' start.

    The device tables and the cost-to-go at the final time are built here
    (``verbose``: their builds' progress), the policy starting at action 0;
    the planner's own loop then drives the step one sweep at a time.
    """
    jax = ensure_jax_x64()
    jnp = jax.numpy

    # Device tables and the cost-to-go at the final time, built for this solve
    G, coords, in_bounds = device_tables(planner, verbose)
    J0 = jnp.asarray(terminal_cost(planner, planner.tf, verbose))
    pi0 = jnp.zeros(planner.grid.n_nodes, dtype=jnp.int32)

    gamma = float(planner.gamma)
    step = jitted_step(planner)

    # One Bellman backup on device from the cost-to-go one step ahead
    def bound_step(J_next):
        return step(J_next, G, coords, in_bounds, gamma)

    return bound_step, J0, pi0


def terminal_cost(planner, t, verbose=False) -> np.ndarray:
    """Terminal cost at every grid node, the planner's own built with JAX (``vmap`` over the nodes; ``verbose``: the build's progress)."""
    jnp = ensure_jax_x64().numpy

    return planner.terminal_cost(t, verbose=verbose, xp=jnp)


def running_cost_table(planner, t, verbose=False) -> np.ndarray:
    """Running cost of every (node, action) pair over one step, with the out-of-bound penalty, the planner's own built with JAX (``vmap`` over the pairs; ``verbose``: the build's progress)."""
    jnp = ensure_jax_x64().numpy

    return planner.running_cost_table(t, verbose=verbose, xp=jnp)


###############################################################################
# Internal machinery
###############################################################################


def device_tables(planner, verbose=False):
    """Device copies of the running-cost table and of the successors as fractional grid indices, at the final time."""
    jnp = ensure_jax_x64().numpy

    grid = planner.grid
    tf = planner.tf
    interpolation = planner.interpolation
    n = grid.n

    require_device_interpolation(interpolation)

    # Successors of every pair, which pairs are admissible, and the running-cost table
    x_next, action_ok, x_next_ok = grid.transition(tf)
    admissible = jnp.asarray((action_ok & x_next_ok).reshape(-1))
    G = jnp.asarray(running_cost_table(planner, tf, verbose))

    # Successors as fractional grid indices, (x_next − x_lb) / Δx, shape (n, N*A)
    x_lb = jnp.asarray(grid.x_lb)
    x_step = jnp.asarray(grid.x_step)
    coords = ((jnp.asarray(x_next.reshape(-1, n)) - x_lb) / x_step).T

    # Arrivals off the grid are hard-zeroed, as RegularGridInterpolator(fill_value=0)
    # does, instead of map_coordinates' half-cell ramp to cval; so are the arrivals of
    # inadmissible pairs, which cost their penalty alone, as in the loop
    shape = jnp.asarray([int(s) for s in grid.x_grid_shape])
    in_bounds = jnp.all((coords >= 0.0) & (coords <= shape[:, None] - 1), axis=0)
    in_bounds = in_bounds & admissible

    return G, coords, in_bounds


def require_device_interpolation(interpolation):
    """Refuse an interpolation the device step cannot run (spline methods)."""
    if interpolation not in ("linear", "nearest"):
        raise ValueError("JAX backend supports 'linear' or 'nearest' interpolation")


def finite_sweeps(planner, J0, G, coords, in_bounds, N) -> dict:
    """A finite horizon's ``N`` backward sweeps in one compiled scan, the stages stacked forward in time."""
    jax = ensure_jax_x64()

    tf = planner.tf
    dt = planner.grid.dt
    gamma = float(planner.gamma)

    # J_{N−1} … J_0 and π_{N−1} … π_0, the sweeps' order
    run = compiled_scan(planner, N)
    J_swept, pi_swept = run(J0, G, coords, in_bounds, gamma)
    jax.block_until_ready(J_swept)
    J_swept = np.array(J_swept)
    pi_swept = np.array(pi_swept, dtype=int)

    # The last sweep's largest change of the cost-to-go
    J_before = np.array(J0) if N == 1 else J_swept[-2]
    delta = float(np.max(np.abs(J_swept[-1] - J_before)))

    # The stages forward in time: J_0 … J_N (J_N = h) and π_0 … π_{N−1}
    schedule = stage_schedule(tf, dt, [np.array(J0), *J_swept], list(pi_swept))

    sweeps = {
        "J": np.array(J_swept[-1]),
        "pi": np.array(pi_swept[-1], dtype=int),
        "n_iterations": N,
        "delta": delta,
        "history": None,
        "schedule": schedule,
    }

    return sweeps


def compiled_scan(planner, N):
    """The jitted scan of a finite horizon's ``N`` sweeps, compiled once per ``N``; the discount is its argument."""
    key = ("finite", int(N))
    compiled = planner.compiled.get(key)
    if compiled is not None:
        return compiled

    jax = ensure_jax_x64()
    step = jitted_step(planner)

    def run(J0, G, coords, in_bounds, gamma):
        # One sweep: the Bellman backup from the cost-to-go one step ahead, its
        # tables kept
        def sweep(J_next, _):
            J, pi = step(J_next, G, coords, in_bounds, gamma)
            return J, (J, pi)

        _, (J_swept, pi_swept) = jax.lax.scan(sweep, J0, None, length=N)

        return J_swept, pi_swept

    planner.compiled[key] = jax.jit(run)

    return planner.compiled[key]


def compiled_loop(planner, stop_on_tol, max_sweeps):
    """The jitted whole value-iteration loop, compiled once per loop shape ``(stop_on_tol, max_sweeps)``; the discount and the tolerance are its arguments."""
    key = (bool(stop_on_tol), int(max_sweeps))
    compiled = planner.compiled.get(key)
    if compiled is not None:
        return compiled

    jax = ensure_jax_x64()
    jnp = jax.numpy

    N = planner.grid.n_nodes
    step = jitted_step(planner)

    def run(J0, G, coords, in_bounds, gamma, tol):
        # At most max_sweeps sweeps, and with stop_on_tol only until delta ≤ tol
        def keep_going(carry):
            _, _, k, delta = carry
            return (k < max_sweeps) & ((delta > tol) | (not stop_on_tol))

        def sweep(carry):
            J_next, _, k, _ = carry

            # One step back in time
            k = k + 1

            # Bellman backup from the cost-to-go one step ahead
            J, pi = step(J_next, G, coords, in_bounds, gamma)

            # Largest change of the cost-to-go: the convergence measure
            delta = jnp.max(jnp.abs(J - J_next))

            return J, pi, k, delta

        # The cost-to-go at the final time, no sweep yet, an infinite change
        init = (J0, jnp.zeros(N, dtype=jnp.int32), jnp.array(0), jnp.array(np.inf))

        return jax.lax.while_loop(keep_going, sweep, init)

    planner.compiled[key] = jax.jit(run)

    return planner.compiled[key]


def jitted_step(planner):
    """The jitted single Bellman backup, compiled once per planner; the discount is its argument."""
    compiled = planner.compiled.get("step")
    if compiled is not None:
        return compiled

    jax = ensure_jax_x64()
    jnp = jax.numpy
    map_coordinates = jax.scipy.ndimage.map_coordinates

    shape = tuple(int(s) for s in planner.grid.x_grid_shape)
    N = planner.grid.n_nodes
    A = planner.grid.n_actions
    order = 0 if planner.interpolation == "nearest" else 1

    def step(J_next, G, coords, in_bounds, gamma):
        # The cost-to-go one step ahead at every pair's successor (zero off the grid and
        # on inadmissible pairs)
        J_arrival = map_coordinates(
            J_next.reshape(shape), coords, order=order, mode="constant", cval=0.0
        )
        J_arrival = jnp.where(in_bounds, J_arrival, 0.0).reshape(N, A)

        # Q(x, u) = c(x, u) + γ J_next(x_next)
        Q = G + gamma * J_arrival

        # J(x) = min_u Q(x, u), π(x) = argmin_u Q(x, u)
        J = Q.min(axis=1)
        pi = Q.argmin(axis=1)

        return J, pi.astype(jnp.int32)

    planner.compiled["step"] = jax.jit(step)

    return planner.compiled["step"]
