"""The JAX engine of value iteration: the lookup-table backward step, jitted on device."""

import numpy as np

from minilink.core.backends import ensure_jax_x64
from minilink.core.fields import grid_cells
from minilink.planning.dynamic_programming.discretizer import table_by_chunks
from minilink.planning.dynamic_programming.dp import stage_schedule

###############################################################################
# Public API
###############################################################################


def value_iteration(planner, max_sweeps, stop_on_tol=True, keep_stages=False) -> dict:
    """
    The planner's value iteration, run on device.

    The same backward sweeps as
    :meth:`~minilink.planning.dynamic_programming.dp.DynamicProgrammingPlanner.value_iteration`
    over the lookup tables, with the whole loop compiled as one ``lax`` loop:
    a ``while`` until the change falls under ``tol`` (``stop_on_tol``), else
    a ``scan`` over the ``max_sweeps`` sweeps (``keep_stages``: every stage
    stacked). A reported or recorded solve runs the planner's own loop
    instead, one sweep at a time (:func:`device_step`), and so does a finite
    horizon on a grid with ``precompute=False``, its tables built at each
    stage's time.

    Warning: the tables of this loop are built once, at ``tf``, and serve
    every sweep, so the dynamics ``f``, the running cost ``g`` and a callable
    ``out_of_bound_cost`` must not depend on time.
    """
    jax = ensure_jax_x64()

    tf = planner.tf
    dt = planner.grid.dt
    gamma = float(planner.gamma)
    tol = float(planner.tol)

    # Device tables and the cost-to-go at the final time, built for this solve
    tables = device_tables(planner, tf)
    J0 = jax.numpy.asarray(terminal_cost(planner, tf))

    # Until the cost-to-go stops changing: the backward sweeps in one compiled while
    if stop_on_tol and not keep_stages:
        run = sweeps_to_tolerance(planner, max_sweeps)
        J, pi, k, delta = run(J0, *tables, gamma, tol)
        stages = None

    # A fixed count: the sweeps in one compiled scan, every stage kept with keep_stages
    else:
        run = fixed_sweeps(planner, max_sweeps, keep_stages)
        (J, pi, delta), stages = run(J0, *tables, gamma)
        k = max_sweeps
    jax.block_until_ready(J)

    # A finite horizon's stages forward in time: J_0 … J_N (J_N = h) and π_0 … π_{N−1}
    schedule = None
    if keep_stages:
        J_swept = np.array(stages[0])
        pi_swept = np.array(stages[1], dtype=int)
        schedule = stage_schedule(tf, dt, [np.array(J0), *J_swept], list(pi_swept))

    sweeps = {
        "J": np.array(J),
        "pi": np.array(pi, dtype=int),
        "n_iterations": int(k),
        "delta": float(delta),
        "history": None,
        "schedule": schedule,
    }

    return sweeps


def device_step(planner, verbose=False, *, by_stage=False):
    """
    ``(step, J, pi)``: one compiled sweep, ``J, pi = step(J_next, t)``, and the sweeps' start.

    The cost-to-go at the final time is built here (``verbose``: the builds'
    progress), the policy starting at action 0; the planner's own loop then
    drives the step one sweep at a time, a :func:`fixed_sweeps` of one sweep.
    The device tables are built once, at the final time, and serve every
    ``t``; ``by_stage`` builds them at each sweep's ``t`` instead.
    """
    jax = ensure_jax_x64()
    jnp = jax.numpy

    # The cost-to-go at the final time, and this solve's device tables when one set
    # serves every sweep
    tables = None if by_stage else device_tables(planner, planner.tf, verbose)
    J0 = jnp.asarray(terminal_cost(planner, planner.tf, verbose))
    pi0 = jnp.zeros(planner.grid.n_nodes, dtype=jnp.int32)

    gamma = float(planner.gamma)
    run = fixed_sweeps(planner, 1, False)

    # One Bellman backup on device from the cost-to-go one step ahead
    def bound_step(J_next, t):
        stage = device_tables(planner, t, verbose, rebuild=True) if by_stage else tables
        (J, pi, _), _ = run(J_next, *stage, gamma)
        return J, pi

    return bound_step, J0, pi0


def terminal_cost(planner, t, verbose=False) -> np.ndarray:
    """Terminal cost at every grid node, built on device (a ``vmap`` over the nodes; ``verbose``: the build's progress)."""
    grid = planner.grid
    model = grid.model

    # Final cost of one state
    def final_cost(x):
        return model.terminal(x, t)

    # J_N(x) = h(x, t) at every state node
    J = table_by_chunks(
        final_cost,
        grid,
        nodes=grid.states,
        label="Computing h(x,t) terminal cost",
        verbose=verbose,
        error="JAX terminal-cost build requires a JAX-traceable cost.h",
    )

    return J


def running_cost_table(planner, t, verbose=False, *, transition=None) -> np.ndarray:
    """Running cost of every (node, action) pair over one step, with the out-of-bound penalty, built on device (a ``vmap`` over the pairs; ``verbose``: the build's progress; ``transition``: the grid's tables at ``t``, read from the grid when not given)."""
    grid = planner.grid
    params = grid.model.params
    INF = planner.out_of_bound_cost  # The finite failure cost

    # The grid's mask and its successors
    if transition is None:
        transition = grid.transition(t)
    x_next, action_ok, x_next_ok = transition
    admissible = action_ok & x_next_ok

    # The stage cost of the period at t, its laws built once for every pair
    stage_cost = grid.stage_cost_law(t, params)

    # The stage cost over one step of every pair, c = ∫₀^dt e^{−ρτ} g dτ (g dt
    # under Euler)
    G = table_by_chunks(
        stage_cost,
        grid,
        label="Computing g(x,u,t) look-up table",
        verbose=verbose,
        error=(
            "JAX G-table build requires a JAX-traceable cost.g "
            "(QuadraticCost and TimeCost are supported)"
        ),
    )

    # Out of bound cost on the pairs that leave the admissible set: the scalar,
    # or the cost of each pair's successor
    if callable(INF):
        # Price of leaving at one exit state
        def exit_cost(x):
            return INF(x, t)

        G[~admissible] = table_by_chunks(
            exit_cost,
            grid,
            nodes=x_next[~admissible],
            label="Computing out_of_bound_cost(x,t) of the exits",
            verbose=verbose,
            error=(
                "JAX backend requires a JAX-traceable, scalar-valued "
                "out_of_bound_cost(x, t); use a scalar cost or the 'numpy' backend"
            ),
        )
    else:
        G[~admissible] = INF

    return G


###############################################################################
# Internal machinery
###############################################################################


def device_tables(planner, t, verbose=False, *, rebuild=False):
    """
    The device tables of the period starting at ``t``: ``(G, coords, admissible)``.

    The running-cost table ``(N, A)``, the successors as grid indices
    ``(n, N A)``, fractional (whole numbers for ``"nearest"``), and which
    pairs are admissible ``(N, A)``. The successors are the grid's own
    tables, or computed at ``t`` with ``rebuild``.
    """
    jnp = ensure_jax_x64().numpy

    grid = planner.grid
    interpolation = planner.interpolation
    n = grid.n

    require_device_interpolation(interpolation)

    # Successors of every pair, which pairs are admissible, and the running-cost table
    transition = grid.compute_transition_jax(t) if rebuild else grid.transition(t)
    x_next, action_ok, x_next_ok = transition
    admissible = jnp.asarray(action_ok & x_next_ok)
    G = jnp.asarray(running_cost_table(planner, t, verbose, transition=transition))

    # Nearest: the index of the node closest to the successor on each axis, the lower
    # one on a tie, the rule of the NumPy grid
    X = x_next.reshape(-1, n)
    if interpolation == "nearest":
        cells = grid_cells(grid.x_levels, X)
        coords = jnp.asarray(
            np.stack([np.where(y <= 0.5, i, i + 1) for i, y, _ in cells]), dtype=float
        )

    # Linear: fractional grid indices, (x_next − x_lb) / Δx
    else:
        x_lb = jnp.asarray(grid.x_lb)
        x_step = jnp.asarray(grid.x_step)
        coords = ((jnp.asarray(X) - x_lb) / x_step).T

    return G, coords, admissible


def require_device_interpolation(interpolation):
    """Refuse an interpolation the device step cannot run (spline methods)."""
    if interpolation not in ("linear", "nearest"):
        raise ValueError("JAX backend supports 'linear' or 'nearest' interpolation")


def sweeps_to_tolerance(planner, max_sweeps):
    """The jitted ``while`` of the backward sweeps until the change falls under ``tol``, at most ``max_sweeps``, compiled once per ``max_sweeps``; the discount and the tolerance are its arguments."""
    key = ("while", int(max_sweeps))
    compiled = planner.compiled.get(key)
    if compiled is not None:
        return compiled

    jax = ensure_jax_x64()
    jnp = jax.numpy

    N = planner.grid.n_nodes
    backup = device_backup(planner)

    def run(J0, G, coords, admissible, gamma, tol):
        # At most max_sweeps sweeps, until delta ≤ tol
        def keep_going(carry):
            _, _, k, delta = carry
            return (k < max_sweeps) & (delta > tol)

        def sweep(carry):
            J_next, _, k, _ = carry

            # One step back in time
            k = k + 1

            # Bellman backup from the cost-to-go one step ahead
            J, pi = backup(J_next, G, coords, admissible, gamma)

            # Largest change of the cost-to-go: the convergence measure
            delta = jnp.max(jnp.abs(J - J_next))

            return J, pi, k, delta

        # The cost-to-go at the final time, no sweep yet, an infinite change
        init = (J0, jnp.zeros(N, dtype=jnp.int32), jnp.array(0), jnp.array(np.inf))

        return jax.lax.while_loop(keep_going, sweep, init)

    planner.compiled[key] = jax.jit(run)

    return planner.compiled[key]


def fixed_sweeps(planner, n_sweeps, keep_stages):
    """The jitted ``scan`` of ``n_sweeps`` backward sweeps, compiled once per ``(n_sweeps, keep_stages)``; the discount is its argument. Returns ``(J, pi, delta)`` and, with ``keep_stages``, every sweep's ``(J, pi)`` stacked."""
    key = ("scan", int(n_sweeps), bool(keep_stages))
    compiled = planner.compiled.get(key)
    if compiled is not None:
        return compiled

    jax = ensure_jax_x64()
    jnp = jax.numpy

    N = planner.grid.n_nodes
    backup = device_backup(planner)

    def run(J0, G, coords, admissible, gamma):
        def sweep(carry, _):
            J_next, _, _ = carry

            # Bellman backup from the cost-to-go one step ahead
            J, pi = backup(J_next, G, coords, admissible, gamma)

            # Largest change of the cost-to-go: the convergence measure
            delta = jnp.max(jnp.abs(J - J_next))

            stage = (J, pi) if keep_stages else None
            return (J, pi, delta), stage

        # The cost-to-go at the final time, no sweep yet, an infinite change
        init = (J0, jnp.zeros(N, dtype=jnp.int32), jnp.array(np.inf))

        return jax.lax.scan(sweep, init, None, length=n_sweeps)

    planner.compiled[key] = jax.jit(run)

    return planner.compiled[key]


def device_backup(planner):
    """The Bellman backup on device, ``J, pi = backup(J_next, G, coords, admissible, gamma)``: the arrivals read by ``map_coordinates``, then the masked backup of the planner's table method."""
    jax = ensure_jax_x64()
    jnp = jax.numpy
    map_coordinates = jax.scipy.ndimage.map_coordinates

    shape = tuple(int(s) for s in planner.grid.x_grid_shape)
    N = planner.grid.n_nodes
    A = planner.grid.n_actions
    order = 0 if planner.interpolation == "nearest" else 1

    def backup(J_next, G, coords, admissible, gamma):
        # The cost-to-go one step ahead at every pair's successor; an admissible
        # pair's successor is on the grid, and the others are not read below
        J_arrival = map_coordinates(
            J_next.reshape(shape), coords, order=order, mode="constant", cval=0.0
        ).reshape(N, A)

        # Q(x, u) = c(x, u) + γ J_next(x_next) on admissible pairs; an inadmissible
        # pair costs its penalty alone, as in the loop
        Q = jnp.where(admissible, G + gamma * J_arrival, G)

        # J(x) = min_u Q(x, u), π(x) = argmin_u Q(x, u)
        J = Q.min(axis=1)
        pi = Q.argmin(axis=1)

        return J, pi.astype(jnp.int32)

    return backup
