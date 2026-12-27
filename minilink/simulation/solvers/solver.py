"""The fixed-step grid, the input samples and the counters the solver presets share."""

import numpy as np

###############################################################################
# Public API
###############################################################################


def samples_of(u_of_t, times):
    """A function of time as the sampled ``(m, n_pts)`` matrix, read at each grid time."""
    u = np.stack(
        [np.asarray(u_of_t(float(t)), dtype=float).reshape(-1) for t in times],
        axis=1,
    )

    return u


def fixed_steps_of(times: np.ndarray):
    """``(dt, dt_last)`` of a fixed-step grid, every step ``dt`` but a last one ``0 < dt_last ≤ dt``; ``None`` for other knots.

    The steps are compared to a relative tolerance; a last step equal to
    ``dt`` within it is ``dt`` itself, so a uniform grid has ``dt_last = dt``.
    A shorter last step lands on ``tf`` when ``dt`` does not divide the trajectory
    (:func:`~minilink.simulation.time_grid.build_time_grid`).
    """
    n_pts = times.shape[0]
    if n_pts < 2:
        return 0.0, 0.0
    steps = np.diff(times)
    dt = float(steps[0])
    dt_last = float(steps[-1])
    if not np.allclose(steps[:-1], dt, atol=0.0):
        return None
    if np.isclose(dt_last, dt, atol=0.0):
        return dt, dt
    if not 0.0 < dt_last < dt:
        return None
    return dt, dt_last


def require_fixed_steps(times: np.ndarray, solver: str):
    """``(dt, dt_last)`` of a fixed-step grid (:func:`fixed_steps_of`); refuse other knots.

    ``solver`` names the fixed-step solver in the refusal.
    """
    steps = fixed_steps_of(times)
    if steps is None:
        raise ValueError(
            f"solver={solver!r} steps at a fixed dt and needs a uniform time grid; "
            "pass one (dt= or n_samples=; a last step shorter than dt lands on tf), "
            "or solver='scipy' for an adaptive simulation on these knots"
        )
    return steps


def rollout_on_grid(evaluator, x0, u_seq, t0, steps, n_steps, params, record, **step):
    """The compiled rollout over a fixed-step grid: ``n_steps`` steps of ``dt``, the last one of ``dt_last``.

    ``u_seq`` holds one row per step (``None``: the nominal input). On a
    uniform grid this is one rollout; a shorter last step is a second
    rollout of one step from where the first ends. Returns the states
    ``(n_steps + 1, n)``, with the records ``(n_steps, r)`` when ``record``.
    """
    dt, dt_last = steps

    # A uniform grid: one rollout of n steps of dt
    if dt_last == dt:
        if u_seq is None:
            return evaluator.rollout(
                x0, None, t0, dt, params, n_steps=n_steps, record=record, **step
            )
        return evaluator.rollout(x0, u_seq, t0, dt, params, record=record, **step)

    # n − 1 steps of dt, then the last of dt_last from t_{n−1} = t₀ + (n − 1) dt
    head_u = None if u_seq is None else u_seq[:-1]
    last_u = None if u_seq is None else u_seq[-1:]
    head = evaluator.rollout(
        x0, head_u, t0, dt, params, n_steps=n_steps - 1, record=record, **step
    )
    x_head, records_head = head if record else (head, None)
    x_head = np.asarray(x_head)
    t_last = t0 + (n_steps - 1) * dt
    last = evaluator.rollout(
        x_head[-1], last_u, t_last, dt_last, params, n_steps=1, record=record, **step
    )
    x_last, records_last = last if record else (last, None)

    # The two trajectories joined at x_{n−1}
    x_seq = np.concatenate([x_head, np.asarray(x_last)[1:]])
    if not record:
        return x_seq
    records = np.concatenate([np.asarray(records_head), np.asarray(records_last)])
    return x_seq, records


def integrate_on_grid(evaluator, times, x0, u, params, record, solver, f_per_step):
    """
    A fixed-step simulation of ``solver`` on the ``times`` grid, each sample held over its period: ``(x, records, counters)``.

    ``u`` is ``None`` (the nominal input) or the sampled ``(m, n_pts)``
    matrix; ``f_per_step`` counts the evaluations of ``f`` in one step.
    """
    n_pts = times.shape[0]
    mode = "nominal" if u is None else "forced"
    steps = require_fixed_steps(times, solver)
    n_steps = n_pts - 1

    # The samples that drive a step: the last one starts none
    u_sequence = None if u is None else np.asarray(u[:, :n_steps].T)

    # x_{k+1} = Φ(x_k, u_k, t_k) over the grid, in one compiled rollout
    run = rollout_on_grid(
        evaluator,
        x0,
        u_sequence,
        times[0],
        steps,
        n_steps,
        params,
        record,
        solver=solver,
    )
    x_seq, records = run if record else (run, None)
    x = np.asarray(x_seq).T

    # The simulation's counters: f_per_step evaluations of f per step
    counters = fixed_step_counters(solver, mode, n_pts, f_per_step)

    return x, records, counters


def fixed_step_counters(solver: str, mode: str, n_pts: int, f_per_step: int) -> dict:
    """The counters of a fixed-step simulation: ``f_per_step`` evaluations of ``f`` per step, no Jacobian."""
    return {
        "solver": solver,
        "mode": mode,
        "nfev": f_per_step * max(n_pts - 1, 0),
        "njev": 0,
        "nlu": 0,
        "n_t": n_pts,
    }
