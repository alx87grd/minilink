"""ODE solvers: the integrators a :class:`Simulator` steps through, one function per preset.

Each preset is a function ``integrate_<preset>(evaluator, times, x0, u=None,
params=None, ...) -> (x, records, counters)`` over an evaluator of the
dynamics primitives (``f(x, u, t)`` and its ``nominal_input``). ``u`` is
``None`` (the nominal input), a sampled ``(m, n_pts)`` matrix (each sample
held over its period), or a function ``u(t)`` (read where the method
evaluates ``f``). ``x`` is ``(n, n_pts)``; ``records`` are a diagram's named
signals read off each step's own pass, ``(n_steps, r)``, when a fixed-step
preset is given ``record=`` (else ``None``); ``counters`` are the run's
evaluation counts for the verbose panel.
"""

import numpy as np

###############################################################################
# Internal machinery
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
    A shorter last step lands on ``tf`` when ``dt`` does not divide the run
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
            "or solver='scipy' for an adaptive run on these knots"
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

    # The two runs joined at x_{n−1}
    x_seq = np.concatenate([x_head, np.asarray(x_last)[1:]])
    if not record:
        return x_seq
    records = np.concatenate([np.asarray(records_head), np.asarray(records_last)])
    return x_seq, records


def fixed_step_counters(solver: str, mode: str, n_pts: int, f_per_step: int) -> dict:
    """The counters of a fixed-step run: ``f_per_step`` evaluations of ``f`` per step, no Jacobian."""
    return {
        "solver": solver,
        "mode": mode,
        "nfev": f_per_step * max(n_pts - 1, 0),
        "njev": 0,
        "nlu": 0,
        "n_t": n_pts,
    }
