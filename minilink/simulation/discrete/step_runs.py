"""The run verbs of a step system: its ticks, and on a clock the dense run with the plant's substeps."""

from __future__ import annotations

import warnings

import numpy as np

from minilink.core.compile.plan import PLANT_INPUT
from minilink.core.diagram import subsystem_layouts
from minilink.core.discrete.sampled_diagram import SampledDiagramSystem
from minilink.core.discrete.sampled_system import SampledSystem, steps_per_period
from minilink.core.facades.simulation import require_record_names
from minilink.core.options import caller_stacklevel
from minilink.core.trajectory import Trajectory
from minilink.simulation.discrete.clock_runner import run_on_the_clock

###############################################################################
# Public API
###############################################################################


def run_dense(
    system,
    tf,
    u=None,
    *,
    x0=None,
    t0=0.0,
    dt=None,
    solver=None,
    backend="numpy",
    record="plant",
    verbose=False,
):
    """
    The run of a system on a clock with its continuous plant's substeps kept: a :class:`~minilink.core.trajectory.Trajectory` on ``[t0, tf]``.

    The scan of :func:`run_ticks`, its value at each tick the tick value bit
    for bit; inside each period the plant shows its substep ends and every
    other block its state at the tick, the input held. ``solver="scipy"``
    runs the host clock runner on the same blocks, the plant integrated
    adaptively between the ticks. The arguments are those of
    :meth:`~minilink.core.facades.simulation.StepSimulation.compute_trajectory`.
    """
    require_continuous_underneath(system)
    require_run_solver(solver)

    # The run's setup: whole ticks to tf, the compiled loop, the inputs per tick
    h = system.sample_period
    n_steps = int(round((float(tf) - float(t0)) / h))
    warn_off_tick_end(tf, t0, h, n_steps)
    host = solver == "scipy"
    run, steps = stepped_run(system, dt, None if host else solver)
    ev = run.compile(backend="numpy" if host else backend, verbose=verbose, **steps)
    x0 = x0 if x0 is not None else system.x0
    u_samples = ev.rollout_inputs_of(n_steps, u)
    u_steps = u_samples[:, :n_steps].T
    S = dense_points_of(system, ev)

    # What the run records: the named signals, and a loop's plant input
    record = recorded_names(record, ev, host)
    signals = {}

    # The scan with its substeps, or the host runner on the same blocks
    if not host and record:
        xs, signals = ev.rollout_dense(
            x0,
            u_steps,
            ev.call_params(),
            n_steps=n_steps,
            t0=t0,
            record=record,
        )
        signals = {name: np.asarray(v, dtype=float).T for name, v in signals.items()}
    elif not host:
        xs = ev.rollout_dense(x0, u_steps, ev.call_params(), n_steps=n_steps, t0=t0)
    else:
        xs = run_on_the_clock(run, u_steps, x0=x0, t0=t0, points=S)

    # t = t0 + (k + j/S) Δ, the input held over each period
    t = t0 + h * np.arange(n_steps * S + 1) / S
    u_dense = np.repeat(u_samples[:, :n_steps], S, axis=1)
    u_dense = np.concatenate([u_dense, u_samples[:, -1:]], axis=1)

    traj = Trajectory(
        t=t,
        x=np.asarray(xs, dtype=float).T,
        u=u_dense,
        signals=signals,
        roles=plant_roles_of(ev, signals),
    )

    return traj


def run_ticks(
    system,
    n_steps,
    u=None,
    *,
    x0=None,
    t0=0.0,
    dt=None,
    record="plant",
    backend="numpy",
    verbose=False,
):
    """
    The ticks of a step system, ``x_{k+1} = step(x_k, u_k, k)``: a :class:`~minilink.core.trajectory.Trajectory`.

    The samples sit at ``t = k`` on a tick law, at ``t = t0 + k·Δ`` seconds
    on a system on a clock of period ``Δ``. The arguments are those of
    :meth:`~minilink.core.facades.simulation.StepSimulation.compute_rollout`.
    """
    # The run's setup: the compiled system, the inputs per tick
    run, steps = stepped_run(system, dt)
    ev = run.compile(backend=backend, verbose=verbose, **steps)
    x0 = x0 if x0 is not None else system.x0
    u_samples = ev.rollout_inputs_of(n_steps, u)
    u_steps = u_samples[:, :n_steps].T

    # What the run records: the named signals, and a loop's plant input
    if record is not None and record != "plant":
        require_clocked_signals_to_record(system)
    record = recorded_names(record, ev, False)
    signals = {}

    # x_{k+1} = step(x_k, u_k, k) for k = 0 … N − 1, at the ticks' times; a
    # record keeps the ticks of the dense run, the same states bit for bit
    if record:
        S = ev.plan.dense_points
        xs, dense = ev.rollout_dense(
            x0,
            u_steps,
            ev.call_params(),
            n_steps=n_steps,
            t0=t0,
            record=record,
        )
        xs = np.asarray(xs)[::S]
        signals = {name: np.asarray(v, dtype=float)[::S].T for name, v in dense.items()}
    else:
        xs = ev.rollout(x0, u_steps, ev.call_params(), n_steps=n_steps, t0=t0)
    k = np.arange(n_steps + 1, dtype=float)
    t = k if system.sample_period is None else t0 + k * system.sample_period

    traj = Trajectory(
        t=t,
        x=np.asarray(xs, dtype=float).T,
        u=u_samples,
        signals=signals,
        roles=plant_roles_of(ev, signals),
    )

    return traj


###############################################################################
# Internal machinery
###############################################################################


def require_continuous_underneath(system):
    """Refuse the dense run of a system with no continuous time underneath: a tick law counts, it has no seconds."""
    on_a_clock = isinstance(system, (SampledSystem, SampledDiagramSystem))
    if (
        not on_a_clock
        or system.sample_period is None
        or isinstance(system, SampledSystem)
        and system.is_tick_law
    ):
        raise TypeError(
            f"{type(system).__name__} {system.name!r} counts its ticks: it has no continuous "
            "time underneath — use compute_rollout(n_steps)"
        )


def require_run_solver(solver):
    """Refuse a solver the dense run does not have: the scan (``None``, ``"rk4"``, ``"euler"``) or the host runner (``"scipy"``)."""
    if solver not in (None, "rk4", "euler", "scipy"):
        raise ValueError(
            f"solver must be None, 'rk4' or 'euler' (the scan with its substeps) or "
            f"'scipy' (the host clock runner with an adaptive plant), got {solver!r}"
        )


def warn_off_tick_end(tf, t0, h, n_steps):
    """Warn when a run of whole ticks ends at another time than the ``tf`` asked for."""
    t_end = float(t0) + n_steps * h
    gap = abs(t_end - float(tf))

    # A loop on a clock stops on a tick: the end it reaches is announced
    if gap > 1e-9 * max(1.0, abs(float(tf))):
        warnings.warn(
            f"tf={float(tf):g} is not a whole number of ticks of {h:g} s from "
            f"t0={float(t0):g}: the run takes {n_steps} ticks and ends at "
            f"{t_end:g} s",
            stacklevel=caller_stacklevel(),
        )


def stepped_run(system, dt=None, solver=None):
    """``(run, steps)``: the system to compile and its compile's plant knobs, its continuous plant integrated at the step ``dt`` by ``solver``."""
    if dt is None and solver is None:
        return system, {}
    if isinstance(system, SampledDiagramSystem):
        substeps = None if dt is None else steps_per_period(system.sample_period, dt)
        return system, {"substeps": substeps, "solver": solver}
    if system.is_integrated:
        substeps = None if dt is None else steps_per_period(system.sample_period, dt)
        return system.with_steps(substeps=substeps, solver=solver), {}

    raise ValueError(
        f"{system.name} integrates no continuous system inside its period: it has no "
        "integration step to choose (dt=, solver=)"
    )


def dense_points_of(system, ev):
    """The points per period the dense run keeps: the plan's, or a lone block's substeps."""
    plan = getattr(ev, "plan", None)
    if plan is not None:
        return plan.dense_points

    return system.substeps if system.is_integrated else 1


def require_clocked_signals_to_record(system):
    """Refuse a ticks-run record outside a sampled diagram: the signal pass it keeps is a sampled loop's."""
    if not isinstance(system, SampledDiagramSystem):
        raise TypeError(
            f"{system.name} is not a sampled diagram: record= keeps the signals of a "
            "sampled loop's own signal pass ((block % dt) @ plant)"
        )


def recorded_names(record, ev, host) -> tuple:
    """
    The signals a sampled loop's run records.

    ``"plant"`` the plant's input when the loop has a plant; ``None`` nothing;
    ``"all"`` every block output and the plant's input; else the names given.
    The host clock runner records nothing, and refuses names.
    """
    plant = ev.layout.plant
    if record is None or (host and record == "plant"):
        return ()
    if isinstance(record, str) and record == "plant":
        return (PLANT_INPUT,) if plant is not None else ()
    if isinstance(record, str) and record == "all":
        names = all_output_names(ev) + ((PLANT_INPUT,) if plant is not None else ())
    else:
        require_record_names(record)
        names = tuple(record)
    if host:
        require_no_record(names)

    return names


def all_output_names(ev) -> tuple:
    """Every block output of a compiled step system, ``"path/block:port"``."""
    return tuple(f"{'/'.join(path)}:{port_id}" for path, port_id in ev.layout.outputs)


def require_no_record(names):
    """Refuse a record on the host clock runner: it ticks the blocks on the host, outside the scan."""
    if names:
        raise ValueError(
            "record= keeps signals from the scan's own signal pass; the host clock "
            "runner (solver='scipy') has none: run the scan (solver=None)"
        )


def plant_roles_of(ev, signals) -> dict:
    """
    The run's roles: the loop's plant, its state slice and its recorded input, and the blocks inside a plant that is itself a diagram.

    A lone block, or a loop with no continuous plant, has none.
    """
    layout = ev.layout
    if layout.plant is None:
        return {}
    plant_slice = layout.state[layout.plant]
    roles = {
        "plant": {
            "x": (plant_slice.start, plant_slice.stop),
            "u": PLANT_INPUT if PLANT_INPUT in signals else None,
        }
    }

    # A plant that is a diagram: its blocks by path "plant/<id>", offset into the loop's state
    plant = ev.plan.plant_op.system
    plant = getattr(plant, "source", plant)
    if hasattr(plant, "state_index"):
        roles.update(subsystem_layouts(plant, (), plant_slice.start, "plant/"))

    return roles
