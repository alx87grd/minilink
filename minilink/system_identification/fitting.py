"""Fit the parameters of a system to its recorded trajectories, by least squares on the simulated states."""

# TODO: User Architectural Review

from __future__ import annotations

import copy
import warnings

import numpy as np

from minilink.core.backends import BACKEND_AUTO, BACKEND_JAX, require_jax
from minilink.core.compile.compiler import build_on_auto
from minilink.core.options import require_one_of
from minilink.core.params import lookup, require_named_once, with_leaves
from minilink.core.system import (
    DynamicSystem,
    automatic_step_of,
    steps_per_period,
)
from minilink.core.trajectory import Trajectory, require_common_period
from minilink.optimization.decision import (
    box_of,
    packed,
    paths_of,
    require_no_seed,
    unpacked,
)
from minilink.optimization.mathematical_program import LeastSquaresProgram
from minilink.optimization.optimizer import Optimizer

#: Relative singular value of the residual Jacobian under which a combination of
#: parameters has no effect on the runs
SEPARATION_TOL = 1e-6


###############################################################################
# Public API
###############################################################################


def identify(
    sys: DynamicSystem,
    trajectories: Trajectory | list[Trajectory],
    wrt: str | list[str],
    *,
    bounds: dict | None = None,
    n_steps: int | None = None,
    hold: str = "zoh",
    substeps: int | None = None,
    scale=None,
    backend: str = BACKEND_AUTO,
    verbose: bool = False,
) -> DynamicSystem:
    """
    The system with the parameters ``wrt`` that best reproduce its recorded trajectories.

    Each run is cut into segments of ``n_steps`` samples. The model starts on the
    first recorded state of a segment and is simulated under the recorded input,
    and the parameters minimize the squared distance between the simulated and the
    recorded states, summed over every segment::

        fitted = identify(Pendulum(), [run_1, run_2], ["m", "l", "d"])

    Parameters
    ----------
    sys : DynamicSystem
        A continuous plant or diagram. Its ``params`` are the starting guess; it is
        left unchanged.
    trajectories : Trajectory or list of Trajectory
        Runs of ``sys``, their full state ``x`` and input ``u``, sampled at one
        common period, of any lengths. A loop's run gives its plant's by
        ``traj.of("plant")``.
    wrt : str or list of str
        The parameters to fit, dotted paths into ``sys.params`` (``"m"``, a
        diagram's ``"plant.m"``).
    bounds : dict, optional
        ``{path: (lower, upper)}``, ``None`` for an open side.
    n_steps : int, optional
        Length of a segment, in sample periods; ``None`` simulates each run whole.
        Long segments average the measurement noise; short ones keep the fit from
        stopping on a poor local minimum when the start is far or the motion is
        unstable.
    hold : {"zoh", "linear"}
        The input between two samples: ``"zoh"`` holds ``u[:, k]`` from ``x[:, k]`` to
        ``x[:, k + 1]``, the command of a digital controller; ``"linear"`` joins the
        samples, for the recorded input of a continuous loop.
    substeps : int, optional
        Integration steps per sample period; ``None`` takes the system's automatic
        step, cautious on a plant with one very fast mode.
    scale : array_like, optional
        The size of a typical error on each state, shape ``(n,)``, that makes the
        states comparable; by default their standard deviation over the runs.
    backend : {"auto", "jax", "numpy"}
        JAX differentiates the simulation; NumPy takes finite differences.
    verbose : bool
        Print the least-squares solve.

    Returns
    -------
    DynamicSystem
        A copy of ``sys`` with the fitted numbers in its ``params``.

    Warns
    -----
    UserWarning
        When the runs do not separate the parameters (several combinations fit
        equally well), or when the solver stops before it converges.
    """
    runs = [trajectories] if isinstance(trajectories, Trajectory) else trajectories
    wrt = paths_of(wrt)
    require_continuous(sys)
    require_runs_of(sys, runs)
    dt = require_common_period(runs)
    require_no_seed(wrt)
    require_named_once(sys.params, wrt)

    # The compiled model, and its integration steps per period
    backend, model = build_on_auto(lambda key: sys.compile(backend=key), backend)
    if substeps is None:
        substeps = steps_per_period(dt, automatic_step_of(sys.solver_info))
    params = model.params

    # The segments of the runs, and the size of each state
    segments = segments_of(runs, n_steps, hold)
    s = scale_of(sys, runs, scale)

    def residual(z):
        p = unpacked(z, wrt, params)

        # r = (x̂(p) − x) / s, x̂ simulated from the first state of each segment
        r = []
        for t0, x, u in segments:
            x_hat = simulate(model, x[:, 0], u, t0, dt, p, substeps, hold)
            r.append(((x_hat - x)[:, 1:] / s).reshape(-1))
        r = model.xp.concatenate(r)

        return r

    # p* = argmin ½ ‖r(p)‖²
    lower, upper = box_of(bounds, wrt, sys.params)
    program = LeastSquaresProgram(
        n_z=packed(params, wrt).size,
        residual=residual,
        lower=lower,
        upper=upper,
        backend=backend,
        z0=packed(params, wrt),
    )
    optimizer = Optimizer(program, scale="auto")
    require_finite_start(optimizer)
    result = optimizer.solve(verbose=verbose)
    warn_unconverged(result)

    # R = ∂r/∂p with unit columns = Q (U Σ Vᵀ): a null direction v, R v = 0, moves the
    # parameters and not the runs
    R = result.raw_result.jac
    size = np.linalg.norm(R, axis=0)
    triangle = np.linalg.qr(R / np.where(size > 0.0, size, 1.0), mode="r")
    _, sigma, Vt = np.linalg.svd(triangle)
    sigma = np.pad(sigma, (0, len(Vt) - len(sigma)))
    warn_inseparable(Vt[sigma <= SEPARATION_TOL * sigma[0]], wrt, sys.params)

    fitted = fitted_copy(sys, result.z, wrt)

    return fitted


###############################################################################
# Internal machinery
###############################################################################


def segments_of(runs, n_steps, hold):
    """
    The runs cut into segments of ``n_steps`` periods, grouped by length: a list of ``(t0, x, u)``.

    A group of ``B`` segments of ``N`` periods holds ``t0`` ``(B,)``, ``x``
    ``(B, N + 1, n)`` and ``u`` ``(B, N, m)``, one sample more on a linear hold. The end of a run that ``n_steps`` does
    not divide is a shorter segment, so every sample is used once.
    """
    if n_steps is not None and (int(n_steps) != n_steps or n_steps < 1):
        raise ValueError(f"n_steps must be a positive whole number, got {n_steps!r}")

    require_one_of("hold", hold, ("zoh", "linear"))
    extra = 1 if hold == "linear" else 0

    groups = {}
    for traj in runs:
        N_run = traj.n_samples - 1
        N = N_run if n_steps is None else int(n_steps)
        for k in range(0, N_run, N):
            end = min(k + N, N_run)
            segment = (
                traj.t[k],
                traj.x[:, k : end + 1].T,
                traj.u[:, k : end + extra].T,
            )
            groups.setdefault(end - k, []).append(segment)

    return [tuple(np.stack(part) for part in zip(*group)) for group in groups.values()]


def scale_of(sys, runs, scale):
    """The size of each state: ``scale`` checked, else its standard deviation over the runs (1 for a state that never moves)."""
    if scale is None:
        s = np.concatenate([np.asarray(traj.x) for traj in runs], axis=1).std(axis=1)
        return np.where(s > 0.0, s, 1.0)

    s = np.asarray(scale, dtype=float).reshape(-1)
    if s.shape != (sys.n,) or np.any(s <= 0.0):
        raise ValueError(
            f"scale must hold {sys.n} positive numbers, one per state of {sys.name}, "
            f"got {scale!r}"
        )

    return s


def simulate(model, x0s, us, t0s, dt, params, substeps, hold):
    """The states ``(B, N + 1, n)`` of ``B`` runs under recorded inputs, each from its own state and time: one ``vmap`` on JAX, a loop on NumPy."""

    def run(x0, u, t0):
        return model.rollout(x0, u, t0, dt, params, substeps=substeps, hold=hold)

    if model.backend == BACKEND_JAX:
        return require_jax().vmap(run)(x0s, us, t0s)

    return np.stack([run(x0, u, t0) for x0, u, t0 in zip(x0s, us, t0s)])


def fitted_copy(sys, z, wrt):
    """A copy of ``sys`` with the parameters ``wrt`` read from ``z``, without its last run."""
    fitted = copy.deepcopy(sys, {id(sys.traj): None})

    # Each number back as a float, an array as an array
    tree = unpacked(z, wrt, fitted.params)
    leaves = {path: lookup(tree, path) for path in wrt}
    fitted.params = with_leaves(
        tree,
        {path: v if np.ndim(v) else float(v) for path, v in leaves.items()},
    )

    return fitted


def require_continuous(sys):
    """Refuse a system that is not continuous: its runs are simulated from ``ẋ = f(x, u, t; p)``."""
    if not isinstance(sys, DynamicSystem) or sys.n == 0:
        raise TypeError(
            f"identify fits a continuous system with a state, got {type(sys).__name__}: "
            "for a sampled loop, fit its plant on traj.of('plant')"
        )


def require_runs_of(sys, runs):
    """Refuse a run whose state or input is not of the system's size, or holds a value that is not finite."""
    for i, traj in enumerate(runs):
        if (traj.n, traj.m) != (sys.n, sys.m):
            raise ValueError(
                f"trajectory {i} has {traj.n} states and {traj.m} inputs, {sys.name} "
                f"has {sys.n} and {sys.m}; a loop's run gives its plant's by "
                "traj.of('plant')"
            )
        if not (np.all(np.isfinite(traj.x)) and np.all(np.isfinite(traj.u))):
            raise ValueError(f"trajectory {i} holds a value that is not finite")


def require_finite_start(optimizer):
    """Refuse a start whose simulated runs diverge."""
    if not np.all(np.isfinite(optimizer.compiled.residual(optimizer.z0))):
        raise ValueError(
            "the runs simulated at the starting parameters diverge: start from "
            "parameters closer to the system, or shorten the segments (n_steps=)"
        )


def warn_unconverged(result):
    """Warn when the solver stopped before it converged."""
    if not result.success:
        warnings.warn(
            f"the fit stopped before it converged ({result.message}): its parameters "
            "are not the best fit",
            stacklevel=3,
        )


def warn_inseparable(directions, wrt, params):
    """Warn when the runs do not separate some parameters, naming those that move along the null ``directions``."""
    if len(directions) == 0:
        return

    # The entries of z of each path, and the paths a null direction moves
    sizes = [np.size(lookup(params, path)) for path in wrt]
    entry_path = np.repeat(np.arange(len(wrt)), sizes)
    moved = np.any(np.abs(directions) > 1e-3, axis=0)
    names = [wrt[i] for i in np.unique(entry_path[moved])]

    warnings.warn(
        f"the trajectories do not separate {', '.join(names)}: other values fit "
        "equally well. Fix one of them (leave it out of wrt), or add a run that "
        "excites them",
        stacklevel=3,
    )
