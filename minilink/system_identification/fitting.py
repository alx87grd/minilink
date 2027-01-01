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
from minilink.optimization.evaluators.scaled_evaluator import typical_sizes
from minilink.optimization.mathematical_program import LeastSquaresProgram
from minilink.optimization.optimizer import Optimizer

#: Relative singular value of the residual Jacobian under which a combination of
#: parameters has no effect on the trajectories
SEPARATION_TOL = 1e-6

#: The part of the fit's error that is not noise, over the states' deviation, that warns
POOR_FIT = 0.05

#: The standard deviation of a fitted parameter, over its size, that warns
UNCERTAIN = 0.2

#: The least change of the scaled residual a decision's own size must make on NumPy
FELT = 1e-4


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
    starts: str = "fitted",
    hold: str = "zoh",
    substeps: int | None = None,
    scale=None,
    backend: str = BACKEND_AUTO,
    verbose: bool = False,
) -> DynamicSystem:
    """
    The system with the parameters ``wrt`` that best reproduce its recorded trajectories.

    Each trajectory is cut into segments of ``n_steps`` samples, simulated under the
    recorded input. The parameters, and the state each segment starts from, minimize the
    squared distance between the simulated and the recorded states, summed over every
    segment::

        fitted = identify(Pendulum(), [traj_1, traj_2], ["m", "l", "d"])

    Parameters
    ----------
    sys : DynamicSystem
        A continuous plant or diagram. Its ``params`` are the starting guess; it is
        left unchanged.
    trajectories : Trajectory or list of Trajectory
        Recorded on ``sys``: the full state ``x`` and the input ``u``, sampled at one
        common period, of any lengths. A loop's trajectory gives its plant's by
        ``traj.of("plant")``.
    wrt : str or list of str
        The parameters to fit, dotted paths into ``sys.params`` (``"m"``, a
        diagram's ``"plant.m"``).
    bounds : dict, optional
        ``{path: (lower, upper)}``, ``None`` for an open side.
    n_steps : int, optional
        Length of a segment, in sample periods; ``None`` takes each trajectory whole.
        Long segments average the measurement noise; short ones keep the fit from
        stopping on a poor local minimum when the start is far or the motion is
        unstable. One fit can start from another: short segments first, then
        ``identify(fitted, trajectories, wrt)`` on whole trajectories.
    starts : {"fitted", "recorded"}
        The state a segment starts from: ``"fitted"`` finds it with the parameters,
        ``"recorded"`` takes the first sample as exact, for trajectories without noise, or
        for hundreds of short segments, whose starts would be as many decisions.
    hold : {"zoh", "linear"}
        The input between two samples: ``"zoh"`` holds ``u[:, k]`` from ``x[:, k]`` to
        ``x[:, k + 1]``, the command of a digital controller; ``"linear"`` joins the
        samples, for the recorded input of a continuous loop.
    substeps : int, optional
        Integration steps per sample period; ``None`` takes the system's automatic
        step, cautious on a plant with one very fast mode.
    scale : array_like, optional
        The size of a typical error on each state, shape ``(n,)``, that makes the
        states comparable; by default their standard deviation over the trajectories.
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
        When the trajectories do not separate the parameters (several combinations fit
        equally well) or leave one uncertain, when the fitted model stays far from
        the trajectories, or when the solver stops before it converges.

    Notes
    -----
    The fit is accurate when the sensors' noise is independent from sample to sample,
    the input moves every parameter's effect well above that noise, and the segments
    are short beside the time over which two nearby motions part (a chaotic or
    unstable plant). It is biased, whatever the length of the trajectories, by what repeats: a
    sensor offset or drift, a delay between ``u`` and ``x``, an effect the model lacks,
    which the parameters absorb. Least squares gives a wild sample a weight that grows
    with its distance: take the outliers out first.
    """
    trajectories = (
        [trajectories] if isinstance(trajectories, Trajectory) else trajectories
    )
    wrt = paths_of(wrt)
    require_continuous(sys)
    require_trajectories_of(sys, trajectories)
    dt = require_common_period(trajectories)
    require_no_seed(wrt)
    require_named_once(sys.params, wrt)

    # The compiled model, and its integration steps per period
    backend, model = build_on_auto(lambda key: sys.compile(backend=key), backend)
    if substeps is None:
        substeps = steps_per_period(dt, automatic_step_of(sys.solver_info))
    params = model.params

    # The segments of the trajectories, their recorded starts, and the size of each state
    segments = segments_of(trajectories, n_steps, hold)
    x0s = np.concatenate([x[:, 0] for _, x, _ in segments])
    cuts = np.cumsum([len(x) for _, x, _ in segments])[:-1]
    s = scale_of(sys, trajectories, scale)

    def residual_of(p, x0s):
        q = unpacked(p, wrt, params)

        # r = (x̂(p, x₀) − x) / s over the samples of every segment
        r = []
        for (t0, x, u), x0 in zip(segments, model.xp.split(x0s, cuts)):
            x_hat = simulate(model, x0, u, t0, dt, q, substeps, hold)
            r.append(((x_hat - x) / s).reshape(-1))
        r = model.xp.concatenate(r)

        return r

    require_one_of("starts", starts, ("fitted", "recorded"))
    require_open_bounds(bounds)
    box = box_of(bounds, wrt, sys.params)
    p0 = np.asarray(packed(params, wrt))
    n_p = p0.size

    def solve_from(p, with_starts):
        """``argmin ½ ‖r‖²`` from ``p``, over the parameters alone or with ``δ``, the segments starting from ``x₀ + δ``."""
        z0, (lower, upper) = p, box
        residual, jac_residual = (lambda z: residual_of(z, x0s)), None
        if with_starts:
            z0 = np.concatenate([p, np.zeros(x0s.size)])
            lower, upper = open_beyond(lower, upper, x0s.size)
            residual = residual_with_starts(residual_of, x0s)
            if backend == BACKEND_JAX:
                jac_residual = jacobian_with_starts(residual_of, x0s, segments)

        program = LeastSquaresProgram(
            n_z=z0.size,
            residual=residual,
            jac_residual=jac_residual,
            lower=lower,
            upper=upper,
            backend=backend,
            z0=z0,
        )

        # The size of each decision, a state's own for its δ
        sizes = typical_sizes(program, z0)
        if with_starts:
            sizes[n_p:] = np.tile(s, len(x0s))
        if backend != BACKEND_JAX:
            sizes[:n_p] = felt_sizes(residual, z0, sizes[:n_p])

        optimizer = Optimizer(program, scale=sizes)
        require_finite_start(optimizer)

        return optimizer, optimizer.solve(verbose=verbose)

    # p* over the recorded starts, then p*, δ* from there: with every start free at once,
    # a far parameter can leave the range the trajectories feel
    optimizer, result = solve_from(p0, with_starts=False)
    if starts == "fitted":
        optimizer, result = solve_from(result.z, with_starts=True)
    warn_unconverged(result)

    # e = x̂ − x over the deviation of each state, and its products e_k e_{k+1}
    e = optimizer.compiled.residual(result.z).reshape(-1, sys.n) * s
    e = e / scale_of(sys, trajectories, None)
    products = neighbour_products(e, segments)
    warn_poor_fit(products)

    # R = ∂r/∂z with unit columns = Q (U Σ Vᵀ)
    r, R = result.raw_result.fun, result.raw_result.jac
    size = np.linalg.norm(R, axis=0)
    size = np.where(size > 0.0, size, 1.0)
    _, sigma, Vt = np.linalg.svd(np.linalg.qr(R / size, mode="r"))
    sigma = np.pad(sigma, (0, len(Vt) - len(sigma)))

    # A null direction v, R v = 0, moves the decisions and not the trajectories
    is_null = sigma <= SEPARATION_TOL * sigma[0]
    warn_inseparable(Vt[is_null, :n_p], wrt, sys.params)

    # Cov(z) = σ² (RᵀR)⁻¹, (RᵀR)⁻¹ = V Σ⁻² Vᵀ on the unit columns, σ² = ‖r‖² / (N − n_z)
    # grown by (1 + ρ) / (1 − ρ) for an error that repeats, ρ from one sample to the next
    if not np.any(is_null):
        rho = np.clip(np.mean(products) / max(np.mean(e**2), 1e-300), 0.0, 0.99)
        variance = r @ r / max(1, len(r) - len(result.z)) * (1.0 + rho) / (1.0 - rho)
        deviation = np.sqrt(variance * np.sum((Vt.T / sigma) ** 2, axis=1))
        deviation = (optimizer.s * deviation / size)[:n_p]
        warn_uncertain(deviation, result.z[:n_p], p0, wrt, sys.params)

    fitted = fitted_copy(sys, result.z[:n_p], wrt)

    return fitted


###############################################################################
# Internal machinery
###############################################################################


def segments_of(trajectories, n_steps, hold):
    """
    The trajectories cut into segments of ``n_steps`` periods, grouped by length: a list of ``(t0, x, u)``.

    A group of ``B`` segments of ``N`` periods holds ``t0`` ``(B,)``, ``x``
    ``(B, N + 1, n)`` and ``u`` ``(B, N, m)``, one sample more on a linear hold. The end of a trajectory that ``n_steps`` does
    not divide is a shorter segment, so every sample is used once.
    """
    if n_steps is not None and (int(n_steps) != n_steps or n_steps < 1):
        raise ValueError(f"n_steps must be a positive whole number, got {n_steps!r}")

    require_one_of("hold", hold, ("zoh", "linear"))
    extra = 1 if hold == "linear" else 0

    groups = {}
    for traj in trajectories:
        N_traj = traj.n_samples - 1
        N = N_traj if n_steps is None else int(n_steps)
        for k in range(0, N_traj, N):
            end = min(k + N, N_traj)
            segment = (
                traj.t[k],
                traj.x[:, k : end + 1].T,
                traj.u[:, k : end + extra].T,
            )
            groups.setdefault(end - k, []).append(segment)

    return [tuple(np.stack(part) for part in zip(*group)) for group in groups.values()]


def residual_with_starts(residual_of, x0s):
    """The residual of ``z = (p, δ)``, the segments starting from ``x₀ + δ``."""
    n_x = x0s.size

    def residual(z):
        return residual_of(z[:-n_x], x0s + z[-n_x:].reshape(x0s.shape))

    return residual


def jacobian_with_starts(residual_of, x0s, segments):
    """``∂r/∂z`` of ``z = (p, δ)``: a segment reads its own start alone, so one derivative per state gives the blocks of every segment."""
    jax = require_jax()
    n = segments[0][1].shape[-1]

    # The segment each entry of r belongs to
    lengths = np.concatenate([np.full(len(x), x[0].size) for _, x, _ in segments])
    B = len(lengths)
    owner = np.repeat(np.arange(B), lengths)
    own = owner[:, None] == np.arange(B)

    def jac_residual(z):
        p, delta = z[: -B * n], z[-B * n :].reshape(B, n)

        # The starts of every segment moved together
        def shifted(p, shift):
            return residual_of(p, x0s + delta + shift)

        R_p, R_shift = jax.jacfwd(shifted, argnums=(0, 1))(p, np.zeros(n))

        # R = [∂r/∂p, ∂r/∂δ], ∂r/∂δ zero outside a segment's own block
        R_delta = (own[:, :, None] * R_shift[:, None, :]).reshape(len(owner), B * n)
        R = jax.numpy.concatenate([R_p, R_delta], axis=1)

        return R

    return jac_residual


def open_beyond(lower, upper, count):
    """The box of the parameters with ``count`` more decisions, free."""
    if lower is None:
        return None, None

    free = np.full(count, np.inf)

    return np.concatenate([lower, -free]), np.concatenate([upper, free])


def felt_sizes(residual, z0, sizes):
    """The ``sizes`` of the first decisions, one too small to be felt grown up to 1: a finite difference over it would read rounding alone."""
    sizes = np.array(sizes)
    r0 = residual(z0)

    for i in range(len(sizes)):
        step = np.zeros(len(z0))
        while sizes[i] < 1.0:
            step[i] = sizes[i]
            moved = np.max(np.abs(residual(z0 + step) - r0))
            if not moved < FELT:
                break
            sizes[i] = min(10.0 * sizes[i], 1.0)

    return sizes


def scale_of(sys, trajectories, scale):
    """The size of each state: ``scale`` checked, else its standard deviation over the trajectories (1 for a state that never moves)."""
    if scale is None:
        s = np.concatenate([np.asarray(traj.x) for traj in trajectories], axis=1).std(
            axis=1
        )
        return np.where(s > 0.0, s, 1.0)

    s = np.asarray(scale, dtype=float).reshape(-1)
    if s.shape != (sys.n,) or np.any(s <= 0.0):
        raise ValueError(
            f"scale must hold {sys.n} positive numbers, one per state of {sys.name}, "
            f"got {scale!r}"
        )

    return s


def simulate(model, x0s, us, t0s, dt, params, substeps, hold):
    """The states ``(B, N + 1, n)`` of ``B`` trajectories under recorded inputs, each from its own state and time: one ``vmap`` on JAX, a loop on NumPy."""

    def run(x0, u, t0):
        return model.rollout(x0, u, t0, dt, params, substeps=substeps, hold=hold)

    if model.backend == BACKEND_JAX:
        return require_jax().vmap(run)(x0s, us, t0s)

    return np.stack([run(x0, u, t0) for x0, u, t0 in zip(x0s, us, t0s)])


def fitted_copy(sys, z, wrt):
    """A copy of ``sys`` with the parameters ``wrt`` read from ``z``, without its last trajectory."""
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
    """Refuse a system that is not continuous: its trajectories are simulated from ``ẋ = f(x, u, t; p)``."""
    if not isinstance(sys, DynamicSystem) or sys.n == 0:
        raise TypeError(
            f"identify fits a continuous system with a state, got {type(sys).__name__}: "
            "for a sampled loop, fit its plant on traj.of('plant')"
        )


def require_trajectories_of(sys, trajectories):
    """Refuse a trajectory whose state or input is not of the system's size, or holds a value that is not finite."""
    for i, traj in enumerate(trajectories):
        if (traj.n, traj.m) != (sys.n, sys.m):
            raise ValueError(
                f"trajectory {i} has {traj.n} states and {traj.m} inputs, {sys.name} "
                f"has {sys.n} and {sys.m}; a loop's trajectory gives its plant's by "
                "traj.of('plant')"
            )
        if not (np.all(np.isfinite(traj.x)) and np.all(np.isfinite(traj.u))):
            raise ValueError(f"trajectory {i} holds a value that is not finite")


def require_open_bounds(bounds):
    """Refuse bounds that leave a parameter no room."""
    for path, (lower, upper) in (bounds or {}).items():
        if lower is None or upper is None:
            continue
        if np.any(np.asarray(lower) >= np.asarray(upper)):
            raise ValueError(
                f"the bounds of {path!r}, {(lower, upper)}, leave it no room: to hold "
                "it, set it in sys.params and leave it out of wrt"
            )


def require_finite_start(optimizer):
    """Refuse a start whose simulated trajectories diverge."""
    if not np.all(np.isfinite(optimizer.compiled.residual(optimizer.z0))):
        raise ValueError(
            "the trajectories simulated at the starting parameters diverge: start from "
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


def neighbour_products(e, segments):
    """The products ``e_k e_{k+1}`` of the error along each segment: their mean is the mean square of what repeats, noise independent from sample to sample averaging to zero."""
    products, i = [], 0
    for _, x, _ in segments:
        B, N, n = x.shape
        along = e[i : i + B * N].reshape(B, N, n)
        products.append((along[:, :-1] * along[:, 1:]).reshape(-1))
        i += B * N

    return np.concatenate(products)


def warn_poor_fit(products):
    """Warn when the fitted model misses the trajectories by more than noise, from the ``products`` of neighbouring errors: a wrong model's error repeats."""
    mean = np.mean(products)
    repeated = np.sqrt(max(0.0, mean))

    # Above three standard errors of the mean, so a loud white noise does not warn
    if repeated > POOR_FIT and mean > 3.0 * np.std(products) / np.sqrt(products.size):
        warnings.warn(
            f"the fitted model misses the trajectories by {repeated:.0%} of their standard "
            "deviation, noise apart: a poor local minimum (fit short segments first, "
            "n_steps=, then fit the result on longer ones), a sensor that "
            "drifts, or an effect the model lacks",
            stacklevel=3,
        )


def warn_inseparable(directions, wrt, params):
    """Warn when the trajectories do not separate some parameters, naming those that move along the null ``directions``."""
    if len(directions) == 0:
        return

    moved = np.any(np.abs(directions) > 1e-3, axis=0)
    names = paths_with(moved, wrt, params)

    warnings.warn(
        f"the trajectories do not separate {names}: other values fit "
        "equally well. Fix one of them (leave it out of wrt), or add a trajectory that "
        "excites them",
        stacklevel=3,
    )


def warn_uncertain(deviation, p, p0, wrt, params):
    """Warn when the scatter of the fit leaves a parameter's standard ``deviation`` large beside its size, ``|p|`` or its start's."""
    large = deviation > UNCERTAIN * np.maximum(np.abs(p), np.abs(p0))
    if not np.any(large):
        return

    warnings.warn(
        f"the trajectories leave {paths_with(large, wrt, params)} uncertain: the standard "
        f"deviation is over {UNCERTAIN:.0%} of the value. Add longer trajectories, or an "
        "input that excites them more",
        stacklevel=3,
    )


def paths_with(entries, wrt, params):
    """The paths of ``wrt`` that own one of the marked ``entries`` of ``z``, joined for a message."""
    sizes = [np.size(lookup(params, path)) for path in wrt]
    owner = np.repeat(np.arange(len(wrt)), sizes)

    return ", ".join(wrt[i] for i in np.unique(owner[entries]))
