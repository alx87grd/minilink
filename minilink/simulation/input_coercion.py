"""Simulation inputs: the initial state ``x0``, and a forced ``u`` as the solver's ``(m, n_pts)`` matrix."""

import numpy as np

###############################################################################
# Public API
###############################################################################


def coerce_forced_input(sys, times, u, port=None):
    """Return the sampled ``(m, n_pts)`` input matrix for a forced simulation.

    A simulation's ``u=`` accepts a callable ``u(t)``, a constant scalar or
    vector, or a full sampled matrix, optionally for a single named input port
    (the other ports hold their nominal values); each becomes the solver's
    sampled ``(m, n_pts)`` input matrix.

    Parameters
    ----------
    sys : System
        Provides ``m``, input ports, and nominal port values.
    times : ndarray
        Time samples; callables are evaluated at each entry.
    u : callable, scalar, or array_like
        Full input ``u(t)`` / constant / ``(dim, n_pts)`` matrix — for the
        whole input vector, or for one port when ``port`` is given.
    port : str, optional
        Name of the single forced input port.
    """
    n_pts = len(times)

    # The whole input vector forced
    if port is None:
        return coerce_forced_signal(u, sys.m, times, "u")

    # One port forced
    port_id = port
    port = sys.inputs[port_id]
    port_slice = sys.get_input_port_slice(port_id)

    # The other ports held at their nominal values, the forced port's rows replaced
    u_nominal = sys.u_nominal.reshape(sys.m, 1)
    u_traj = np.repeat(u_nominal, n_pts, axis=1)
    u_traj[port_slice, :] = coerce_forced_signal(
        u,
        port.dim,
        times,
        f"u for input port '{port_id}'",
    )

    return validate_forced_u_traj(u_traj, sys.m, n_pts)


def validate_forced_u_traj(u_traj, m, n_pts):
    """Validate a full sampled input matrix against ``(m, n_pts)``."""
    u = np.asarray(u_traj, dtype=float)
    expected_shape = (m, n_pts)
    if u.ndim != 2 or u.shape != expected_shape:
        raise ValueError(f"u_traj must have shape {expected_shape}")
    if not np.all(np.isfinite(u)):
        raise ValueError("u_traj must contain only finite values")

    return u


def require_x0(x0, n, *, label="x0"):
    """Refuse an initial state that is not a finite 1-D vector ``(n,)``; return it as floats.

    ``label`` names the state in the refusal (``x0``).
    """
    x0_arr = np.asarray(x0, dtype=float)
    if x0_arr.ndim != 1:
        raise ValueError(f"{label} must be a 1-D array with shape ({n},)")
    if x0_arr.shape[0] != n:
        raise ValueError(f"{label} must have shape ({n},)")
    if not np.all(np.isfinite(x0_arr)):
        raise ValueError(f"{label} must contain only finite values")
    return x0_arr


###############################################################################
# Internal machinery
###############################################################################


def coerce_forced_signal(data, expected_dim, times, label):
    """One signal of ``expected_dim`` rows on ``times``: sampled from a callable or broadcast from an array."""
    if callable(data):
        signal = sample_forced_callable(data, expected_dim, times, label)
    else:
        signal = coerce_forced_array(data, expected_dim, len(times), label)

    if not np.all(np.isfinite(signal)):
        raise ValueError(f"{label} must contain only finite values")

    return signal


def sample_forced_callable(fn, expected_dim, times, label):
    """``fn(t)`` at every time, one column each; a value of another size is refused."""
    samples = np.zeros((expected_dim, len(times)), dtype=float)

    for i, ti in enumerate(times):
        value = np.asarray(fn(float(ti)), dtype=float)
        if expected_dim == 1 and value.ndim == 0:
            samples[0, i] = float(value)
            continue
        if value.reshape(-1).shape[0] != expected_dim:
            raise ValueError(f"{label} callable returned wrong dimension at t={ti}")
        samples[:, i] = value.reshape(expected_dim)

    return samples


def coerce_forced_array(data, expected_dim, n_pts, label):
    """A scalar, a vector or a ``(dim, n_pts)`` matrix as the ``(dim, n_pts)`` matrix."""
    arr = np.asarray(data, dtype=float)
    expected_shape = (expected_dim, n_pts)

    # A scalar: the one input held constant
    if arr.ndim == 0:
        if expected_dim != 1:
            raise ValueError(f"{label} must have shape {expected_shape}")
        signal = np.full((1, n_pts), float(arr), dtype=float)
        return signal

    # A vector: the samples of the one input, or a constant input vector
    if arr.ndim == 1:
        if expected_dim == 1 and arr.shape[0] == n_pts:
            return arr.reshape(1, n_pts)
        if arr.shape[0] == expected_dim:
            column = arr.reshape(expected_dim, 1)
            signal = np.repeat(column, n_pts, axis=1)
            return signal
        raise ValueError(sampled_shape_error(label, expected_shape, arr.shape))

    # A matrix: the samples themselves
    if arr.ndim == 2 and arr.shape == expected_shape:
        return arr

    raise ValueError(sampled_shape_error(label, expected_shape, arr.shape))


def sampled_shape_error(label, expected_shape, shape) -> str:
    """The refusal of a sampled input off the simulation's grid, naming the grid's keywords."""
    text = f"{label} must have shape {expected_shape}, got {shape}"
    dim, n_pts = expected_shape
    n_given = shape[-1]

    # The right rows (or the one input's vector of samples), the wrong sample count
    samples = (len(shape) == 2 and shape[0] == dim) or (len(shape) == 1 and dim == 1)
    if not samples or n_given == n_pts:
        return text

    # A sample count off the grid: the simulation's grid is the caller's to choose
    return (
        f"{text}: a sampled input has one column per time of the simulation's grid ({n_pts} "
        f"here); run on a grid of {n_given} samples (n_samples={n_given}, or the dt "
        "that gives it), or give u as a function u(t)"
    )
