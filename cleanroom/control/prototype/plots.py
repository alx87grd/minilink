"""The region of attraction, the modal motion, and the figures of the linear verbs (arrays handed to matplotlib)."""

import numpy as np
import scipy.linalg

from minilink.core.fields import EllipsoidSet
from minilink.core.trajectory import Trajectory
from minilink.graphical.common.plot_result import PlotResult

from . import analysis
from .linearization import linearize, point_of

###############################################################################
# Public API
###############################################################################


def region_of_attraction(
    sys, x_bar=None, u_bar=None, *, Q=None, n_directions=500, n_radii=200
):
    """An estimate of the region of attraction: the ellipse ``{V ≤ c}``, ``V = (x − x̄)ᵀ P (x − x̄)``.

    ``P`` solves the Lyapunov equation ``AᵀP + PA = −Q``; ``c`` is the least ``V`` of
    the samples where ``V̇ = 2 (x − x̄)ᵀ P f(x, ū) ≥ 0``, capped by the state box.
    Samples, not a proof: the estimate can be too large between them.
    """
    x_bar, u_bar = point_of(sys, x_bar, u_bar)
    A = linearize(sys, x_bar, u_bar).A()
    n = A.shape[0]
    Q = np.eye(n) if Q is None else np.asarray(Q, dtype=float)
    evaluator = sys.compile()

    # AᵀP + PA = −Q
    P = scipy.linalg.solve_continuous_lyapunov(A.T, -Q)

    # The samples: rays x = x̄ + r P^(−1/2) s, s on the unit sphere, V = r²
    rng = np.random.default_rng(0)
    s = rng.normal(size=(n_directions, n))
    s /= np.linalg.norm(s, axis=1, keepdims=True)
    P_inv_half = np.linalg.inv(scipy.linalg.sqrtm(P).real)
    c_box = box_level(sys, x_bar, P)
    r = np.sqrt(np.minimum(c_box, 1e6)) * np.linspace(0.0, 1.0, n_radii + 1)[1:]

    # c: the least V along each ray where V̇ = 2 (x − x̄)ᵀ P f(x, ū) ≥ 0
    c = c_box
    for direction in s:
        for r_k in r:
            dx = r_k * P_inv_half @ direction
            V_dot = 2.0 * dx @ P @ evaluator.f(x_bar + dx, u_bar)
            if V_dot >= 0.0:
                c = min(c, r_k**2)
                break

    region = EllipsoidSet.from_matrix(x_bar, P, c)

    return region


def modal_trajectory(
    sys, x_bar=None, u_bar=None, *, mode=0, amplitude=1.0, tf=None, n_samples=2001
):
    """The motion of one mode of the linear model, ``x(t) = x̄ + a Re(vᵢ e^{λᵢ t})``, as a ``Trajectory``."""
    lin = linearize(sys, x_bar, u_bar)
    eigenvalues, eigenvectors = np.linalg.eig(lin.A())
    lam = eigenvalues[mode]
    v = eigenvectors[:, mode]
    tf = 4 * np.pi / max(abs(lam), 1e-3) if tf is None else tf
    t = np.linspace(0.0, tf, n_samples)

    # x(t) = x̄ + a Re(v e^{λt})
    x = lin.x_bar[:, None] + amplitude * np.real(v[:, None] * np.exp(lam * t[None, :]))
    u = np.repeat(lin.u_bar[:, None], t.size, axis=1)

    return Trajectory(t, x, u)


def plot_bode(
    sys, x_bar=None, u_bar=None, *, of=None, wrt=None, w=None, margins=True, show=True
):
    """The Bode diagram of one channel, the margins marked."""
    w, magnitude_db, phase_deg = analysis.bode(sys, x_bar, u_bar, of=of, wrt=wrt, w=w)
    fig, (ax_mag, ax_phase) = new_figure(2)
    ax_mag.semilogx(w, magnitude_db)
    ax_phase.semilogx(w, phase_deg)
    if margins:
        gm, pm, w_pc, w_gc = analysis.margins(sys, x_bar, u_bar, of=of, wrt=wrt)
        ax_mag.set_title(f"gm = {gm:.3g}, pm = {pm:.3g}°")
        for wk in (w_pc, w_gc):
            if np.isfinite(wk):
                ax_mag.axvline(wk, linestyle=":")
                ax_phase.axvline(wk, linestyle=":")
    ax_mag.set_ylabel("|G| [dB]")
    ax_phase.set_ylabel("phase [deg]")
    ax_phase.set_xlabel("ω [rad/s]")
    return finished(fig, [ax_mag, ax_phase], show)


def plot_pzmap(sys, x_bar=None, u_bar=None, *, of=None, wrt=None, show=True):
    """The poles (×) and zeros (○) of one channel."""
    zeros, poles, _ = analysis.pzmap(sys, x_bar, u_bar, of=of, wrt=wrt)
    fig, (ax,) = new_figure(1)
    ax.plot(poles.real, poles.imag, "x", label="poles")
    ax.plot(zeros.real, zeros.imag, "o", fillstyle="none", label="zeros")
    ax.axhline(0.0, color="k", lw=0.5)
    ax.axvline(0.0, color="k", lw=0.5)
    ax.set_xlabel("Re")
    ax.set_ylabel("Im")
    ax.legend()
    return finished(fig, ax, show)


def plot_root_locus(
    sys, x_bar=None, u_bar=None, *, of=None, wrt=None, gains=None, show=True
):
    """The branches of the closed-loop poles as the gain grows."""
    gains, roots = analysis.root_locus(sys, x_bar, u_bar, of=of, wrt=wrt, gains=gains)
    zeros, poles, _ = analysis.pzmap(sys, x_bar, u_bar, of=of, wrt=wrt)
    fig, (ax,) = new_figure(1)
    for branch in roots.T:
        ax.plot(branch.real, branch.imag)
    ax.plot(poles.real, poles.imag, "x")
    ax.plot(zeros.real, zeros.imag, "o", fillstyle="none")
    ax.set_xlabel("Re")
    ax.set_ylabel("Im")
    return finished(fig, ax, show)


def plot_step_response(
    sys, x_bar=None, u_bar=None, *, of=None, wrt=None, tf=None, show=True
):
    """The unit-step response of one channel."""
    t, y = analysis.step_response(sys, x_bar, u_bar, of=of, wrt=wrt, tf=tf)
    fig, (ax,) = new_figure(1)
    ax.plot(t, y)
    ax.set_xlabel("t [s]")
    ax.set_ylabel("y")
    return finished(fig, ax, show)


def plot_nyquist(sys, x_bar=None, u_bar=None, *, of=None, wrt=None, show=True):
    """``L(jω)`` for ``ω`` from −∞ to ∞, and the critical point −1."""
    w, G = analysis.frequency_response(sys, x_bar, u_bar, of=of, wrt=wrt)
    fig, (ax,) = new_figure(1)
    ax.plot(G.real, G.imag)
    ax.plot(G.real, -G.imag, linestyle="--")
    ax.plot([-1.0], [0.0], "r+")
    ax.set_xlabel("Re")
    ax.set_ylabel("Im")
    return finished(fig, ax, show)


def plot_region_of_attraction(sys, region, x_axis=0, y_axis=1, show=True):
    """The ellipse of ``region`` over the phase portrait of ``sys``."""
    center = np.asarray(region.params["center"])
    P = np.asarray(region.params["P"])
    c = float(region.params["level"])
    fig, (ax,) = new_figure(1)

    # The ellipse's slice through the center in the two axes
    axes = [x_axis, y_axis]
    P2 = P[np.ix_(axes, axes)]
    angle = np.linspace(0.0, 2.0 * np.pi, 200)
    circle = np.stack([np.cos(angle), np.sin(angle)])
    ellipse = np.sqrt(c) * np.linalg.inv(scipy.linalg.sqrtm(P2).real) @ circle
    ax.plot(center[x_axis] + ellipse[0], center[y_axis] + ellipse[1], "r")

    # The phase portrait around it
    evaluator = sys.compile()
    u_bar = np.asarray(sys.u_nominal, dtype=float)
    half = 1.5 * np.abs(ellipse).max(axis=1)
    X, Y = np.meshgrid(
        np.linspace(center[x_axis] - half[0], center[x_axis] + half[0], 21),
        np.linspace(center[y_axis] - half[1], center[y_axis] + half[1], 21),
    )
    U = np.zeros_like(X)
    V = np.zeros_like(X)
    for idx in np.ndindex(X.shape):
        x = center.copy()
        x[x_axis] = X[idx]
        x[y_axis] = Y[idx]
        dx = evaluator.f(x, u_bar)
        U[idx] = dx[x_axis]
        V[idx] = dx[y_axis]
    ax.streamplot(X, Y, U, V, color="0.6")
    return finished(fig, ax, show)


###############################################################################
# Internal machinery
###############################################################################


def box_level(sys, x_bar, P):
    """The largest level ``c`` whose ellipse stays in the state box, ``c = minᵢ (hᵢ)² / (P⁻¹)ᵢᵢ``."""
    lower = np.asarray(sys.state.lower, dtype=float)
    upper = np.asarray(sys.state.upper, dtype=float)
    half = np.minimum(x_bar - lower, upper - x_bar)
    P_inv = np.linalg.inv(P)
    levels = half**2 / np.diag(P_inv)
    return float(np.min(levels)) if np.all(np.isfinite(levels)) else np.inf


def new_figure(n_rows):
    """A matplotlib figure of ``n_rows`` panels."""
    # Lazy import: the graphics load on first use, not with the analysis
    import matplotlib.pyplot as plt

    fig, axes = plt.subplots(n_rows, 1, sharex=n_rows > 1)
    return fig, np.atleast_1d(axes)


def finished(fig, axes, show):
    """The figure's record, shown when asked."""
    result = PlotResult("matplotlib", fig, axes)
    if show:
        result.show()
    return result
