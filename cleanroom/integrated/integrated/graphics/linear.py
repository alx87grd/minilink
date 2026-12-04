"""The linear-analysis pictures of one channel, drawn from the analysis verbs' arrays."""

import numpy as np

from .figures import axes_of, finish


def draw_bode(w, magnitude_db, phase_deg, *, margins=None, ax=None, title=None, figsize=None,
              show=True):
    """Gain and phase against ``w`` on two stacked axes; ``margins`` (gm_db, pm_deg, wg, wp) marked."""
    fig, axes = axes_of(ax, rows=2, figsize=figsize or (7.0, 5.0))
    axes[0].semilogx(w, magnitude_db)
    axes[1].semilogx(w, phase_deg)
    axes[0].set_ylabel("Magnitude [dB]")
    axes[1].set_ylabel("Phase [deg]")
    axes[1].set_xlabel("Frequency [rad/s]")

    if margins is not None:
        gm, pm, wg, wp = margins
        axes[0].axhline(0.0, color="0.5", linestyle="--")
        axes[1].axhline(-180.0, color="0.5", linestyle="--")
        if np.isfinite(wg):
            axes[0].axvline(wg, color="tab:red", linestyle=":")
        if np.isfinite(wp):
            axes[1].axvline(wp, color="tab:red", linestyle=":")
        axes[0].set_title(f"Gm = {gm:.3g} dB, Pm = {pm:.3g} deg", fontsize=9)

    return finish(fig, axes, title=title, show=show)


def draw_pzmap(zeros, poles, *, ax=None, title=None, figsize=None, show=True, unit_circle=False, radius=None):
    """Poles as crosses and zeros as circles in the complex plane; ``radius`` frames the roots within it of the origin."""
    fig, ax = axes_of(ax, figsize=figsize)
    zero_axes(ax)
    if unit_circle:
        theta = np.linspace(0, 2 * np.pi, 200)
        ax.plot(np.cos(theta), np.sin(theta), color="0.6", linestyle="--")
    ax.plot(np.real(poles), np.imag(poles), "x", color="tab:red", markersize=9, label="poles")
    ax.plot(np.real(zeros), np.imag(zeros), "o", color="tab:blue", fillstyle="none",
            markersize=9, label="zeros")
    ax.set_xlabel("Real")
    ax.set_ylabel("Imaginary")
    ax.legend()
    if radius is not None:
        ax.set_xlim(-1.1 * radius, 1.1 * radius)
        ax.set_ylim(-1.1 * radius, 1.1 * radius)

    return finish(fig, ax, title=title, show=show)


def draw_root_locus(gains, roots, zeros, poles, *, ax=None, title=None, figsize=None, show=True):
    """Each branch of the closed-loop roots over the gain, the open-loop poles and zeros marked."""
    fig, ax = axes_of(ax, figsize=figsize)
    zero_axes(ax)
    for branch in np.atleast_2d(roots).T:
        ax.plot(np.real(branch), np.imag(branch))
    ax.plot(np.real(poles), np.imag(poles), "x", color="k", markersize=9)
    ax.plot(np.real(zeros), np.imag(zeros), "o", color="k", fillstyle="none", markersize=9)
    ax.set_xlabel("Real")
    ax.set_ylabel("Imaginary")

    return finish(fig, ax, title=title, show=show)


def draw_step(t, y, *, info=None, ax=None, title=None, figsize=None, show=True):
    """The step response, its final value and settling band marked."""
    fig, ax = axes_of(ax, figsize=figsize)
    ax.plot(t, y)
    if info is not None and np.isfinite(info.get("final_value", np.nan)):
        ax.axhline(info["final_value"], color="0.5", linestyle="--")
    if info is not None and np.isfinite(info.get("peak", np.nan)):
        # The peak, and the rise time, settling time and overshoot under the response
        ax.plot([info["peak_time"]], [info["peak"]], "o", fillstyle="none", markersize=8, color="C0")
        note = "\n".join(f"{name} = {info[key]:.3g} {unit}" for name, key, unit in
                         (("Rise time", "rise_time", "s"), ("Settling time", "settling_time", "s"),
                          ("Overshoot", "overshoot", "%")) if np.isfinite(info.get(key, np.nan)))
        ax.text(0.55, 0.04, note, transform=ax.transAxes)
    ax.set_xlabel("Time [s]")
    ax.set_ylabel("y")

    return finish(fig, ax, title=title, show=show)


def zero_axes(ax):
    ax.axhline(0.0, color="0.7", linewidth=0.8)
    ax.axvline(0.0, color="0.7", linewidth=0.8)
