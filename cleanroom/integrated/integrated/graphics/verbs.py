"""The drawing verbs a system answers, on the integrated graphics.

Each verb computes with its tool (the run, the analysis verbs, the grid) and draws with this
package: one function per picture, matplotlib directly, no figure description. ``activate``
puts these bodies on the facade classes (``SystemPlotting``, ``SystemAnimation``, ...), so
``sys.plot_trajectory()`` reads as today.

``renderer="plotly"`` on a line plot and ``renderer=None`` are today's path, borrowed (round 2
keeps Plotly on the line plots through a three-layer line description, not built here); each
such call is counted in ``BORROWED_CALLS``.
"""

import numpy as np

from . import animation, diagram, fields, linear, phase_plane, signals
from .figures import axes_of, finish

# (verb, renderer) -> calls that went to today's drawing
BORROWED_CALLS = {}

###############################################################################
# On every system
###############################################################################


def plot_trajectory(sys, traj=None, *, signals=None, title=None, figsize=None, renderer="matplotlib",
                    show=True, ax=None):
    """The run's signals against time, one axes per component: the state and input by default."""
    if renderer != "matplotlib":
        return borrowed("plot_trajectory", renderer)(sys, traj, signals=signals, title=title,
                                                     figsize=figsize, renderer=renderer, show=show, ax=ax)
    traj = run_of(sys, traj)
    t, rows = channels(sys, traj, signals)
    return signals_module().draw_signals(t, rows, ax=ax, figsize=figsize, title=title, show=show)


def animate(sys, traj=None, *, speed=1.0, is_3d=False, scene_title=None, camera=None, overlays=None,
            renderer="matplotlib", show=True):
    """The run played back, its frames drawn from the system's skin."""
    if renderer not in animation.RENDERERS:
        return borrowed("animate", renderer)(sys, traj, speed=speed, is_3d=is_3d, scene_title=scene_title,
                                             camera=camera, overlays=overlays, renderer=renderer, show=show)
    require_constant_camera(camera)
    traj = run_of(sys, traj)
    return animation.animate(sys, traj, renderer=renderer, overlays=overlays, speed=speed, camera=camera,
                             show=show, title=scene_title)


def render(sys, x, u, t, *, is_3d=False, camera=None, overlays=None, renderer="matplotlib", show=True):
    """The system drawn at ``(x, u, t)``: a one-sample ``animate``."""
    require_constant_camera(camera)
    return animation.render(sys, x, u, t, renderer=renderer, overlays=overlays, camera=camera, show=show)


def plot_diagram(sys, *, expand=True, show=True):
    """The block diagram: Graphviz, one table per block, a nested diagram as a cluster."""
    return diagram.plot_diagram(sys, expand=expand, show=show)


###############################################################################
# On a dynamic system
###############################################################################


def plot_phase_plane(sys, traj=None, *, x_axis=0, y_axis=None, u=None, x_ref=None, t=0.0, bounds=None,
                     grid_shape=(21, 21), params=None, title=None, streamplot=False, figsize=None,
                     renderer="matplotlib", show=True, ax=None):
    """The vector field ``f(x, u)`` on two state axes, the run over it."""
    if renderer != "matplotlib":
        return borrowed("plot_phase_plane", renderer)(
            sys, traj, x_axis=x_axis, y_axis=y_axis, u=u, x_ref=x_ref, t=t, bounds=bounds,
            grid_shape=grid_shape, params=params, title=title, streamplot=streamplot, figsize=figsize,
            renderer=renderer, show=show, ax=ax)
    traj = sys.traj if traj is None else traj
    y_axis = (1 if sys.n > 1 else 0) if y_axis is None else y_axis
    u = np.asarray(sys.u_nominal if u is None else u, float)
    x_ref = np.asarray(sys.state.nominal_value if x_ref is None else x_ref, float)

    # The window: the given bounds, else the state box, else the run's extent
    if bounds is None:
        bounds = [axis_range(sys, traj, i) for i in (x_axis, y_axis)]

    X, Y, U, V = phase_plane.field_on_grid(lambda x: sys.f(x, u, t, params), x_ref, x_axis, y_axis,
                                           bounds, grid_shape)
    runs = [] if traj is None else [(np.asarray(traj.x[x_axis]), np.asarray(traj.x[y_axis]))]
    labels = [axis_label(sys, i) for i in (x_axis, y_axis)]

    return phase_plane.draw_phase_plane(X, Y, U, V, runs=runs, labels=labels, streamplot=streamplot,
                                        ax=ax, figsize=figsize, title=title or f"Phase plane for {sys.name}",
                                        show=show)


def animate_modal(sys, x_bar=None, u_bar=None, t=0.0, params=None, *, mode="all", method="auto", eps=1e-6,
                  amplitude=1.0, tf=None, n_samples=2001, speed=3.0, is_3d=False, renderer="matplotlib",
                  show=True):
    """Each mode ``x(t) = x̄ + Re{v e^{λt}}`` played on the system's own skin."""
    from minilink.analysis.modal import modal_analysis, mode_horizon, operating_point
    from minilink.core.trajectory import Trajectory

    x_bar, u_bar, params = operating_point(sys, x_bar, u_bar, params)
    poles, modes = modal_analysis(sys, x_bar, u_bar, t, params, method=method, eps=eps)

    indices = range(len(poles)) if mode == "all" else [int(mode)]
    clips = []
    for i in indices:
        time = np.linspace(0.0, mode_horizon(poles[i], tf), n_samples)
        x = x_bar[:, None] + amplitude * np.real(modes[:, i][:, None] * np.exp(poles[i] * time))
        u = np.tile(u_bar[:, None], (1, n_samples))
        title = f"Mode {i}: {poles[i].real:.1f}{poles[i].imag:+.1f}j"
        clips.append(animate(sys, Trajectory(t=time, x=x, u=u), speed=speed, renderer=renderer, show=show,
                             scene_title=title))

    return clips if mode == "all" else clips[0]


###############################################################################
# The linear-analysis pictures of one channel: the analysis verbs' arrays, drawn
###############################################################################


def plot_bode(sys, x_bar=None, u_bar=None, t=0.0, params=None, *, of=None, wrt=None, w=None, n_samples=200,
              margins=True, method="auto", eps=1e-6, title=None, figsize=None, renderer="matplotlib", show=True,
              ax=None):
    """Gain and phase of one channel against ω, the margins marked."""
    from minilink.analysis import frequency as F

    if renderer != "matplotlib":
        return borrowed("plot_bode", renderer)(sys, x_bar, u_bar, t, params, of=of, wrt=wrt, w=w,
                                               n_samples=n_samples, margins=margins, method=method, eps=eps,
                                               title=title, figsize=figsize, renderer=renderer, show=show, ax=ax)
    channel = dict(of=of, wrt=wrt, method=method, eps=eps)
    w, magnitude_db, phase_deg = F.bode(sys, x_bar, u_bar, t, params, w=w, n_samples=n_samples, **channel)
    marks = None
    if margins:
        gm, pm, w_pc, w_gc = F.margins(sys, x_bar, u_bar, t, params, **channel)
        marks = (20.0 * np.log10(gm), pm, w_pc, w_gc)

    return linear.draw_bode(w, magnitude_db, phase_deg, margins=marks, ax=ax, figsize=figsize,
                            title=title or "Bode Diagram", show=show)


def plot_pzmap(sys, x_bar=None, u_bar=None, t=0.0, params=None, *, of=None, wrt=None, method="auto", eps=1e-6,
               minimal=None, radius=None, title=None, figsize=None, renderer="matplotlib", show=True, ax=None):
    """Poles and zeros of one channel in the complex plane (``minimal`` as in ``pzmap``)."""
    from minilink.analysis import frequency as F

    if renderer != "matplotlib":
        return borrowed("plot_pzmap", renderer)(sys, x_bar, u_bar, t, params, of=of, wrt=wrt, method=method,
                                                eps=eps, minimal=minimal, radius=radius, title=title,
                                                figsize=figsize, renderer=renderer, show=show, ax=ax)
    z, p, _ = F.pzmap(sys, x_bar, u_bar, t, params, of=of, wrt=wrt, method=method, eps=eps, minimal=minimal)
    return linear.draw_pzmap(z, p, ax=ax, figsize=figsize, title=title or "Pole-Zero Map", show=show, radius=radius)


def plot_root_locus(sys, x_bar=None, u_bar=None, t=0.0, params=None, *, of=None, wrt=None, gains=None,
                    method="auto", eps=1e-6, title=None, figsize=None, renderer="matplotlib", show=True, ax=None):
    """The closed-loop roots of one channel over the gain."""
    from minilink.analysis import frequency as F

    if renderer != "matplotlib":
        return borrowed("plot_root_locus", renderer)(sys, x_bar, u_bar, t, params, of=of, wrt=wrt, gains=gains,
                                                     method=method, eps=eps, title=title, figsize=figsize,
                                                     renderer=renderer, show=show, ax=ax)
    channel = dict(of=of, wrt=wrt, method=method, eps=eps)
    k, roots = F.root_locus(sys, x_bar, u_bar, t, params, gains=gains, **channel)
    z, p, _ = F.pzmap(sys, x_bar, u_bar, t, params, **channel)
    return linear.draw_root_locus(k, roots, z, p, ax=ax, figsize=figsize, title=title or "Root Locus", show=show)


def plot_step_response(sys, x_bar=None, u_bar=None, t=0.0, params=None, *, of=None, wrt=None, tf=None,
                       n_samples=500, method="auto", eps=1e-6, title=None, figsize=None, renderer="matplotlib",
                       show=True, ax=None):
    """The unit-step response of one channel, its final value marked."""
    from minilink.analysis.time_response import step_info, step_response

    if renderer != "matplotlib":
        return borrowed("plot_step_response", renderer)(sys, x_bar, u_bar, t, params, of=of, wrt=wrt, tf=tf,
                                                        n_samples=n_samples, method=method, eps=eps,
                                                        title=title, figsize=figsize, renderer=renderer,
                                                        show=show, ax=ax)
    time, y = step_response(sys, x_bar, u_bar, t, params, of=of, wrt=wrt, tf=tf, n_samples=n_samples,
                            method=method, eps=eps)
    return linear.draw_step(time, y, info=step_info(time, y), ax=ax, figsize=figsize,
                            title=title or "Step Response", show=show)


###############################################################################
# A grid planner's tables: value iteration's cost-to-go and law on the grid's nodes
###############################################################################


def plot_grid_cost_to_go(grid, J, *, jmax=None, x_axis=0, y_axis=1, anchor=None, vmin=0.0, is_3d=False,
                         trajectory=None, cmap="YlOrRd", title="Cost-to-go", figsize=None, renderer="matplotlib",
                         show=True, ax=None, **options):
    """``J`` on a slice of the grid through ``anchor``: a heatmap, or a surface when ``is_3d``."""
    if renderer != "matplotlib" or not np.isscalar(x_axis) or options:
        return borrowed("plot_grid_cost_to_go", renderer)(
            grid, J, jmax=jmax, x_axis=x_axis, y_axis=y_axis, anchor=anchor, vmin=vmin, is_3d=is_3d,
            trajectory=trajectory, cmap=cmap, title=title, figsize=figsize, renderer=renderer, show=show, ax=ax,
            **options)
    x_levels, y_levels, Z = grid_slice(grid, J, x_axis, y_axis, anchor)
    if is_3d:
        Z = np.clip(Z, 0.0, np.inf if jmax is None else jmax)
    return fields.draw_heatmap(x_levels, y_levels, Z, vmin=vmin, vmax=jmax, cmap=cmap, colorbar="J",
                               runs=runs_of(trajectory, x_axis, y_axis), is_3d=is_3d,
                               labels=grid_labels(grid, x_axis, y_axis), ax=ax, figsize=figsize, title=title,
                               show=show)


def plot_grid_control_law(grid, pi, *, u_axis=0, x_axis=0, y_axis=1, anchor=None, trajectory=None, cmap="bwr",
                          title=None, figsize=None, renderer="matplotlib", show=True, ax=None, **options):
    """One input of the greedy law on a slice of the grid, its colour scale the input's bounds."""
    if renderer != "matplotlib" or not np.isscalar(x_axis) or not np.isscalar(u_axis) or options:
        return borrowed("plot_grid_control_law", renderer)(
            grid, pi, u_axis=u_axis, x_axis=x_axis, y_axis=y_axis, anchor=anchor, trajectory=trajectory, cmap=cmap,
            title=title, figsize=figsize, renderer=renderer, show=show, ax=ax, **options)
    # The input of each node's action, its colour scale the input's bounds
    if hasattr(grid, "input_from_policy"):
        u = grid.input_from_policy(pi)[:, u_axis]
        lower, upper = grid.u_lb[u_axis], grid.u_ub[u_axis]
    else:
        actions = np.asarray(grid.actions)
        u = actions[np.asarray(pi), u_axis]
        lower, upper = actions[:, u_axis].min(), actions[:, u_axis].max()
    x_levels, y_levels, Z = grid_slice(grid, u, x_axis, y_axis, anchor)
    return fields.draw_heatmap(x_levels, y_levels, Z, vmin=lower, vmax=upper, cmap=cmap, colorbar="u",
                               runs=runs_of(trajectory, x_axis, y_axis), labels=grid_labels(grid, x_axis, y_axis),
                               ax=ax, figsize=figsize, title=f"Control law u[{u_axis}]" if title is None else title,
                               show=show)


def grid_slice(grid, values, x_axis, y_axis, anchor):
    """A node table on the plane of two state axes, the others at ``anchor``: the grid's own slice."""
    table = grid.grid_from_array(values)
    if anchor is None:
        Z = grid.slice_2d(table, x_axis, y_axis)
    else:
        Z = grid.slice_2d(table, x_axis, y_axis, anchor=anchor)
    return grid.x_levels[x_axis], grid.x_levels[y_axis], Z


def runs_of(trajectory, x_axis, y_axis):
    return [] if trajectory is None else [(np.asarray(trajectory.x[x_axis]), np.asarray(trajectory.x[y_axis]))]


def grid_labels(grid, x_axis, y_axis):
    sys = grid.sys if hasattr(grid, "sys") else grid.problem.sys
    return [axis_label(sys, x_axis), axis_label(sys, y_axis)]


###############################################################################
# What the verbs share
###############################################################################


def run_of(sys, traj):
    """The run passed, else the last one computed, else a fresh one."""
    if traj is None:
        traj = sys.traj
    if traj is None:
        traj = sys.compute_trajectory(show=False, verbose=False)
    return traj


def channels(sys, traj, names):
    """The named signals of a run: ``t`` and, per signal, its rows, labels, units and colour.

    The names are today's (``x``, ``u``, ``"block:port"``, a nested ``"a/b:port"``, a
    ``(block, port)`` pair, an output, an input, a state label); resolving them reads
    today's naming helpers.
    """
    from minilink.core.diagram import DiagramSystem
    from minilink.graphical.signals import time_signals as names_
    from minilink.graphical.signals.signal_colors import (
        color_for_signal,
        is_internal_signal,
    )

    requested = names_.normalize_plot_signals(sys, names_.resolve_plot_signals(sys) if names is None else names)

    # A block nested in a sub-diagram, sampled level by level
    nested = {}
    for name in requested:
        if "/" in name.split(":", 1)[0] and not traj.has_signal(name):
            values, labels, units = names_.nested_signal(sys, traj, name)
            traj = traj.with_signals({name: values})
            nested[name] = (labels, units)

    # A block's output the run did not record
    if isinstance(sys, DiagramSystem):
        missing = [n for n in requested if ":" in n and not traj.has_signal(n)
                   and n.split(":", 1)[0] in sys.subsystems
                   and n.split(":", 1)[1] in sys.subsystems[n.split(":", 1)[0]].outputs]
        if missing:
            traj = sys.reconstruct_internal_signals(traj, ports=missing)

    # An output, input or state label of this system
    for name in requested:
        if name not in ("x", "u") and not traj.has_signal(name):
            sampled = names_.system_channel_samples(sys, traj, name)
            if sampled is not None:
                traj = traj.with_signals({name: sampled})

    rows, internal = [], 0
    for name in requested:
        names_.require_known_signal(sys, traj, name, nested)
        if name == "x":
            values = np.asarray(traj.x, float)
            labels = names_.labels_for_vector(sys.state.labels, len(values), "x")
            units = names_.units_for_vector(sys.state.units, len(values))
        elif name == "u":
            values = np.asarray(traj.u, float)
            input_labels, input_units = sys.get_all_input_labels_and_units()
            labels = names_.labels_for_vector(input_labels, len(values), "u")
            units = names_.units_for_vector(input_units, len(values))
        elif name in nested:
            values = np.asarray(traj.signal(name), float)
            labels, units = nested[name]
        else:
            values = np.asarray(traj.signal(name), float)
            labels, units = names_.labels_and_units_for_extra_signal(sys, name, len(values))

        index = internal if is_internal_signal(name) else None
        internal += is_internal_signal(name)
        for i, row in enumerate(values):
            style = color_for_signal(name, component=i, n_components=len(values), internal_index=index)
            rows.append((row, signals_module().label_of(labels[i], units[i]), style))

    return np.asarray(traj.t, float), rows


def signals_module():
    return signals


def axis_label(sys, i):
    return signals.label_of(sys.state.labels[i], sys.state.units[i])


def axis_range(sys, traj, i):
    """The state's bounds on axis ``i`` when finite; else the run's span padded by 5 %; else ±10."""
    lo, hi = float(sys.state.lower[i]), float(sys.state.upper[i])
    if np.isfinite(lo) and np.isfinite(hi) and lo < hi:
        return lo, hi
    if traj is None:
        return -10.0, 10.0
    values = np.asarray(traj.x[i], float)
    lo, hi = float(values.min()), float(values.max())
    pad = 0.05 * (hi - lo) if hi > lo else max(1.0, 0.1 * abs(lo))
    return lo - pad, hi + pad


def require_constant_camera(camera):
    if callable(camera):
        raise ValueError("camera= takes a constant 4x4; a camera that moves follows a frame "
                         "(camera_follow_frame)")


def borrowed(verb, renderer):
    """Today's drawing for a verb and renderer the integrated graphics does not draw."""
    BORROWED_CALLS[(verb, str(renderer))] = BORROWED_CALLS.get((verb, str(renderer)), 0) + 1
    return TODAY[verb]


# Today's bodies, filled by ``activate`` before it puts these verbs on the facades
TODAY = {}

__all__ = ["axes_of", "finish"]
