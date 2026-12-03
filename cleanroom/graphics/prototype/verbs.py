"""The drawing verbs of the four prototype scripts, as a fresh design writes them.

Each verb computes with today's minilink (the analysis tools, the grid, the trajectory) and
draws with the prototype layer ``minigfx``. In the library these bodies sit where the verb
sits today (the system's shortcuts, the analysis module, the planner); they are gathered here
so the harness can put them on the script's path.
"""

import numpy as np

from minigfx import animation, diagram, fields, linear, phase_plane, signals
from minigfx.figures import axes_of, finish

###############################################################################
# On every system
###############################################################################


def plot_trajectory(sys, traj=None, *, signals_=None, title=None, figsize=None,
                    renderer="matplotlib", show=True, ax=None):
    """The run's signals against time: the state and input by default."""
    require_matplotlib(renderer)
    traj = run_of(sys, traj)
    rows, labels = samples_of(sys, traj, signals_)
    return signals.draw_signals(np.asarray(traj.t), rows, labels, ax=ax, figsize=figsize,
                                title=title or sys.name, show=show)


def animate(sys, traj=None, *, speed=1.0, is_3d=False, overlays=None, renderer="matplotlib",
            show=True, scene_title=None, camera=None):
    """The run played back, its frames drawn from the system's skin."""
    traj = run_of(sys, traj)
    return animation.animate(sys, traj, renderer=renderer, overlays=overlays, speed=speed,
                             show=show, title=scene_title)


def plot_phase_plane(sys, traj=None, *, x_axis=0, y_axis=None, u=None, x_ref=None, t=0.0,
                     bounds=None, grid_shape=(21, 21), params=None, title=None,
                     streamplot=False, figsize=None, renderer="matplotlib", show=True, ax=None):
    """The vector field ``f(x, u)`` on two state axes, the run over it."""
    require_matplotlib(renderer)
    traj = sys.traj if traj is None else traj
    y_axis = (1 if sys.n > 1 else 0) if y_axis is None else y_axis
    u = np.asarray(sys.u_nominal if u is None else u, float)
    x_ref = np.asarray(sys.state.nominal_value if x_ref is None else x_ref, float)

    # The window: the given bounds, else the state box, else the run's extent
    if bounds is None:
        bounds = [axis_range(sys, traj, i) for i in (x_axis, y_axis)]

    X, Y, U, V = phase_plane.field_on_grid(lambda x: sys.f(x, u, t, params=params), x_ref,
                                           x_axis, y_axis, bounds, grid_shape)
    runs = [] if traj is None else [(np.asarray(traj.x[x_axis]), np.asarray(traj.x[y_axis]))]
    labels = [axis_label(sys, i) for i in (x_axis, y_axis)]

    return phase_plane.draw_phase_plane(X, Y, U, V, runs=runs, labels=labels,
                                        streamplot=streamplot, ax=ax, figsize=figsize,
                                        title=title or f"Phase plane for {sys.name}", show=show)


def plot_diagram(sys, *, expand=True, show=True):
    return diagram.plot_diagram(sys, expand=expand, show=show)


###############################################################################
# The linear-analysis verbs: today's computation, the prototype's drawing
###############################################################################


def plot_bode(sys, x_bar=None, u_bar=None, t=0.0, params=None, *, of=None, wrt=None, w=None,
              n_samples=200, margins=True, method="auto", eps=1e-6, title=None, figsize=None,
              renderer="matplotlib", show=True, ax=None):
    from minilink.analysis import frequency as F

    require_matplotlib(renderer)
    args = dict(of=of, wrt=wrt, method=method, eps=eps)
    w, magnitude_db, phase_deg = F.bode(sys, x_bar, u_bar, t, params, w=w, n_samples=n_samples,
                                        **args)
    marks = None
    if margins:
        gm, pm, w_pc, w_gc = F.margins(sys, x_bar, u_bar, t, params, **args)
        marks = (20.0 * np.log10(gm), pm, w_pc, w_gc)

    return linear.draw_bode(w, magnitude_db, phase_deg, margins=marks, ax=ax, figsize=figsize,
                            title=title or "Bode Diagram", show=show)


def plot_pzmap(sys, x_bar=None, u_bar=None, t=0.0, params=None, *, of=None, wrt=None,
               method="auto", eps=1e-6, title=None, figsize=None, renderer="matplotlib",
               show=True, ax=None):
    from minilink.analysis import frequency as F

    require_matplotlib(renderer)
    z, p, _ = F.pzmap(sys, x_bar, u_bar, t, params, of=of, wrt=wrt, method=method, eps=eps)
    return linear.draw_pzmap(z, p, ax=ax, figsize=figsize, title=title or "Pole-Zero Map",
                             show=show)


def plot_root_locus(sys, x_bar=None, u_bar=None, t=0.0, params=None, *, of=None, wrt=None,
                    gains=None, method="auto", eps=1e-6, title=None, figsize=None,
                    renderer="matplotlib", show=True, ax=None):
    from minilink.analysis import frequency as F

    require_matplotlib(renderer)
    args = dict(of=of, wrt=wrt, method=method, eps=eps)
    k, roots = F.root_locus(sys, x_bar, u_bar, t, params, gains=gains, **args)
    z, p, _ = F.pzmap(sys, x_bar, u_bar, t, params, **args)
    return linear.draw_root_locus(k, roots, z, p, ax=ax, figsize=figsize,
                                  title=title or "Root Locus", show=show)


def plot_step_response(sys, x_bar=None, u_bar=None, t=0.0, params=None, *, of=None, wrt=None,
                       tf=None, n_samples=500, method="auto", eps=1e-6, title=None,
                       figsize=None, renderer="matplotlib", show=True, ax=None):
    from minilink.analysis.time_response import step_info, step_response

    require_matplotlib(renderer)
    time, y = step_response(sys, x_bar, u_bar, t, params, of=of, wrt=wrt, tf=tf,
                            n_samples=n_samples, method=method, eps=eps)
    return linear.draw_step(time, y, info=step_info(time, y), ax=ax, figsize=figsize,
                            title=title or "Step Response", show=show)


def plot_region_of_attraction(sys, regions, x_axis=0, y_axis=1, *, u_bar=None, t=0.0,
                              params=None, figsize=None, renderer="matplotlib", show=True,
                              ax=None, **unused):
    """Each region's boundary in the plane of two states, and the curve V̇ = 0."""
    from minilink.analysis.lyapunov import EllipsoidSet, dynamics_of

    require_matplotlib(renderer)
    regions = {"region": regions} if isinstance(regions, EllipsoidSet) else dict(regions)
    first = next(iter(regions.values()))
    x_bar, P = first.params["center"], first.params["P"]
    u_bar = np.asarray(sys.u_nominal if u_bar is None else u_bar, float)

    # The plane through the equilibrium, 2.5 times the largest slice's half-widths
    axes = [x_axis, y_axis]
    half = 2.5 * np.max([np.sqrt(r.level * np.diag(np.linalg.inv(r.params["P"][np.ix_(axes, axes)])))
                         for r in regions.values()], axis=0)
    gx = np.linspace(x_bar[x_axis] - half[0], x_bar[x_axis] + half[0], 201)
    gy = np.linspace(x_bar[y_axis] - half[1], x_bar[y_axis] + half[1], 201)
    GX, GY = np.meshgrid(gx, gy)
    X = np.tile(x_bar, (GX.size, 1))
    X[:, x_axis], X[:, y_axis] = GX.ravel(), GY.ravel()

    # V̇ = 2 (x − x̄)ᵀ P f(x)
    f = dynamics_of(sys, u_bar, t, params)
    V_dot = 2.0 * np.einsum("ij,jk,ik->i", X - x_bar, P, f(X)).reshape(GX.shape)

    fig, ax = axes_of(ax, figsize=figsize or (7.0, 5.5))
    for (name, region), color in zip(regions.items(), ("#1f77b4", "#2ca02c", "#9467bd")):
        fields.draw_level_set(ax, GX, GY, region.field(X).reshape(GX.shape), region.level,
                              color=color, label=name)
    if np.any(V_dot > 1e-9 * np.max(np.abs(V_dot))):
        fields.draw_level_set(ax, GX, GY, V_dot, 0.0, color="#ff7f0e", label=r"$\dot V = 0$")
    ax.plot([x_bar[x_axis]], [x_bar[y_axis]], "*", color="black", markersize=12,
            label="equilibrium")
    ax.set_xlabel(axis_label(sys, x_axis))
    ax.set_ylabel(axis_label(sys, y_axis))
    ax.legend()

    return finish(fig, ax, title=f"{sys.name}: region of attraction", show=show)


def animate_modal(sys, x_bar=None, u_bar=None, t=0.0, params=None, *, mode="all",
                  method="auto", eps=1e-6, amplitude=1.0, tf=None, n_samples=2001, speed=3.0,
                  is_3d=False, renderer="matplotlib", show=True):
    """Each mode ``x(t) = x̄ + Re{v e^{λt}}`` played on the system's own skin."""
    from minilink.analysis.modal import mode_horizon, modal_analysis, operating_point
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
        clips.append(animate(sys, Trajectory(t=time, x=x, u=u), speed=speed, renderer=renderer,
                             show=show, scene_title=title))

    return clips if mode == "all" else clips[0]


###############################################################################
# Value iteration's pictures: the grid's slice, drawn
###############################################################################


def dp_plot_cost_to_go(planner, field=None, *, x_axis=0, y_axis=1, jmax=None, is_3d=False,
                       trajectory=None, title=None, figsize=None, renderer="matplotlib",
                       show=True, ax=None, **unused):
    require_matplotlib(renderer)
    grid = planner.grid
    J = planner.last_solution.record.J if field is None else field
    Z = grid_slice(grid, J, x_axis, y_axis)
    if is_3d:
        Z = np.clip(Z, 0.0, np.inf if jmax is None else jmax)
    runs = [] if trajectory is None else [(trajectory.x[x_axis], trajectory.x[y_axis])]
    return fields.draw_heatmap(grid.x_levels[x_axis], grid.x_levels[y_axis], Z, vmin=0.0,
                               vmax=jmax, cmap="YlOrRd", colorbar="J", runs=runs, is_3d=is_3d,
                               labels=grid_labels(grid, x_axis, y_axis), ax=ax, figsize=figsize,
                               title=title or "Cost-to-go", show=show)


def dp_plot_control_law(planner, *, u_axis=0, x_axis=0, y_axis=1, trajectory=None, title=None,
                        figsize=None, renderer="matplotlib", show=True, ax=None, **unused):
    require_matplotlib(renderer)
    grid = planner.grid
    u = grid.input_from_policy(planner.last_solution.record.pi)[:, u_axis]
    runs = [] if trajectory is None else [(trajectory.x[x_axis], trajectory.x[y_axis])]
    return fields.draw_heatmap(grid.x_levels[x_axis], grid.x_levels[y_axis],
                               grid_slice(grid, u, x_axis, y_axis), vmin=grid.u_lb[u_axis],
                               vmax=grid.u_ub[u_axis], cmap="bwr", colorbar="u", runs=runs,
                               labels=grid_labels(grid, x_axis, y_axis), ax=ax, figsize=figsize,
                               title=title or "Control law", show=show)


def dp_animate(planner, kind, *, u_axis=0, x_axis=0, y_axis=1, jmax=None, interval=60,
               renderer="matplotlib", show=True, ax=None, **unused):
    """The recorded sweeps of value iteration: the cost-to-go, or one input of the law."""
    from minilink.planning.dynamic_programming.plotting import cost_scale_limit

    require_matplotlib(renderer)
    grid = planner.grid
    history = planner.last_solution.record.history
    if kind == "value":
        Zs = [grid_slice(grid, J, x_axis, y_axis) for _, J, _ in history]
        top = cost_scale_limit(planner.out_of_bound_cost) if jmax is None else jmax
        scale = dict(vmin=0.0, vmax=top if top is not None else float(np.max(Zs[-1])),
                     cmap="YlOrRd", colorbar="J")
    else:
        Zs = [grid_slice(grid, grid.input_from_policy(pi)[:, u_axis], x_axis, y_axis)
              for _, _, pi in history]
        scale = dict(vmin=grid.u_lb[u_axis], vmax=grid.u_ub[u_axis], cmap="bwr", colorbar="u")
    titles = [f"sweep {i}  t={h[0]:.2f}" for i, h in enumerate(history)]
    return fields.animate_grid(grid.x_levels[x_axis], grid.x_levels[y_axis], Zs, titles=titles,
                               labels=grid_labels(grid, x_axis, y_axis), interval=interval,
                               ax=ax, show=show, **scale)


###############################################################################
# What the verbs share
###############################################################################


def run_of(sys, traj):
    """The run passed, else the last one computed, else a fresh one."""
    if traj is None:
        traj = sys.traj
    if traj is None:
        traj = sys.compute_trajectory(verbose=False)
    return traj


def samples_of(sys, traj, names):
    """The named channels of a run as rows, with a label (and unit) per row."""
    if names is None:
        names = default_signals(sys)
    rows, labels = [], []
    for name in names:
        values, names_, units = channel(sys, traj, name)
        rows.append(np.atleast_2d(np.asarray(values, float)))
        labels += [signals.label_of(n, u) for n, u in zip(names_, units)]
    return np.vstack(rows), labels


def default_signals(sys):
    """A leaf: its state and input. A diagram: its state, each controller's command, each source."""
    if not hasattr(sys, "subsystems"):
        if not sys.n and not sys.m and sys.outputs:
            return tuple(sys.outputs)
        return ("x", "u") if sys.m else ("x",)
    names = ["x"] if sys.n else []
    for sys_id, sub in sys.subsystems.items():
        if "u" in sub.outputs:
            names.append(f"{sys_id}:u")
        elif sub.n == 0 and not sub.inputs and sub.outputs:
            names.append(f"{sys_id}:{'y' if 'y' in sub.outputs else next(iter(sub.outputs))}")
    return tuple(names)


def channel(sys, traj, name):
    """One channel: its samples, its component names and units."""
    if name == "x":
        return traj.x, sys.state.labels, sys.state.units
    if name == "u":
        labels, units = sys.get_all_input_labels_and_units()
        return traj.u, labels, units
    if traj.has_signal(name):
        values = traj.signal(name)
        port = port_of(sys, name)
        if port is not None:
            return values, port.labels, port.units
        return values, [f"{name}[{i}]" for i in range(len(values))], [""] * len(values)

    # A block's output port, evaluated along the run
    sys_id, port_id = name.split(":")
    port = sys.subsystems[sys_id].outputs[port_id]
    x, u, t = np.asarray(traj.x), np.asarray(traj.u), np.asarray(traj.t)
    values = np.column_stack([np.atleast_1d(sys.compute_subsystem_output_port(
        x[:, k], u[:, k], t[k], sys_id, port_id)) for k in range(len(t))])
    return values, [f"{sys_id}:{label}" for label in port.labels], port.units


def port_of(sys, name):
    if ":" in name and hasattr(sys, "subsystems"):
        sys_id, port_id = name.split(":")
        return sys.subsystems.get(sys_id, None) and sys.subsystems[sys_id].outputs.get(port_id)
    return sys.outputs.get(name) if hasattr(sys, "outputs") else None


def axis_label(sys, i):
    return signals.label_of(sys.state.labels[i], sys.state.units[i])


def axis_range(sys, traj, i):
    lo, hi = float(sys.state.lower[i]), float(sys.state.upper[i])
    if np.isfinite(lo) and np.isfinite(hi):
        return lo, hi
    values = np.asarray(traj.x[i]) if traj is not None else np.array([-1.0, 1.0])
    pad = 0.1 * max(np.ptp(values), 1.0)
    return float(values.min() - pad), float(values.max() + pad)


def grid_slice(grid, values, x_axis, y_axis):
    return grid.slice_2d(grid.grid_from_array(values), x_axis, y_axis)


def grid_labels(grid, x_axis, y_axis):
    return [axis_label(grid.sys, x_axis), axis_label(grid.sys, y_axis)]


def require_matplotlib(renderer):
    if renderer != "matplotlib":
        raise ValueError(f"renderer={renderer!r}: the prototype draws plots with 'matplotlib'")
