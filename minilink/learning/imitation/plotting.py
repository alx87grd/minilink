"""The views of a sequence policy: its draws over the state, its sequences from one state, and the denoising that makes them."""

from __future__ import annotations

from typing import TYPE_CHECKING

import numpy as np

from minilink.core.backends import require_jax, require_jax_numpy
from minilink.core.distributions import CounterKey
from minilink.core.roles import command_port
from minilink.graphical.common.animation_result import require_matplotlib_animation
from minilink.graphical.common.labels import label_with_unit, state_axis_label
from minilink.graphical.figure import (
    TAB10,
    Arrows,
    FigureSpec,
    Heatmap,
    Panel,
    Trace,
    draw,
    side_by_side,
)
from minilink.learning.imitation.models import Diffusion
from minilink.learning.imitation.policy import SequencePolicy
from minilink.planning.plotting import require_bounded_state_box, state_box

if TYPE_CHECKING:
    from minilink.graphical.common.plot_result import PlotResult

DRAW, EXPERT = TAB10[0], TAB10[1]

###############################################################################
# Public API
###############################################################################


def plot_policy_draws(
    solution,
    *,
    x_axis=0,
    y_axis=None,
    u_axis=0,
    anchor=None,
    bounds=None,
    n_draws=30,
    grid_shape=(41, 41),
    demonstrations=None,
    title=None,
    figsize=None,
    renderer="matplotlib",
    show=True,
    ax=None,
) -> PlotResult:
    """
    Plot many draws of the policy's first input, ``u_0 ~ π(u | x)``, over one or two state axes.

    Over ``x_axis`` alone, ``n_draws`` points at each state: two branches are
    two answers of the expert. Over ``x_axis`` and ``y_axis``, two heatmaps:
    the mean of the draws and their standard deviation, which is large where
    the policy has several answers.

    Parameters
    ----------
    solution : PlanningSolution
        A solution of the imitation planner whose controller is a :class:`SequencePolicy`.
    x_axis, y_axis, u_axis : int
        The state components swept and the input component drawn.
    anchor : array, optional
        The state that pins the other components; default the problem's goal point.
    bounds : optional
        ``(lo, hi)`` over one axis, ``((xlo, xhi), (ylo, yhi))`` over two;
        default the problem's state box.
    n_draws, grid_shape : int, tuple of int
        The draws at each state, and the number of states along each axis.
    demonstrations : list of Trajectory, optional
        Runs whose samples ``(x, u)`` are drawn under the policy's, over one axis.
    renderer, show, ax : optional
        As in :func:`minilink.graphical.figure.draw`.
    """
    jax, jnp = require_jax(), require_jax_numpy()
    policy = sequence_policy_of(solution)
    problem = solution.problem
    sys = problem.sys
    anchor = problem.goal_point() if anchor is None else anchor

    # The states of the sweep, the other components at the anchor
    axes = [x_axis] if y_axis is None else [x_axis, y_axis]
    levels = sweep_levels(problem, axes, bounds, grid_shape)
    mesh = np.stack(np.meshgrid(*levels, indexing="ij"), axis=-1).reshape(-1, len(axes))
    X = np.tile(np.asarray(anchor, dtype=float), (len(mesh), 1))
    X[:, axes] = mesh

    # u_0 at every state, (states, draws)
    draws = jax.jit(jax.vmap(lambda x: draw_sequences(policy, x, n_draws)))
    u = np.asarray(draws(jnp.asarray(X))[:, :, 0, u_axis])
    u_label = input_label(sys, u_axis)

    # One axis: the draws as points, over the expert's samples
    if y_axis is None:
        layers = []
        if demonstrations is not None:
            i = command_slice(sys).start + u_axis
            layers.append(
                Trace(
                    x=np.concatenate([d.x[x_axis, :-1] for d in demonstrations]),
                    y=np.concatenate([d.u[i, :-1] for d in demonstrations]),
                    mode="markers",
                    color=EXPERT,
                    size=3.0,
                    alpha=0.5,
                    label="demonstrations",
                )
            )
        layers.append(
            Trace(
                x=np.repeat(levels[0], u.shape[1]),
                y=u.reshape(-1),
                mode="markers",
                color=DRAW,
                size=3.0,
                alpha=0.4,
                label="draws",
            )
        )
        panel = Panel(
            layers=tuple(layers),
            title="policy draws" if title is None else title,
            x_label=state_axis_label(sys, x_axis),
            y_label=u_label,
        )
        spec = FigureSpec(panels=(panel,))
        return draw(spec, figsize=figsize, renderer=renderer, show=show, ax=ax)

    # Two axes: the mean on the input's bounds, and the spread
    shape = (len(levels[0]), len(levels[1]))
    mean = u.mean(axis=1).reshape(shape).T
    std = u.std(axis=1).reshape(shape).T
    u_mid = policy.actor.u_mid[u_axis]
    u_half = policy.actor.u_half[u_axis]

    def panel_of(z, name, cmap, vmin, vmax):
        return Panel(
            layers=(
                Heatmap(*levels, z, cmap=cmap, vmin=vmin, vmax=vmax, colorbar=u_label),
            ),
            title=name,
            x_label=state_axis_label(sys, x_axis),
            y_label=state_axis_label(sys, y_axis),
        )

    panels = (
        panel_of(mean, "mean of the draws", "bwr", u_mid - u_half, u_mid + u_half),
        panel_of(std, "standard deviation of the draws", "viridis", 0.0, u_half),
    )
    spec = side_by_side(panels, title="" if title is None else title)

    return draw(spec, figsize=figsize, renderer=renderer, show=show, ax=ax)


def plot_sequence_draws(
    solution,
    x,
    *,
    x_axis=None,
    y_axis=None,
    n_draws=30,
    demonstrations=None,
    n_nearest=10,
    title=None,
    figsize=None,
    renderer="matplotlib",
    show=True,
    ax=None,
) -> PlotResult:
    """
    Plot ``n_draws`` input sequences drawn from the state ``x``.

    The default draws each input against time. With ``x_axis`` and ``y_axis``,
    the plant runs from ``x`` under each sequence, open loop, and the paths
    are drawn over these two state axes. ``demonstrations`` adds what the
    expert did in the ``n_nearest`` runs that pass closest to ``x`` (in the
    policy's features).
    """
    policy = sequence_policy_of(solution)
    x = np.asarray(x, dtype=float)
    U = np.asarray(draw_sequences(policy, x, n_draws))

    # The expert's sequences from its nearest states
    name = "draws" if policy.model.is_random else "mean sequence"
    groups = [(np.tile(x, (len(U), 1)), U, DRAW, name)]
    if demonstrations is not None:
        X_near, U_near = nearest_sequences(solution, x, demonstrations, n_nearest)
        groups.insert(0, (X_near, U_near, EXPERT, "nearest demonstrations"))

    # The paths over two state axes, else each input against time
    if x_axis is not None and y_axis is not None:
        views = [("path", (x_axis, y_axis))]
    else:
        views = [("input", i) for i in range(U.shape[2])]
    panels = tuple(
        sequence_panel(
            solution,
            view,
            sum(
                (
                    sequence_traces(solution, X, V, view, color, label)
                    for X, V, color, label in groups
                ),
                (),
            ),
        )
        for view in views
    )
    title = "sequences from one state" if title is None else title
    spec = FigureSpec(panels=panels, title=title, share_x=True)

    return draw(spec, figsize=figsize, renderer=renderer, show=show, ax=ax)


def plot_denoising_field(
    solution,
    x,
    *,
    axes=0,
    n_draws=30,
    title=None,
    figsize=None,
    renderer="matplotlib",
    show=True,
    ax=None,
) -> PlotResult:
    """
    Plot the field that carries noise to a sequence at the state ``x``, in the normalized inputs ``a``.

    ``axes`` indexes the flat sequence ``a = [a_0; a_1; …]``, the ``m`` inputs
    of each step after the other's. One index draws the streamlines of
    ``da/dφ`` against the noise angle, from noise (``φ = π/2``) to the
    sequence (``φ = 0``). Two draw the field in their plane at four angles.

    The other components follow one draw, and only that draw is on the field;
    ``n_draws`` draws are shown when ``axes`` covers the whole sequence.
    """
    jax, jnp = require_jax(), require_jax_numpy()
    policy = diffusion_policy_of(solution)
    model = policy.model
    theta = policy.params["theta"]
    axes = [axes] if np.ndim(axes) == 0 else list(axes)
    require_field_axes(axes, model.a_dim)

    # The draws at every angle, (draws, angles, dim a)
    z = jnp.asarray(policy.actor.observe(jnp.asarray(x, dtype=float)))
    n_shown = n_draws if len(axes) == model.a_dim else 1
    paths = draw_paths(policy, z, n_shown)
    phis = np.asarray(model.angles(np))

    # The direction of a draw at the points of a mesh, φ falling: −da/dφ
    @jax.jit
    def field(points, a, phi):
        def at(point):
            a_phi = a.at[jnp.array(axes)].set(point)
            return -model.velocity(theta, a_phi, z, phi)[jnp.array(axes)]

        return jax.vmap(at)(points)

    span = 1.1 * max(1.0, float(np.abs(paths[:, :, axes]).max()))
    labels = [component_label(solution.problem.sys, policy, i) for i in axes]

    # One component: the streamlines against the noise angle
    if len(axes) == 1:
        level = np.linspace(-span, span, 60)
        points = jnp.asarray(level[:, None])
        # The field's angles, zero left out: the noise seen in a is undefined there
        angle = np.linspace(phis[-2] / 2.0, phis[0], 60)
        others = path_at(paths[0], phis, angle)
        da = np.stack(
            [field(points, jnp.asarray(a), phi)[:, 0] for a, phi in zip(others, angle)],
            axis=1,
        )

        # Against s = π/2 − φ, which grows from noise to the sequence
        s = (0.5 * np.pi - angle)[::-1]
        layers = [
            Arrows(s, level, np.ones_like(da), da[:, ::-1], "stream", color="#b0b0b0")
        ]
        layers += [
            Trace(0.5 * np.pi - phis, path[:, axes[0]], color=DRAW, alpha=0.6)
            for path in paths
        ]
        panel = Panel(
            layers=tuple(layers),
            title="denoising field" if title is None else title,
            x_label="π/2 − φ [rad]: noise to sequence",
            y_label=labels[0],
            x_lim=(0.0, 0.5 * np.pi),
            y_lim=(-span, span),
        )
        spec = FigureSpec(panels=(panel,))
        return draw(spec, figsize=figsize, renderer=renderer, show=show, ax=ax)

    # Two components: the field in their plane, at four angles of a draw
    level = np.linspace(-span, span, 17)
    mesh = jnp.asarray(np.stack(np.meshgrid(level, level), axis=-1).reshape(-1, 2))
    panels = []
    for k in np.linspace(0, len(phis) - 2, 4).astype(int):
        da = np.asarray(field(mesh, jnp.asarray(paths[0, k]), phis[k]))
        da = da.reshape(len(level), len(level), 2)
        points = paths[:, k, axes]
        panels.append(
            Panel(
                layers=(
                    Arrows(level, level, da[..., 0], da[..., 1], color="#909090"),
                    Trace(points[:, 0], points[:, 1], mode="markers", color=DRAW),
                ),
                title=f"φ = {phis[k]:.2f} rad",
                x_label=labels[0],
                y_label=labels[1],
                x_lim=(-span, span),
                y_lim=(-span, span),
                equal_aspect=True,
            )
        )
    spec = side_by_side(panels, title="denoising field" if title is None else title)

    return draw(spec, figsize=figsize, renderer=renderer, show=show, ax=ax)


def animate_denoising(
    solution,
    x,
    *,
    x_axis=None,
    y_axis=None,
    u_axis=0,
    n_draws=30,
    demonstrations=None,
    n_nearest=10,
    interval=300,
    renderer="matplotlib",
    show=True,
    ax=None,
):
    """
    Animate ``n_draws`` sequences at the state ``x`` from noise to the policy's draws, one frame per noise angle.

    The view is that of :func:`plot_sequence_draws`: the input ``u_axis``
    against time, or the plant's paths over ``x_axis`` and ``y_axis``, over the
    nearest ``demonstrations`` when given. A noisy sequence is shown within
    the input bounds. Drawn with matplotlib, on a new figure or on ``ax``.
    """
    # Lazy import: matplotlib loads on first use
    from minilink.graphical.animation.line_animations import animate_lines

    require_matplotlib_animation(renderer)
    policy = diffusion_policy_of(solution)
    x = np.asarray(x, dtype=float)
    planar = x_axis is not None and y_axis is not None
    view = ("path", (x_axis, y_axis)) if planar else ("input", u_axis)

    # The traces of every frame, the sequences at one noise angle each
    z = policy.actor.observe(x)
    paths = draw_paths(policy, z, n_draws)
    phis = np.asarray(policy.model.angles(np))
    X = np.tile(x, (n_draws, 1))
    frames = [
        sequence_traces(
            solution,
            X,
            np.asarray(inputs_of(policy, paths[:, k])),
            view,
            DRAW,
            "",
        )
        for k in range(len(phis))
    ]

    # The fixed frame: the expert's sequences, and limits that hold every frame
    expert = ()
    if demonstrations is not None:
        X_near, U_near = nearest_sequences(solution, x, demonstrations, n_nearest)
        expert = sequence_traces(solution, X_near, U_near, view, EXPERT, "")
    lines = [line for frame in frames for line in frame] + list(expert)
    panel = sequence_panel(
        solution,
        view,
        expert,
        x_lim=limits_of([line.x for line in lines]),
        y_lim=limits_of([line.y for line in lines]),
    )

    return animate_lines(
        panel,
        lambda k: ((), frames[k], f"φ = {phis[k]:.2f} rad"),
        len(frames),
        interval=interval,
        show=show,
        ax=ax,
    )


###############################################################################
# Internal machinery
###############################################################################


def draw_sequences(policy, x, n_draws):
    """``n_draws`` sequences from the state ``x``, ``(draws, N, m)``; one for a model that draws nothing."""
    jax, jnp = require_jax(), require_jax_numpy()
    model = policy.model
    theta = policy.params["theta"]
    seed = policy.params["seed"]
    n = n_draws if model.is_random else 1

    z = policy.actor.observe(jnp.asarray(x))
    a = jax.vmap(lambda k: model.sample(theta, z, CounterKey(seed, k)))(jnp.arange(n))

    return inputs_of(policy, a)


def draw_paths(policy, z, n_draws):
    """``n_draws`` draws from noise to sequence at the features ``z``, ``(draws, angles, dim a)``."""
    jax, jnp = require_jax(), require_jax_numpy()
    model = policy.model
    theta = policy.params["theta"]
    seed = policy.params["seed"]

    z = jnp.asarray(z)
    paths = jax.jit(jax.vmap(lambda k: model.path(theta, z, CounterKey(seed, k))))

    return np.asarray(paths(jnp.arange(n_draws)))


def inputs_of(policy, a):
    """The inputs ``u = u_mid + u_half a`` of flat normalized sequences ``(S, N m)``, within their bounds, ``(S, N, m)``."""
    jnp = require_jax_numpy()

    a = jnp.clip(a.reshape(len(a), policy.n_steps, -1), -1.0, 1.0)
    U = policy.actor.u_mid + policy.actor.u_half * a

    return U


def path_at(path, phis, angle):
    """A draw's path ``(angles, dim a)`` interpolated at the angles ``angle``; ``phis`` falls."""
    return np.stack([np.interp(angle, phis[::-1], a[::-1]) for a in path.T], axis=1)


def nearest_sequences(solution, x, demonstrations, n_nearest):
    """The expert's nearest state to ``x`` in each run and the ``N`` inputs that followed, of the ``n_nearest`` closest runs."""
    # A real cycle: the planner is the user of these views' models
    from minilink.learning.imitation.planner import samples_of

    jax, jnp = require_jax(), require_jax_numpy()
    policy = sequence_policy_of(solution)
    observe = policy.actor.observe
    command = command_slice(solution.problem.sys)

    z = observe(jnp.asarray(x))
    distances = []
    X = []
    U = []
    for demonstration in demonstrations:
        X_run, U_run = samples_of([demonstration], policy.n_steps, command)
        d = jnp.linalg.norm(jax.vmap(observe)(jnp.asarray(X_run)) - z, axis=1)
        i = int(jnp.argmin(d))
        distances.append(float(d[i]))
        X.append(X_run[i])
        U.append(U_run[i])
    nearest = np.argsort(distances)[:n_nearest]

    return np.stack(X)[nearest], np.stack(U)[nearest]


def sequence_traces(solution, X, U, view, color, label):
    """The lines of the sequences ``U`` from the states ``X`` in a view: ``("input", i)`` against time, or ``("path", (i, j))`` of the plant."""
    kind, axis = view
    dt = solution.dt

    # Each input held over its period
    if kind == "input":
        t = np.repeat(dt * np.arange(U.shape[1] + 1), 2)[1:-1]
        lines = [(t, np.repeat(u, 2)) for u in U[:, :, axis]]
    # The plant's states under each sequence
    else:
        x = plant_paths(solution.problem.sys, X, U, dt)
        lines = [(run[:, axis[0]], run[:, axis[1]]) for run in x]

    return tuple(
        Trace(a, b, color=color, alpha=0.5, label=label if k == 0 else "")
        for k, (a, b) in enumerate(lines)
    )


def sequence_panel(solution, view, layers, **limits):
    """The axes of a view of sequences (:func:`sequence_traces`)."""
    kind, axis = view
    sys = solution.problem.sys
    if kind == "input":
        return Panel(
            layers=layers, x_label="Time [s]", y_label=input_label(sys, axis), **limits
        )

    # Two coordinates of one unit keep their proportions
    units = list(sys.state.units)
    i, j = axis
    return Panel(
        layers=layers,
        x_label=state_axis_label(sys, i),
        y_label=state_axis_label(sys, j),
        equal_aspect=len(units) > max(i, j) and units[i] == units[j],
        **limits,
    )


def plant_paths(sys, X, U, dt, substeps=10):
    """The states from each ``X[s]`` under the inputs ``U[s]``, each held over ``dt``, ``(S, N + 1, n)``."""
    jax, jnp = require_jax(), require_jax_numpy()
    model = sys.discretize(dt, substeps=substeps)
    command = command_slice(sys)
    u_nominal = jnp.asarray(sys.u_nominal, dtype=float)

    def path(x0, U):
        def step(x, u):
            x_next = model.step(x, u_nominal.at[command].set(u))
            return x_next, x_next

        _, x = jax.lax.scan(step, x0, U)
        return jnp.concatenate([x0[None], x])

    paths = jax.jit(jax.vmap(path))(jnp.asarray(X, dtype=float), jnp.asarray(U))

    return np.asarray(paths)


def sweep_levels(problem, axes, bounds, grid_shape):
    """The levels of each swept axis, over ``bounds`` or the problem's state box."""
    if bounds is None:
        box = state_box(problem)
        require_bounded_state_box(box)
        bounds = [(box.lower[i], box.upper[i]) for i in axes]
    elif len(axes) == 1:
        bounds = [bounds]

    return [np.linspace(lo, hi, int(n)) for (lo, hi), n in zip(bounds, grid_shape)]


def limits_of(values):
    """The span of several arrays with a margin of 5 %."""
    values = np.concatenate([np.ravel(v) for v in values])
    margin = 0.05 * max(np.ptp(values), 1e-9)

    return float(values.min() - margin), float(values.max() + margin)


def command_slice(sys):
    """The slice of the plant's command port in its input vector."""
    return sys.get_input_port_slice(command_port(sys))


def input_label(sys, i):
    """The command's component ``i`` with its unit."""
    port = sys.inputs[command_port(sys)]

    return label_with_unit(port.labels[i], port.units[i])


def component_label(sys, policy, i):
    """The normalized component ``i`` of the flat sequence: its input and its step."""
    m = policy.outputs["u"].dim
    name = sys.inputs[command_port(sys)].labels[i % m]

    return f"{name}, step {i // m}, normalized"


def sequence_policy_of(solution):
    """The solution's :class:`SequencePolicy`, off its clock; refuse any other controller."""
    controller = solution.controller
    policy = getattr(controller, "source", controller)
    if not isinstance(policy, SequencePolicy):
        raise TypeError(
            f"this view draws a SequencePolicy, got {type(policy).__name__}; "
            "solution.plot_control_law() draws a state feedback"
        )

    return policy


def diffusion_policy_of(solution):
    """The solution's :class:`SequencePolicy` on a diffusion model; refuse a model that denoises nothing."""
    policy = sequence_policy_of(solution)
    if not isinstance(policy.model, Diffusion):
        raise TypeError(
            f"a denoising view needs a Diffusion model, got {type(policy.model).__name__}"
        )

    return policy


def require_field_axes(axes, a_dim):
    """Refuse other than one or two distinct components of the sequence."""
    inside = all(0 <= i < a_dim for i in axes)
    if len(axes) not in (1, 2) or len(set(axes)) != len(axes) or not inside:
        raise ValueError(
            f"axes must be one or two distinct indices in 0 … {a_dim - 1}, got {axes}"
        )
