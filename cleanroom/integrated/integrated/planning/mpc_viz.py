"""The overlays of an MPC loop's run: each tick's plan, the executed trail, the sampled futures.

The planners prototype's ``mpc_animation_overlays`` (round 1) on the integrated compile: a tick's
plan is the MPC memory's state one period later, read from the loop's run by the memory's state
slice; a sampling planner's fan is rebuilt from the tick's solve inputs, read back through the
compile's ``input_of``. Today's version reads its compile's plan, its operations and its nested
layout; none of those exists on the one compile.
"""

import numpy as np

from minilink.core.trajectory import Trajectory
from minilink.graphical.animation.drawables import Overlay

###############################################################################
# Public API
###############################################################################


def mpc_animation_overlays(rollout, mpc, *, loop=None, block=None, scene=None, track=None, traj=None,
                           trail=True, reference_pad=None, scene_color="tab:red", scene_opacity=0.45,
                           samples=None):
    """``animate(overlays=[...])`` layers of a run of ``(mpc % dt) @ plant``: the corridor, the scene, the plans, the trail."""
    # Lazy import: the graphics load on first use, not with the controller
    from minilink.graphical.animation.drawables import SceneHistory
    from minilink.graphical.animation.primitives import (
        CustomLine,
        HorizonPolyline,
        TrajectoryPolyline,
    )

    trail_run = plant_run(rollout, loop) if traj is None else traj
    plans, fans = plans_and_fans(rollout, mpc, loop, samples)

    layers = {"horizon": HorizonPolyline(plans, color="#ef6c00", linewidth=2.0, style="--")}
    if trail:
        layers["trail"] = TrajectoryPolyline(trail_run, window="prefix", color="#1565c0", style="--", linewidth=1.0)
    if reference_pad is not None:
        x_start, x_end = float(trail_run.x[0, 0]) - reference_pad, float(trail_run.x[0, -1]) + reference_pad
        layers["reference"] = CustomLine(np.array([[x_start, 0.0, 0.0], [x_end, 0.0, 0.0]]), color="k",
                                         linewidth=1.0, style="--")

    overlays = []
    if track is not None:
        from minilink.planning.spatial.overlays import TrackCorridorOverlay

        overlays.append(TrackCorridorOverlay(track))
    if scene is not None:
        overlays.append(scene.as_visualizer(color=scene_color, opacity=scene_opacity))
    if samples:
        overlays.append(SampledFutures(fans))
    overlays.append(SceneHistory(**layers))

    return overlays


def plant_run(rollout, loop=None, params=None):
    """The plant's run inside the loop's run: ``rollout.of("plant")``."""
    return rollout.of("plant")


###############################################################################
# Internal machinery
###############################################################################


def plans_and_fans(rollout, mpc, loop, samples):
    """Each tick's plan in absolute time, from its knots (collocation) or its rolled-out fan (MPPI), and the fans."""
    face = mpc.pv
    plans, fans = [], []
    for t_k, z_k, P, z0 in tick_solves(rollout, mpc, loop):
        if face.predicts:
            plans.append((float(z_k[-1]), face.planned_trajectory(z_k)))
            continue
        fan = face.samples(P, z0, n_shown=samples or 1)
        fans.append(fan)
        X = np.asarray(fan["plan"])
        t = t_k + face.dt * np.arange(X.shape[0])
        plans.append((t_k, Trajectory(t=t, x=X.T, u=np.zeros((face.m, X.shape[0])))))
    return plans, fans


def tick_solves(rollout, mpc, loop):
    """``[(t_k, z_k, P_k, z0_k)]``: each tick's plan (the memory's state a period later) and its solve inputs."""
    ev = loop.compile(backend="numpy")
    solve = leaf_holding(ev, mpc.subsystems["solve"])
    memory = leaf_holding(ev, mpc.subsystems["memory"])
    period = ev.sample_period
    t0 = float(rollout.t[0])
    n_ticks = int(round((rollout.t[-1] - t0) / period))
    index = [int(np.argmin(np.abs(rollout.t - (t0 + k * period)))) for k in range(n_ticks + 1)]

    solves, last = [], None
    for k in range(n_ticks):
        z_k = np.asarray(rollout.x[memory.x, index[k + 1]], dtype=float)
        if last is not None and np.array_equal(z_k, last):
            continue
        last = z_k
        t_k = t0 + k * period
        x_k, u_k = rollout.x[:, index[k]], rollout.u[:, index[k]]
        u_block = ev.input_of(solve.name, x_k, u_k, t_k)
        P, z0 = solve.sys.solve_inputs(np.zeros(0), np.asarray(u_block, dtype=float), t_k)
        solves.append((t_k, z_k, P, z0))

    return solves


def leaf_holding(ev, block):
    """The compile's leaf of ``block``."""
    return next(leaf for leaf in ev.leaves if leaf.sys is block)


class SampledFutures(Overlay):
    """The latest solve's heaviest sampled futures and its plan, in the world frame (an overlay)."""

    def __init__(self, fans, *, axes=(0, 1), cmap="Blues"):
        self.fans = fans
        self.axes = list(axes)
        self.cmap = cmap

    def get_dynamic_geometry(self, t=0.0, params=None):
        from minilink.graphical.animation.primitives import CustomLine
        from minilink.graphical.animation.visualization import WORLD
        from minilink.graphical.colormaps import colormap_rgb

        earlier = [fan for fan in self.fans if float(fan["t"]) <= t + 1e-9]
        fan = earlier[-1] if earlier else self.fans[0]
        weights = fan["weights"] / fan["weights"].max()
        lines = [CustomLine(x_path[:, self.axes], color=(*colormap_rgb(self.cmap, 0.35 + 0.65 * w), 0.1 + 0.6 * w),
                            linewidth=0.6 + 1.2 * w) for x_path, w in zip(fan["futures"], weights)]
        lines.append(CustomLine(fan["plan"][:, self.axes], color="black", linewidth=2.0))
        return {WORLD: lines}


# Kept only for the borrowed package ``minilink.planning.trajectory_optimization.mpc``, which imports
# them; round 2 makes the first two private (planners 6), the plot is graphics' (stage C3)


def mpc_plans_from_rollout(rollout, mpc, *, loop=None, block=None):
    """The ``(origin, plan)`` pairs of a run, as the overlays draw them."""
    return plans_and_fans(rollout, mpc, loop, None)[0]


def mpc_sampled_futures(rollout, mpc, *, loop, n_shown=32):
    """The fan of every solve of a sampling planner's run."""
    return plans_and_fans(rollout, mpc, loop, n_shown)[1]


def plot_sampled_futures(*args, **kwargs):
    raise NotImplementedError("plot_sampled_futures: graphics' pick (stage C3)")
