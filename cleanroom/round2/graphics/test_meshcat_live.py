"""Meshcat live frames: today's renderer against round 1's one-pose-per-frame view, with and without pipelining.

Round 1 (graphics decision 4) measured the racecar game: today sends 98 commands a
live frame (one pose per shape), the prototype 11 (one pose per kinematic frame), and
concluded that today's pipelined socket and hand-packed poses only patch the
per-shape design. The research user jaxnet draws a net as one unit rod per frame
(one shape per frame), so the per-frame design sends as many commands as today.

This script opens a real Meshcat server (no browser), and for two scenes

- the racecar of ``examples/game_mode/game_udes_racecar.py`` (3-D skin);
- the jaxnet flying trawl rig of ``demos/trawl_game.py`` (``flying_trawl_system``);

counts the kinematic frames and shapes, then times N live frames on three sides:

1. today: ``Animator.update_live_frame`` on the Meshcat renderer (pipelined);
2. round 1's prototype: ``minigfx`` Meshcat ``View.draw`` (one ``set_transform`` per
   frame, Meshcat's own window: one round trip each);
3. the prototype's view on a pipelined window (today's ``pipelined(vis)``): one pose per
   frame, sent back to back;
4. the same, with the poses packed by Meshcat's general packer, not by hand.

Each side: warm-up frames, then the median of per-frame wall time over N frames.
Headless; run from the worktree root with PYTHONPATH=$PWD:/home/user/jaxnet.
"""

import statistics
import sys
import time
from pathlib import Path
from unittest import mock

import numpy as np

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / "cleanroom/graphics/prototype"))

N = 40
WARM = 5


def racecar():
    from minilink import UdeSRacecarDyn
    from minilink.graphical.catalog import racecar_skin_3d

    car = UdeSRacecarDyn(wheel_angles=True)
    car.skin = racecar_skin_3d
    x = np.zeros(car.n)
    u = car.inputs["u"].nominal_value if "u" in car.inputs else np.zeros(car.m)

    def step(k):
        y = x.copy()
        y[0] = 0.02 * k
        y[2] = 0.01 * k
        return y

    return car, np.asarray(u, float), step


def trawl():
    from jaxnet import flying_trawl_system

    rig = flying_trawl_system(solver="dynamic", speed=0.0)
    x0 = np.asarray(rig.x0, float)
    u = np.concatenate([np.atleast_1d(rig.inputs[p].nominal_value) for p in rig.inputs])

    def step(k):
        # every node and body moved, so every pose changes
        return x0 + 0.001 * k

    return rig, u, step


def count(sys_, x, u):
    from minilink.graphical.animation import Animator

    kinematic = sys_.get_kinematic_geometry()
    frames = sys_.tf(x, u, 0.0)
    dynamic = sys_.get_dynamic_geometry(x, u, 0.0)
    n_shapes = sum(len(v) for v in kinematic.values()) + sum(len(v) for v in dynamic.values())
    animator = Animator(sys_)
    frame = animator.resolve_frame(x, u, 0.0, kinematic=animator.kinematic_geometry())
    return {
        "kinematic_frames_with_shapes": len(kinematic),
        "frames_from_tf": len(frames),
        "shapes": n_shapes,
        "today_primitives_per_frame": len(frame["primitives"]),
    }


SENT = [0]


def counted(send):
    """A window class's send that counts the commands it is given."""

    def wrapper(self, command):
        SENT[0] += 1
        return send(self, command)

    return wrapper


def counting():
    """Count every command sent, through Meshcat's own window or the pipelined one."""
    from meshcat.visualizer import ViewerWindow

    from minilink.graphical.animation.renderers.meshcat_renderer import PipelinedWindow

    return (
        mock.patch.object(ViewerWindow, "send", counted(ViewerWindow.send)),
        mock.patch.object(PipelinedWindow, "send", counted(PipelinedWindow.send)),
    )


def time_today(sys_, u, step):
    import meshcat

    from minilink.graphical.animation import Animator, make_renderer
    from minilink.graphical.animation.renderers.meshcat_renderer import flush_commands

    animator = Animator(sys_)
    backend = make_renderer("meshcat", animator)
    with (
        mock.patch.object(meshcat.Visualizer, "open", lambda self: self),
        mock.patch.object(meshcat.Visualizer, "wait", lambda self: None),
    ):
        a, b = counting()
        with a, b:
            animator.open_live_scene(backend, step(0), u, 0.0, is_3d=True)
            times, counts = [], []
            for k in range(1, WARM + N + 1):
                x = step(k)
                before = SENT[0]
                t0 = time.perf_counter()
                animator.update_live_frame(backend, x, u, 0.01 * k)
                flush_commands(backend.vis)  # the server has taken the frame
                times.append(time.perf_counter() - t0)
                counts.append(SENT[0] - before)
        backend.close_scene()
    return times[WARM:], counts[WARM:]


def time_prototype(sys_, u, step, *, pipeline):
    import meshcat
    from minigfx.renderers import meshcat as view_module
    from minigfx.scene import instant_of, static_of

    from minilink.graphical.animation.renderers.meshcat_renderer import (
        flush_commands,
        pipelined,
    )

    vis = meshcat.Visualizer()
    if pipeline:
        vis = pipelined(vis)
    view = view_module.View(static_of(sys_), None, vis=vis)
    flush_commands(vis)
    times, counts = [], []
    a, b = counting()
    with a, b:
        for k in range(1, WARM + N + 1):
            x = step(k)
            before = SENT[0]
            t0 = time.perf_counter()
            # the instant is resolved inside the timer, as today's update_live_frame does
            view.draw(instant_of(sys_, x, u, 0.01 * k))
            flush_commands(vis)
            times.append(time.perf_counter() - t0)
            counts.append(SENT[0] - before)
    return times[WARM:], counts[WARM:]


def ms(xs):
    return round(1000.0 * statistics.median(xs), 2)


def main():
    scenes = {"racecar": racecar, "jaxnet trawl rig": trawl}
    wanted = sys.argv[1:] or list(scenes)
    for name in wanted:
        sys_, u, step = scenes[name]()
        print(f"== {name}")
        print("   counts:", count(sys_, step(0), u))
        t, c = time_today(sys_, u, step)
        print(f"   today (per shape, pipelined):          {ms(t):8.2f} ms/frame, {statistics.median(c):.0f} commands")
        t, c = time_prototype(sys_, u, step, pipeline=False)
        print(f"   prototype (per frame, one round trip): {ms(t):8.2f} ms/frame, {statistics.median(c):.0f} commands")
        t, c = time_prototype(sys_, u, step, pipeline=True)
        print(f"   prototype on a pipelined window:       {ms(t):8.2f} ms/frame, {statistics.median(c):.0f} commands")
        # The same, poses packed by the general packer instead of by hand
        with mock.patch(
            "minilink.graphical.animation.renderers.meshcat_renderer.is_float_pose",
            lambda matrix: False,
        ):
            t, c = time_prototype(sys_, u, step, pipeline=True)
        print(f"   ... pipelined, general packer:         {ms(t):8.2f} ms/frame, {statistics.median(c):.0f} commands")
        sys.stdout.flush()


if __name__ == "__main__":
    main()
