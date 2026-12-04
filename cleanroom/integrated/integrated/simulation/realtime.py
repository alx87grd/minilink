"""The live session: a plant advanced in step with the wall clock, driven by the keys, drawn each frame.

The simulation area's prototype (round 1) on the integrated compile, with round 2's
amendments: the physics step is the plant's automatic step whatever the machine (a late frame
slows the session, never changes the physics); ``renderer=None``, ``input=None``, ``tf=`` and
``sim_dt=`` (jaxnet's headless keywords), ``output=`` and ``camera_axes`` at every point;
``sync=``, ``max_steps`` and the base classes gone.
"""

import time

import numpy as np

from integrated.core.system import automatic_step_of
from minilink.core.trajectory import Trajectory

###############################################################################
# Public API
###############################################################################


class RealtimeSimulator:
    """
    Run a system live: each frame reads the pilot, advances the plant ``frame_dt``, draws it.

    The plant is integrated by the step model, ``⌈frame_dt / sim_dt⌉`` RK4 steps per
    frame with the input held; ``sim_dt`` is the system's automatic step unless
    given. Simulated time advances ``frame_dt`` per frame; a frame that takes longer
    than ``frame_dt`` slows the session, never skips it. The session stops on ESC,
    the window's close, ``Ctrl+C`` or ``tf``, and returns the
    :class:`~minilink.core.trajectory.Trajectory`, one sample per frame.

    ``input`` is the pilot: an object with ``open(sys)``, ``poll(t, x) -> (u, stop)``
    and ``close()`` (today's ``PygameInput``, borrowed); ``None`` holds the nominal
    input. ``output`` receives every frame (``open``, ``publish(t, x, u, outputs)``).
    """

    def __init__(
        self,
        sys,
        *,
        frame_dt=1 / 30,
        sim_dt=None,
        renderer="pygame",
        is_3d=False,
        input=None,
        output=None,
        camera_axes=None,
        plot=False,
        plot_renderer="matplotlib",
        backend=None,
        tf=None,
        verbose=False,
    ):
        self.sys = sys
        self.frame_dt = frame_dt
        self.sim_dt = sim_dt
        self.renderer = renderer
        self.is_3d = is_3d
        self.input = input
        self.output = output
        self.camera_axes = camera_axes
        self.plot = plot
        self.plot_renderer = plot_renderer
        self.backend = backend
        self.tf = tf
        self.verbose = verbose

    def run(self, x0=None, t0=0.0):
        """The live session from ``x0`` at ``t0``, until the pilot stops it: a trajectory, one sample per frame."""
        sys = self.sys
        ev = build_evaluator(sys, self.backend)
        p = None

        # The plant's step: S steps of h per frame, the input held
        dt = self.sim_dt or automatic_step_of(sys.solver_info)
        S = max(1, int(np.ceil(self.frame_dt / dt - 1e-9)))
        h = self.frame_dt / S

        # The start
        x = np.asarray(sys.x0 if x0 is None else x0, dtype=float)
        u = np.asarray(ev.u_nominal, dtype=float)
        t = float(t0)
        ts, xs, us = [t], [x], [u]

        # The scene (none when renderer=None), the pilot and the live plot
        animator, scene = open_scene(sys, self.renderer, x, u, t, self.is_3d)
        pilot = self.input or NominalInput(u)
        pilot.open(sys)
        if self.output is not None:
            self.output.open(sys, x0=x, u0=u, t0=t)
        if self.plot:
            raise NotImplementedError("the live plot is graphics' (stage C3): plot=False")
        live_plot = None
        if self.verbose:
            print_session(self, S, h)

        k = 0
        next_tick = time.perf_counter()
        try:
            while self.tf is None or t < self.tf - 1e-9:
                # The pilot: the input of this frame, or the stop
                u, stop = pilot.poll(t, x)
                u = np.asarray(u, dtype=float)
                if stop:
                    break

                # The plant: x(t + frame_dt), u held over the frame
                u_seq = np.repeat(u[None, :], S, axis=0)
                x = np.asarray(ev.rollout(x, u_seq, n_steps=S, dt=h, t0=t)[0][-1], dtype=float)
                k += 1
                t = t0 + k * self.frame_dt
                ts.append(t)
                xs.append(x)
                us.append(u)

                # The picture
                if self.output is not None:
                    self.output.publish(t, x, u, None)
                if scene is not None:
                    events = animator.update_live_frame(scene, x, u, t)
                    if events.get("quit", False):
                        break
                if live_plot is not None:
                    live_plot.update(ev, x, u, t, p)

                # The wall clock: the next frame on its tick
                next_tick += self.frame_dt
                if scene is not None:
                    time.sleep(max(0.0, next_tick - time.perf_counter()))
        except KeyboardInterrupt:
            pass
        finally:
            if scene is not None:
                scene.close_scene()
            pilot.close()
            if live_plot is not None:
                live_plot.close()

        traj = Trajectory(t=np.array(ts), x=np.array(xs).T, u=np.array(us).T)

        return traj


class NominalInput:
    """The pilot of a session without one: the nominal input, never a stop."""

    def __init__(self, u):
        self.u = u

    def open(self, sys):
        """Nothing to open."""

    def poll(self, t, x):
        """The nominal input."""
        return self.u, False

    def close(self):
        """Nothing to close."""


def build_evaluator(sys, backend):
    """The system compiled for the session: the backend named, else JAX when it traces, else NumPy."""
    if backend is not None:
        return sys.compile(backend=backend)
    try:
        ev = sys.compile(backend="jax")
        ev.f(ev.x0, ev.u_nominal, 0.0)
        return ev
    except Exception:  # noqa: BLE001 - a plant that does not trace runs on NumPy
        return sys.compile(backend="numpy")


def open_scene(sys, renderer, x, u, t, is_3d):
    """The live view, drawn at each frame, or ``(None, None)`` with no renderer."""
    if renderer is None:
        return None, None
    # Lazy import: the graphics load on first use, not with the simulation
    from integrated.graphics.animation import live_view

    scene = LiveScene(sys, live_view(sys, x, u, t, renderer=renderer, title=sys.name))
    return scene, scene


class LiveScene:
    """The live view under the two calls the session makes: a frame drawn, the view closed."""

    def __init__(self, sys, view):
        self.sys, self.view = sys, view

    def update_live_frame(self, scene, x, u, t):
        from integrated.graphics.scene import instant_of

        return self.view.live(instant_of(self.sys, x, u, t))

    def close_scene(self):
        self.view.close()


def print_session(sim, S, h):
    """The verbose panel of a session."""
    print(f"Live session of {sim.sys.name}")
    print(f"  frame    {sim.frame_dt:.4f} s, {S} RK4 steps of {h:.2e} s")
    print(f"  drawn by {sim.renderer}")
