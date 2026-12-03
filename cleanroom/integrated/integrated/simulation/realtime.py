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

    ``input`` is the pilot: an object with ``open(sys, renderer)``,
    ``read(t, dt) -> (u, stop)`` and ``close()`` (a :class:`PygameInput`); ``None``
    holds the nominal input. ``plot`` is ``True`` (every output port of the system),
    or the names of the outputs to draw live beside the scene.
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
        pilot.open(sys, self.renderer)
        live_plot = (
            LivePlot(sys, self.plot, self.plot_renderer, ev, x, u, t, p)
            if self.plot
            else None
        )
        if self.verbose:
            print_session(self, S, h)

        k = 0
        next_tick = time.perf_counter()
        try:
            while self.tf is None or t < self.tf - 1e-9:
                # The pilot: the input of this frame, or the stop
                u, stop = pilot.read(t, self.frame_dt)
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


class PygameInput:
    """
    The keys (and a gamepad) as the pilot: each axis drives one channel of the system's input.

    ``key_axes=[(key_up, key_down), …]`` pairs, per channel in input order, a key
    that pushes the channel toward its port's upper bound with one that pushes it
    toward its lower bound. ``mode="hold"`` puts the channel at the bound while the
    key is held and back at its nominal value when released; ``mode="rate"`` slews
    it from its nominal value at ``rate`` units per second, clipped to the bounds (a
    setpoint steered by keys). ``joystick_axes=[(axis, sign), …]`` maps a gamepad
    axis to the same channels, overriding the keys when moved. When the scene is
    drawn elsewhere than pygame, a small window opens to receive the keys.
    """

    def __init__(
        self,
        key_axes=None,
        *,
        joystick_axes=None,
        mode="hold",
        rate=1.0,
        joystick_deadzone=0.1,
    ):
        if mode not in ("hold", "rate"):
            raise ValueError(f"mode={mode!r}: pass 'hold' or 'rate'")
        self.key_axes = list(key_axes or [])
        self.joystick_axes = list(joystick_axes or [])
        self.mode = mode
        self.rate = rate
        self.joystick_deadzone = joystick_deadzone

        # The session's pygame, input bounds and setpoint, set by open
        self.pygame = None
        self.joystick = None
        self.nominal = None
        self.lower = None
        self.upper = None
        self.u = None

    def open(self, sys, renderer):
        """Start pygame for the session: the bounds of the system's input, a window for the keys when none is drawn."""
        import pygame

        self.pygame = pygame
        pygame.init()
        if renderer != "pygame":
            pygame.display.set_mode((240, 80))
            pygame.display.set_caption(f"Keys: {sys.name}")
        if self.joystick_axes and pygame.joystick.get_count() > 0:
            self.joystick = pygame.joystick.Joystick(0)

        self.nominal = np.asarray(sys.u_nominal, dtype=float).reshape(-1)
        self.lower = np.concatenate([port.lower for port in sys.inputs.values()])
        self.upper = np.concatenate([port.upper for port in sys.inputs.values()])
        self.u = self.nominal.copy()

    def read(self, t, dt):
        """``(u, stop)``: the input the held keys and the gamepad command, and whether the pilot quit."""
        pygame = self.pygame
        pygame.event.pump()
        held = pygame.key.get_pressed()
        stop = bool(held[pygame.K_ESCAPE]) or bool(pygame.event.peek(pygame.QUIT))

        # Each axis in [−1, 1]: +1 toward the upper bound, −1 toward the lower
        axes = np.zeros(self.nominal.size)
        for i, (key_plus, key_minus) in enumerate(self.key_axes):
            plus = held[pygame.key.key_code(key_plus)]
            minus = held[pygame.key.key_code(key_minus)]
            axes[i] = float(plus) - float(minus)
        if self.joystick is not None:
            for i, (axis, sign) in enumerate(self.joystick_axes):
                a = sign * self.joystick.get_axis(axis)
                if abs(a) > self.joystick_deadzone:
                    axes[i] = a

        # Hold: the bound in the axis' direction, the nominal value at rest;
        # rate: u ← clip(u + rate · a · dt)
        if self.mode == "hold":
            toward = np.where(axes > 0, self.upper, self.lower)
            self.u = self.nominal + np.abs(axes) * (toward - self.nominal)
        else:
            self.u = np.clip(self.u + self.rate * axes * dt, self.lower, self.upper)

        return self.u.copy(), stop

    def close(self):
        """Release the keys' window."""
        if self.pygame is not None:
            self.pygame.display.quit()


###############################################################################
# Internal machinery
###############################################################################


class NominalInput:
    """The pilot of a session without one: the nominal input, never a stop."""

    def __init__(self, u):
        self.u = u

    def open(self, sys, renderer):
        """Nothing to open."""

    def read(self, t, dt):
        """The nominal input."""
        return self.u, False

    def close(self):
        """Nothing to close."""


class LivePlot:
    """A rolling window of the named signals, redrawn every few frames on the signal plot of the graphics."""

    def __init__(self, sys, plot, renderer, ev, x, u, t, p, window_s=10.0, every=3):
        # Lazy import: the graphics load on first use, not with the core
        from minilink.graphical.signals.time_signals import (
            normalize_plot_signals,
            open_time_signal_plot,
            resolve_plot_signals,
        )

        self.names = normalize_plot_signals(
            sys, resolve_plot_signals(sys) if plot is True else tuple(plot)
        )
        self.diagram_names = tuple(n for n in self.names if ":" in n)
        self.port_names = tuple(n for n in self.names if n in sys.outputs)
        self.layout = ev.record_layout(self.diagram_names) if self.diagram_names else ()
        self.window_s = window_s
        self.every = every
        self.samples = []
        self.add(ev, x, u, t, p)
        self.handle = open_time_signal_plot(
            sys, self.window(), signals=self.names, renderer=renderer, pause=1e-3
        )

    def update(self, ev, x, u, t, p):
        """Add this frame's sample; redraw the window every ``every`` frames."""
        self.add(ev, x, u, t, p)
        if len(self.samples) % self.every == 0:
            self.handle.update(self.window(), title=f"t = {t:.2f} s")

    def add(self, ev, x, u, t, p):
        """One sample: the time, the state, the input and the named signals."""
        outputs = ev.outputs(x, u, t, p) if self.port_names else {}
        values = {
            n: np.asarray(outputs[n], dtype=float).reshape(-1) for n in self.port_names
        }
        if self.layout:
            stacked = np.asarray(ev.record_at(x, u, t, p, self.layout), dtype=float)
            row = 0
            for name, slc, op in self.layout:
                size = (slc.stop - slc.start) if slc is not None else op.u_dim
                values[name] = stacked[row : row + size]
                row += size
        self.samples.append((t, x, u, values))
        while self.samples[0][0] < t - self.window_s and len(self.samples) > 2:
            self.samples.pop(0)

    def window(self):
        """The rolling window as a trajectory."""
        t, x, u, values = zip(*self.samples)
        signals = {n: np.stack([v[n] for v in values], axis=1) for n in values[0]}
        return Trajectory(
            t=np.array(t), x=np.array(x).T, u=np.array(u).T, signals=signals
        )

    def close(self):
        """Leave the plot as the session ended."""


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
    """The animator and its live scene, or ``(None, None)`` with no renderer."""
    if renderer is None:
        return None, None
    # Lazy import: the graphics load on first use, not with the simulation
    from minilink.graphical.animation.animator import Animator, make_renderer

    animator = Animator(sys)
    scene = make_renderer(renderer, animator)
    animator.open_live_scene(scene, x, u, t, is_3d=is_3d)
    return animator, scene


def print_session(sim, S, h):
    """The verbose panel of a session."""
    print(f"Live session of {sim.sys.name}")
    print(f"  frame    {sim.frame_dt:.4f} s, {S} RK4 steps of {h:.2e} s")
    print(f"  drawn by {sim.renderer}")
