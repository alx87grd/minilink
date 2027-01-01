"""
The live simulator: a system advanced on the wall clock, its input read from a person or a device.

:class:`RealtimeSimulator` owns the session (the clock, the input, the view, the
output, the record). What a frame computes belongs to the system's kind, in
:mod:`minilink.simulation.realtime.steppers`: a continuous system integrates its
state over the frame, a loop on a clock runs its ticks. The offline simulations are
:class:`~minilink.simulation.simulator.Simulator` and the sampled loop's
``compute_rollout`` and ``compute_trajectory``.

TODO: User Architectural Review — the loop structure and the I/O contracts may
still move.
"""

from __future__ import annotations

import time
import warnings

import numpy as np

from minilink.core.backends import BACKEND_NUMPY
from minilink.core.discrete.step_diagram import StepDiagramSystem
from minilink.core.system import DynamicSystem
from minilink.core.trajectory import Trajectory
from minilink.simulation.realtime.io import RealtimeInput, RealtimeOutput
from minilink.simulation.realtime.live_plot import LiveSignalPlotOutput
from minilink.simulation.realtime.steppers import ClockedStepper, ContinuousStepper
from minilink.simulation.sim_reporting import (
    print_realtime_preamble,
    print_realtime_report,
)

# A stall (a dragged window, a pause of the machine) is made up over at most this
# many frames: the rest is dropped, never played in fast motion
MAX_LAG_FRAMES = 4

# Minimum wall time between two warnings of a late simulation [s]
OVERRUN_WARN_INTERVAL_S = 2.0


class RealtimeSimulator:
    """
    Run a system live: a frame at a time on the wall clock, its input read at each frame.

    ``sys`` is a continuous system or diagram, or a loop on a clock: a sampled loop
    (``law % dt @ plant``) or a step diagram. At each frame, at time ``t``: ``u`` is
    read from the input (the nominal one when there is none), the view and the output
    receive ``(t, x, u)``, the state is advanced with ``u`` held, and the simulation waits
    for the next frame's instant. A late simulation does not wait, and catches up over the
    next frames; a stall longer than ``MAX_LAG_FRAMES`` frames is dropped.

    Parameters
    ----------
    sys : DynamicSystem or StepDiagramSystem
        The system to run. The view of a sampled loop draws its continuous plant, at
        the input the loop holds on it.
    frame_dt : float, optional
        The time between two frames [s]: 1/30 for a continuous system, one tick for a
        loop on a clock, rounded there to a whole number of ticks. Give it for a loop
        whose tick is faster than a screen.
    sim_dt : float, optional
        A continuous system's integration step. ``None`` sizes it at the start of a
        drawn simulation: the finest step, no finer than the offline simulator's, that
        leaves most of the frame to the drawing. A simulation with no view keeps the finest,
        so it is deterministic. A loop's plant integrates by its own substeps.
    period : float, optional
        The wall time of a tick of a step diagram, which has no clock [s]. A sampled
        loop has its own.
    sync : str
        ``"locked"`` advances a continuous system by ``frame_dt`` at each frame;
        ``"realtime"`` by the wall time since the last one, a multiple of ``sim_dt``,
        at most ``MAX_LAG_FRAMES`` frames. A loop on a clock is ``"locked"``.
    renderer : str or None
        The live view's renderer (``"pygame"``, ``"meshcat"``, ``"matplotlib"``);
        ``None`` runs with no view.
    is_3d : bool
        Open the view in 3-D.
    overlays : sequence of Overlay
        Fixed drawings added to the view.
    blocks : sequence of str or (str, str)
        The paths of a loop's blocks drawn beside its plant, each at the input the
        loop feeds it; a pair names the block's drawing method
        (``("perception/sensor", "get_cells_geometry")``).
    input : RealtimeInput, optional
        The source of the free input; ``None`` holds its nominal value.
    output : RealtimeOutput, optional
        A consumer of each frame's sample.
    plot : bool or sequence of str or (System, str)
        Open a live plot of the signals over a rolling window: ``True`` shows the
        signals of :func:`~minilink.graphical.signals.resolve_plot_signals`, a
        sequence names them.
    plot_renderer : str
        The live plot's renderer (``"matplotlib"`` or ``"plotly"``).
    backend : str or None
        A continuous system's evaluator, ``"numpy"`` or ``"jax"``; ``None`` or
        ``"auto"`` takes JAX when it traces the system, else NumPy. A loop on a clock
        runs its ticks on NumPy and compiles its plant's advance with JAX when it
        can; ``"numpy"`` keeps JAX out.
    max_steps : int, optional
        Stop after this many frames.
    tf : float, optional
        Stop once the simulation time reaches ``tf``.
    verbose : bool
        Print the set-up, each frame's compute time against its budget, and a report.

    Notes
    -----
    Sample ``k`` of the trajectory is the state at ``t_k`` and the input applied from it, as
    in ``compute_rollout``; the end sample repeats the last input.

    A frame whose computation exceeds ``frame_dt`` counts in ``n_overruns`` and raises
    a :class:`UserWarning`, at most one every ``OVERRUN_WARN_INTERVAL_S``.
    """

    def __init__(
        self,
        sys,
        *,
        frame_dt=None,
        sim_dt=None,
        period=None,
        sync="locked",
        renderer="pygame",
        is_3d=False,
        overlays=(),
        blocks=(),
        input=None,
        output=None,
        plot=False,
        plot_renderer="matplotlib",
        backend=None,
        max_steps=None,
        tf=None,
        verbose=False,
    ):
        if sync not in ("locked", "realtime"):
            raise ValueError(f"sync must be 'locked' or 'realtime', got {sync!r}")
        if input is not None and not isinstance(input, RealtimeInput):
            raise TypeError("input must be a RealtimeInput or None")
        if output is not None and not isinstance(output, RealtimeOutput):
            raise TypeError("output must be a RealtimeOutput or None")
        require_plot_flag(plot)

        # The system's kind, compiled
        start = time.perf_counter()
        self.stepper = stepper_of(
            sys,
            frame_dt=frame_dt,
            sim_dt=sim_dt,
            period=period,
            sync=sync,
            overlays=overlays,
            blocks=blocks,
            backend=backend,
        )
        self.compile_s = time.perf_counter() - start

        # The session
        self.sys = sys
        self.sync = sync
        self.renderer = renderer
        self.is_3d = is_3d
        self.input = input
        self.output = realtime_output_of(output, plot, plot_renderer=plot_renderer)
        self.max_steps = max_steps
        self.tf = tf
        self.verbose = bool(verbose)

        # The view, built here so that a wrong renderer is refused before the simulation
        self.animator, self.view = None, None
        if renderer is not None:
            self.animator, self.view = live_view_of(self.stepper.scene, renderer)

        # The last simulation's
        self.last_traj = None
        self.n_overruns = 0

    @property
    def frame_dt(self):
        """The time between two frames [s]."""
        return self.stepper.frame_dt

    @property
    def sim_dt(self):
        """The integration step [s]: a continuous system's, or that of a loop's plant."""
        return self.stepper.sim_dt

    @property
    def backend(self):
        """The evaluator's backend, ``"numpy"`` or ``"jax"``."""
        return self.stepper.backend

    @property
    def evaluator(self):
        """The compiled system."""
        return self.stepper.evaluator

    def run(self, x0=None, t0=0.0):
        """
        Run until the input or the view asks to stop, ``max_steps`` frames, or ``tf``: return the :class:`Trajectory`.

        Parameters
        ----------
        x0 : np.ndarray, optional
            Initial state (defaults to ``sys.x0``).
        t0 : float
            Initial simulation time.
        """
        sys = self.sys
        stepper = self.stepper
        view = self.view
        frame_dt = stepper.frame_dt

        x = np.array(sys.x0 if x0 is None else x0, dtype=float).reshape(sys.n)
        u = np.array(sys.u_nominal, dtype=float)
        t = float(t0)

        self.warm_up(x, u, t)

        # Sample k: the state at t_k, and the input applied from it
        ts, xs, us = [t], [x], []

        opened = []
        n_frames = 0
        self.n_overruns = 0
        run_start = time.perf_counter()
        try:
            # The output first, the view and the input's window last: they keep the focus
            if self.output is not None:
                self.output.open(sys, x0=x, u0=u, t0=t)
                opened.append(self.output.close)
            if view is not None:
                self.open_view(t)
                opened.append(view.close_scene)
            if self.input is not None:
                self.input.open(sys)
                opened.append(self.input.close)

            last_warning = None
            due = run_start = last_start = time.perf_counter()
            while True:
                start = time.perf_counter()

                # u: the person's or the device's, held over the frame
                stop = False
                if self.input is not None:
                    u, stop = self.input.poll(t, x)
                    u = np.array(u, dtype=float).reshape(sys.m)
                stepper.read(x, u, t)

                # The view and the output, at (t, x, u)
                if view is not None:
                    stop = self.draw_frame(t) or stop
                if self.output is not None:
                    needed = self.output.needs_boundary_outputs
                    self.output.publish(t, x, u, stepper.outputs() if needed else {})

                # x over the frame, u held
                hold = None
                if self.sync == "realtime" and n_frames > 0:
                    hold = self.hold_of(start - last_start)
                t_new, x_new = stepper.advance(x, u, t, hold=hold, tf=self.tf)
                last_start = start
                n_frames += 1

                ts.extend(t_new)
                xs.extend(x_new)
                us.extend([u] * len(t_new))
                t, x = ts[-1], xs[-1]

                # The frame's computation against its budget
                compute_s = time.perf_counter() - start
                if compute_s > frame_dt:
                    self.n_overruns += 1
                    last_warning = self.warn_overrun(compute_s, last_warning)
                if self.verbose:
                    print_frame_status(t, compute_s, frame_dt)

                if stop:
                    break
                if self.max_steps is not None and n_frames >= self.max_steps:
                    break
                if self.tf is not None and t >= self.tf - 1e-12:
                    break

                due = self.wait_for_next_frame(due)
        except KeyboardInterrupt:
            pass
        finally:
            if self.verbose and n_frames:
                print()
            for close in reversed(opened):
                close()

        if self.verbose:
            print_realtime_report(
                elapsed_s=time.perf_counter() - run_start,
                n_frames=n_frames,
                n_overruns=self.n_overruns,
                t_final=t,
                x_final=x,
            )

        # The end sample holds the last input
        us.append(u if not us else us[-1])
        traj = Trajectory(t=np.array(ts), x=np.column_stack(xs), u=np.column_stack(us))
        self.last_traj = traj

        return traj

    ###########################################################################
    # Internal machinery
    ###########################################################################

    def warm_up(self, x, u, t):
        """Size the step and compile before the wall clock runs, the scene left at the initial sample."""
        stepper = self.stepper

        # A drawn simulation sizes its step to the machine; a simulation with no view keeps the finest
        start = time.perf_counter()
        if stepper.auto_sim_dt and self.view is not None:
            stepper.calibrate(x, u, t)
        stepper.start(x, u, t)
        if self.output is not None and self.output.needs_boundary_outputs:
            stepper.outputs()

        if self.verbose:
            print_realtime_preamble(
                system_name=self.sys.name,
                n=self.sys.n,
                m=self.sys.m,
                x0=x,
                t0=t,
                frame_dt=stepper.frame_dt,
                sim_dt=stepper.sim_dt,
                sim_dt_auto=stepper.auto_sim_dt,
                sync=self.sync,
                backend=stepper.backend,
                renderer=self.renderer,
                compile_s=self.compile_s,
                warm_up_s=time.perf_counter() - start,
                tf=self.tf,
                max_steps=self.max_steps,
            )

    def open_view(self, t):
        """Open the live view on the scene's initial frame."""
        scene = self.stepper.scene
        self.animator.open_live_scene(
            self.view,
            scene.x,
            scene.u,
            t,
            is_3d=self.is_3d,
            title=f"Realtime: {self.sys.name}",
        )

    def draw_frame(self, t) -> bool:
        """Draw the scene at ``t``, the camera turned by the input; whether the view asks to stop."""
        scene = self.stepper.scene
        if self.input is not None:
            d_azimuth, d_elevation = self.input.poll_camera(self.frame_dt)
            if d_azimuth != 0.0 or d_elevation != 0.0:
                self.view.orbit_camera(d_azimuth, d_elevation)
        events = self.animator.update_live_frame(self.view, scene.x, scene.u, t)

        return events.get("quit", False)

    def hold_of(self, elapsed):
        """``elapsed`` as a multiple of ``sim_dt``, at most ``MAX_LAG_FRAMES`` frames: JAX traces one step per substep count."""
        clamped = min(max(elapsed, self.sim_dt), MAX_LAG_FRAMES * self.frame_dt)
        n_substeps = max(1, int(round(clamped / self.sim_dt)))

        return n_substeps * self.sim_dt

    def wait_for_next_frame(self, due):
        """Sleep until the next frame's instant, one frame after ``due``, and return it: a late simulation does not sleep, its lag kept up to ``MAX_LAG_FRAMES`` frames."""
        # A frame that advances by the measured time has no lag to make up
        max_lag = 0.0 if self.sync == "realtime" else MAX_LAG_FRAMES * self.frame_dt

        now = time.perf_counter()
        due = max(due + self.frame_dt, now - max_lag)
        time.sleep(max(due - now, 0.0))

        return due

    def warn_overrun(self, compute_s, last_warning):
        """Warn that a frame exceeded its budget, at most once per interval; the time of the last warning."""
        now = time.perf_counter()
        if last_warning is not None and now - last_warning < OVERRUN_WARN_INTERVAL_S:
            return last_warning

        if isinstance(self.stepper, ClockedStepper):
            tip = "try a larger frame_dt, a slower clock, or a lighter renderer"
        elif self.backend == BACKEND_NUMPY:
            tip = "try backend='jax' or a larger frame_dt / sim_dt"
        else:
            tip = "try a larger frame_dt / sim_dt, or a lighter renderer"
        warnings.warn(
            f"RealtimeSimulator is behind real time: frame took "
            f"{compute_s * 1000:.1f} ms (budget {self.frame_dt * 1000:.1f} ms, "
            f"~{1.0 / compute_s:.1f} Hz vs {1.0 / self.frame_dt:.1f} Hz target, "
            f"backend={self.backend!r}, overruns={self.n_overruns}). "
            f"Suggestion: {tip}.",
            UserWarning,
            stacklevel=3,
        )

        return now


###############################################################################
# Internal machinery
###############################################################################


def stepper_of(sys, *, frame_dt, sim_dt, period, sync, overlays, blocks, backend):
    """The stepper of the system's kind; an option of the other kind is refused."""
    if isinstance(sys, DynamicSystem):
        if period is not None or blocks:
            raise ValueError(
                "period= and blocks= are a loop's on a clock: a continuous system "
                "takes frame_dt=, and its view draws every block"
            )
        return ContinuousStepper(
            sys, frame_dt=frame_dt, sim_dt=sim_dt, backend=backend, overlays=overlays
        )

    if isinstance(sys, StepDiagramSystem):
        if sim_dt is not None or sync != "locked":
            raise ValueError(
                "sim_dt= and sync='realtime' are a continuous system's: a loop on a "
                "clock advances by its ticks, its plant by its own substeps"
            )
        return ClockedStepper(
            sys,
            period=period,
            frame_dt=frame_dt,
            backend=backend,
            overlays=overlays,
            blocks=blocks,
        )

    raise TypeError(
        "RealtimeSimulator runs a continuous system (DynamicSystem), a sampled loop "
        f"(law % dt @ plant) or a step diagram; got {type(sys).__name__}"
    )


def live_view_of(scene, renderer):
    """``(animator, view)`` of the scene; a renderer that does not draw live is refused."""
    # Lazy import: the graphics load on first use, not with the core
    from minilink.graphical.animation.animator import Animator, make_renderer

    animator = Animator(scene)
    view = make_renderer(renderer, animator)
    if not view.supports_interactive:
        raise ValueError(
            f"renderer={renderer!r} does not support interactive loops; "
            "use it with render() or animate() on a precomputed trajectory."
        )

    return animator, view


def print_frame_status(t, compute_s, frame_dt):
    """The simulation's one live line: a frame's compute time against its budget."""
    tag = "LATE" if compute_s > frame_dt else "ok"
    message = (
        f"t={t:.2f}s  compute={compute_s * 1000:.1f}ms / "
        f"budget={frame_dt * 1000:.1f}ms  {tag}"
    )
    print(f"\r{message:<72}", end="", flush=True)


class CompositeOutput(RealtimeOutput):
    """Fan out lifecycle and per-frame samples to multiple :class:`RealtimeOutput`s."""

    def __init__(self, outputs):
        self.outputs = tuple(outputs)

    @property
    def needs_boundary_outputs(self):
        """Whether one of the outputs reads them; a live plot knows once it is open."""
        return any(out.needs_boundary_outputs for out in self.outputs)

    def open(self, sys, *, x0=None, u0=None, t0=0.0):
        for out in self.outputs:
            out.open(sys, x0=x0, u0=u0, t0=t0)

    def publish(self, t, x, u, outputs):
        for out in self.outputs:
            out.publish(t, x, u, outputs)

    def close(self):
        for out in self.outputs:
            out.close()


def require_plot_flag(plot) -> None:
    """Refuse a renderer name as ``plot``: the renderer is ``plot_renderer``, ``plot`` is ``True`` or the signals."""
    if isinstance(plot, str):
        raise ValueError(
            f"plot={plot!r}: pass plot=True or a sequence of signal names, and the "
            "renderer as plot_renderer='matplotlib' or 'plotly'"
        )


def realtime_output_of(output, plot, *, plot_renderer: str = "matplotlib"):
    """The user's ``RealtimeOutput``, with a ``LiveSignalPlotOutput`` beside it when ``plot`` asks for one."""
    if plot is False or plot is None:
        return output

    signals = None if plot is True else tuple(plot)
    plot_out = LiveSignalPlotOutput(signals=signals, renderer=plot_renderer)
    if output is None:
        return plot_out
    return CompositeOutput((plot_out, output))
