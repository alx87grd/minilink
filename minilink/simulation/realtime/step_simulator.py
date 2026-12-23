"""A step diagram or a sampled loop run live: one tick per period of the wall clock, the keyboard or a device read between the ticks."""

from __future__ import annotations

import time

import numpy as np

from minilink.core.backends import require_jax
from minilink.core.compile.evaluators.base import gather_u
from minilink.core.discrete.step_diagram import StepDiagramSystem
from minilink.core.params import lookup
from minilink.core.trajectory import Trajectory
from minilink.simulation.realtime.pygame_input import PygameInput

###############################################################################
# Public API
###############################################################################


class RealtimeStepSimulator:
    """
    Advance a step diagram or a sampled loop live, one tick per period of the wall clock.

    Each tick ``k``, at ``t_k = t0 + k Δ``: ``u_k`` is read from the input (the loop's
    nominal one when there is none), the loop's blocks are evaluated once (every
    signal of the tick, a solve in the loop run once), the view is drawn, the state
    is advanced, ``x_{k+1} = step(x_k, u_k, k)``, and the run waits for the next tick's
    instant. A run behind the wall clock does not wait, and catches up when it can.
    The plant's own advance over the period, its many integration steps, runs compiled
    when JAX traces it; the other blocks run as they are.

    The view draws the loop's continuous plant at its state and at the input the loop
    holds on it; a loop with no plant draws itself. ``blocks`` names other blocks to
    draw at each tick, each at the input the loop feeds it (a sensor's field of view,
    a prediction); ``overlays`` are the scene's fixed drawings.

    Parameters
    ----------
    loop : StepDiagramSystem
        The step diagram or the sampled loop.
    period : float, optional
        The wall time of a tick [s]: a sampled loop's own ``sample_period`` when left
        out, and no other; a step diagram, which has none, needs it.
    frame_dt : float, optional
        The time between two frames [s], a whole number of ticks: the input is read, the
        view drawn and the output published at the frames, the input held between.
        A frame at every tick when left out; give it for a loop whose base tick is
        faster than a screen (a fast estimator beside a slow planner).
    input : RealtimeInput, optional
        The source of the loop's free input; ``None`` holds its nominal value.
    output : RealtimeOutput, optional
        A consumer of each tick's sample and boundary outputs.
    renderer : str or None
        The live view's renderer; ``None`` runs with no view.
    is_3d : bool
        Open the view in 3-D.
    overlays : sequence of Overlay
        Fixed drawings added to the view.
    blocks : sequence of str or (str, str)
        The paths of the blocks drawn at each tick beside the plant; a pair names
        the block's drawing method (``("perception/sensor", "get_cells_geometry")``).
    tf : float, optional
        Stop once the loop's time, which starts at ``t0``, reaches ``tf``.
    verbose : bool
        Print each tick's compute time against its period, and the run's report.
    """

    def __init__(
        self,
        loop,
        *,
        period=None,
        frame_dt=None,
        input=None,
        output=None,
        renderer="pygame",
        is_3d=False,
        overlays=(),
        blocks=(),
        tf=None,
        verbose=False,
    ):
        if not isinstance(loop, StepDiagramSystem):
            raise TypeError(
                "RealtimeStepSimulator requires a step diagram or a sampled loop "
                f"(law % dt @ plant); got {type(loop).__name__}. A continuous system "
                "runs live on RealtimeSimulator"
            )

        self.loop = loop
        self.period = period_of(loop, period)
        self.stride = (
            1 if frame_dt is None else max(int(round(frame_dt / self.period)), 1)
        )
        self.input = input
        self.output = output
        self.renderer = renderer
        self.is_3d = is_3d
        self.tf = tf
        self.verbose = verbose

        # NumPy: the tick's signals are read block by block, outside a compiled run
        self.evaluator = loop.compile(backend="numpy")
        self.scene = LiveScene(loop, self.evaluator, overlays, blocks)
        self.advance = compiled_plant_advance(loop, self.evaluator)
        self.n_frames, self.n_late, self.lag_max = 0, 0, 0.0

    def run(self, x0=None, t0=0.0):
        """Run until the input or the view asks to stop, or ``tf``: the ticks' ``Trajectory``, sample ``k`` the state and the input at ``t_k``."""
        loop, evaluator, scene, period = (
            self.loop,
            self.evaluator,
            self.scene,
            self.period,
        )

        x = np.array(loop.x0 if x0 is None else x0, dtype=float)
        u = np.array(loop.u_nominal, dtype=float)
        k = 0
        self.n_frames, self.n_late, self.lag_max = 0, 0, 0.0
        ts, xs, us = [], [], []

        animator, view = None, None
        try:
            # The output first, the view and the input's window last: they keep the focus
            if self.output is not None:
                self.output.open(loop, x0=x, u0=u, t0=t0)
            if self.renderer is not None:
                # Lazy import: the graphics load on first use, not with the core
                from minilink.graphical.animation.animator import (
                    Animator,
                    make_renderer,
                )

                animator = Animator(scene)
                renderer = make_renderer(self.renderer, animator)
                if not renderer.supports_interactive:
                    raise ValueError(
                        f"renderer={self.renderer!r} does not draw live; use "
                        "'pygame', 'meshcat' or 'matplotlib', or None for no view"
                    )
                view = renderer
                scene.read(x, u, evaluator.signals(x, u, 0, t0=t0))
                animator.open_live_scene(
                    view, scene.x, scene.u, t0, is_3d=self.is_3d, title=loop.name
                )
            if self.input is not None:
                self.input.open(loop)

            stride = self.stride
            frame = stride * period
            start = time.perf_counter()
            while self.tf is None or t0 + k * period < self.tf - 1e-12:
                t = t0 + k * period
                at_frame = k % stride == 0

                # How far the run is behind the wall clock
                lag = time.perf_counter() - start - k * period

                # u_k: the human's or the device's, read at the frames and held between
                stop = False
                if at_frame and self.input is not None:
                    u, stop = self.input.poll(t, x)
                    u = np.asarray(u, dtype=float).reshape(evaluator.m)

                # Every signal of tick k, from one pass of the blocks
                signals = evaluator.signals(x, u, k, t0=t0)

                ts.append(t)
                xs.append(x.copy())
                us.append(u.copy())

                # The view and the output, at the frames
                if at_frame and view is not None:
                    if self.input is not None:
                        d_azimuth, d_elevation = self.input.poll_camera(frame)
                        if d_azimuth != 0.0 or d_elevation != 0.0:
                            view.orbit_camera(d_azimuth, d_elevation)
                    scene.read(x, u, signals)
                    events = animator.update_live_frame(view, scene.x, scene.u, t)
                    stop = stop or events.get("quit", False)
                if at_frame and self.output is not None:
                    self.output.publish(t, x, u, evaluator.boundary_outputs(signals))

                # x_{k+1} = step(x_k, u_k, k), on the signals already read
                x = np.asarray(
                    evaluator.next_from_signals(
                        x, u, k, None, signals, t0=t0, advance=self.advance
                    ),
                    dtype=float,
                )
                k += 1

                if at_frame:
                    self.n_frames += 1
                    self.n_late += lag > frame
                    self.lag_max = max(self.lag_max, lag)
                    if self.verbose:
                        tag = "LATE" if lag > frame else "ok"
                        print(
                            f"\rt={t:.2f}s  behind the clock by {1e3 * max(lag, 0.0):.0f}ms"
                            f" / frame={1e3 * frame:.0f}ms  {tag}   ",
                            end="",
                            flush=True,
                        )
                if stop:
                    break

                # Wait for tick k + 1's instant on the wall clock; a run behind it
                # does not wait, and catches up
                time.sleep(max(start + k * period - time.perf_counter(), 0.0))
        except KeyboardInterrupt:
            pass
        finally:
            if view is not None:
                view.close_scene()
            if self.input is not None:
                self.input.close()
            if self.output is not None:
                self.output.close()

        if self.verbose and k:
            print(
                f"\n{k} ticks of {period:g} s, {self.n_frames} frames, "
                f"{100 * self.n_late / self.n_frames:.0f} % of them late, at most "
                f"{1e3 * self.lag_max:.0f} ms behind the clock"
            )

        traj = Trajectory(t=np.array(ts), x=np.column_stack(xs), u=np.column_stack(us))
        loop.traj = traj

        return traj


def game(loop, *, input=None, **options):
    """``loop`` run live with the keyboard or a gamepad on its free inputs: :class:`RealtimeStepSimulator`'s run, its ``options`` passed on."""
    if input is None:
        input = PygameInput()

    return RealtimeStepSimulator(loop, input=input, **options).run()


###############################################################################
# Internal machinery
###############################################################################


class LiveScene:
    """What the live view draws at a tick: the loop's plant (the loop itself when it has none), the ``blocks`` named, the fixed ``overlays``.

    :meth:`read` takes a tick's state, input and signals; ``x`` and ``u`` are then
    the drawn body's own, and the view's drawing calls return that tick's geometry.
    Every other attribute is the drawn body's.
    """

    def __init__(self, loop, evaluator, overlays=(), blocks=()):
        self.evaluator = evaluator
        self.overlays = tuple(overlays)

        # The body: the continuous plant the loop samples, else the loop
        self.plant_op = evaluator.plan.plant_op
        if self.plant_op is None:
            self.body = loop
        else:
            self.body = getattr(self.plant_op.system, "source", self.plant_op.system)

        # The other blocks drawn, each with the operation that gathers its input
        self.blocks = []
        for entry in blocks:
            path, drawing = (
                (entry, "get_dynamic_geometry") if isinstance(entry, str) else entry
            )
            block = loop.of(path)
            op = evaluator.operation_of(path.split("/"))
            self.blocks.append((block, op, getattr(block, drawing)))
        self.x = np.zeros(0)
        self.u = np.zeros(0)
        self.drawings = {}

    def __getattr__(self, name):
        return getattr(self.body, name)

    def read(self, x, u, signals):
        """Take tick ``k``'s state ``x``, input ``u`` and ``signals``: the body's own ``x`` and ``u``, and the blocks' drawings."""
        op = self.plant_op
        if op is None:
            self.x, self.u = x, u
        else:
            self.x = x[op.local_x_slice]
            self.u = np.asarray(self.evaluator.plant_input_from(signals, u))

        self.drawings = {}
        for block, op, drawing in self.blocks:
            u_block = np.asarray(gather_u(op.gather_sources, op.u_dim, signals, u))
            x_slice = getattr(op, "local_x_slice", None)
            x_block = np.zeros(0) if x_slice is None else x[x_slice]
            self.drawings = merged(self.drawings, drawing(x_block, u_block))

    def get_kinematic_geometry(self):
        geometry = merged({}, self.body.get_kinematic_geometry())
        for overlay in self.overlays:
            geometry = merged(geometry, overlay.get_kinematic_geometry())
        for block, _, _ in self.blocks:
            geometry = merged(geometry, block.get_kinematic_geometry())

        return geometry

    def get_dynamic_geometry(self, x, u, t=0, params=None):
        geometry = merged({}, self.body.get_dynamic_geometry(x, u, t, params))
        for overlay in self.overlays:
            geometry = merged(geometry, overlay.get_dynamic_geometry(t))

        return merged(geometry, self.drawings)


def compiled_plant_advance(loop, evaluator):
    """The plant's advance over a period compiled by JAX, ``advance(system, x, u, t, params)``; ``None`` for a loop with no plant, or a plant JAX does not trace."""
    op = evaluator.plan.plant_op
    if op is None:
        return None

    try:
        jax = require_jax()

        step = jax.jit(op.step_func)

        def advance(system, x, u, t, params):
            return np.asarray(step(x, u, t, params))

        # One call at the start: it compiles here, or shows the plant does not trace
        x0 = np.asarray(loop.x0, dtype=float)[op.local_x_slice]
        params = lookup(evaluator.params_reader(), op.params_path)
        advance(op.system, x0, np.zeros(op.u_dim), 0.0, params)
    except Exception:
        # No JAX, or a plant it does not trace: the evaluator's own step runs instead
        return None

    return advance


def period_of(loop, period):
    """The tick's wall time: a sampled loop's own ``sample_period``, a step diagram's ``period`` given; another period on a sampled loop is refused."""
    sample_period = getattr(loop, "sample_period", None)
    if period is None:
        period = sample_period
    if period is None:
        raise ValueError(
            f"{loop.name!r} has no clock of its own: give the tick's wall time, "
            "period= [s]"
        )
    if sample_period is not None and not np.isclose(period, sample_period):
        raise ValueError(
            f"{loop.name!r} ticks every {sample_period:g} s, not {period:g} s: leave "
            "period= out, or build the loop on another clock (law % dt @ plant)"
        )

    return float(period)


def merged(geometry, more):
    """``geometry`` with the drawings of ``more`` added, frame by frame."""
    result = {frame: list(drawings) for frame, drawings in geometry.items()}
    for frame, drawings in more.items():
        result.setdefault(frame, []).extend(drawings)

    return result
