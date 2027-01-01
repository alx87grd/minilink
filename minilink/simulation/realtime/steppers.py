"""The two kinds of system a live simulation advances over a frame: a continuous one, and a loop on a clock."""

from __future__ import annotations

import time

import numpy as np

from minilink.core.backends import (
    BACKEND_AUTO,
    BACKEND_JAX,
    BACKEND_NUMPY,
    require_jax,
)
from minilink.core.compile.compiler import build_on_auto
from minilink.core.compile.evaluators.base import gather_u, signals_by_name
from minilink.core.params import lookup
from minilink.core.system import automatic_step_of, steps_per_period

# The frame of a continuous system when none is given [s]
DEFAULT_FRAME_DT = 1 / 30.0

# Live ceiling on the substeps per frame of an automatic ``sim_dt``: a live simulation
# prefers a coarser step to a late frame
DEFAULT_SIM_STEPS_PER_FRAME = 10

# Fraction of the frame the automatic ``sim_dt`` leaves to the integration, the
# rest to the drawing and the devices
AUTO_SIM_DT_BUDGET_FRAC = 0.25

# Timed probe frames, after a warm-up, behind an automatic ``sim_dt``
AUTO_SIM_DT_PROBE_REPEATS = 3

###############################################################################
# Public API
###############################################################################


class ContinuousStepper:
    """
    A continuous system over a frame: ``x(t + Δt)``, ``u`` held, in integration steps of about ``sim_dt``.

    ``sim_dt=None`` starts at the finest automatic step and :meth:`calibrate`
    sizes it to the machine.
    """

    def __init__(self, sys, *, frame_dt=None, sim_dt=None, backend=None, overlays=()):
        self.sys = sys
        self.frame_dt = DEFAULT_FRAME_DT if frame_dt is None else float(frame_dt)
        if self.frame_dt <= 0.0:
            raise ValueError(f"frame_dt must be positive, got {frame_dt}")

        self.auto_sim_dt = sim_dt is None
        if sim_dt is None:
            sim_dt = self.frame_dt / self.max_substeps()
        self.sim_dt = float(sim_dt)
        if self.sim_dt <= 0.0:
            raise ValueError(f"sim_dt must be positive, got {sim_dt}")

        self.backend, self.evaluator = build_on_auto(
            lambda backend: sys.compile(backend=backend),
            BACKEND_AUTO if backend is None else backend,
        )
        self.scene = LiveScene(sys, overlays)

    def start(self, x, u, t0):
        """Compile what a frame calls before the wall clock runs; the results are discarded."""
        ready(self.step(x, u, t0, self.frame_dt))
        self.read(x, u, t0)

    def read(self, x, u, t):
        """Take the state and input of the frame at ``t``: what the scene draws and :meth:`outputs` evaluates."""
        self.scene.x, self.scene.u = x, u
        self.t = t

    def outputs(self):
        """The boundary outputs at the frame read."""
        return self.evaluator.outputs(self.scene.x, self.scene.u, self.t)

    def advance(self, x, u, t, *, hold=None, tf=None):
        """The samples of the frame from ``t``, ``([t + Δt], [x(t + Δt)])``: ``Δt`` is ``hold``, else the frame."""
        dt = self.frame_dt if hold is None else hold

        x_next = np.asarray(self.step(x, u, t, dt), dtype=float)

        return [t + dt], [x_next]

    ###########################################################################
    # Internal machinery
    ###########################################################################

    def step(self, x, u, t, dt):
        """``x(t + dt)`` with ``u`` held, a native array."""
        substeps = steps_per_period(dt, self.sim_dt)

        return self.evaluator.step(x, u, t, dt=dt, substeps=substeps)

    def max_substeps(self) -> int:
        """The substeps per frame of the finest automatic ``sim_dt``: the offline simulator's step, at most ``DEFAULT_SIM_STEPS_PER_FRAME``."""
        offline_dt = max(automatic_step_of(self.sys.solver_info), np.finfo(float).eps)
        n_offline = max(1, int(self.frame_dt // offline_dt))

        return min(DEFAULT_SIM_STEPS_PER_FRAME, n_offline)

    def calibrate(self, x, u, t):
        """
        Set the finest ``sim_dt`` whose integration fits ``AUTO_SIM_DT_BUDGET_FRAC`` of a frame.

        The cost per substep is the median time of a few frames at the finest
        automatic step, after one that compiles.
        """
        n_max = self.max_substeps()
        self.sim_dt = self.frame_dt / n_max
        ready(self.step(x, u, t, self.frame_dt))

        times = []
        for _ in range(AUTO_SIM_DT_PROBE_REPEATS):
            start = time.perf_counter()
            ready(self.step(x, u, t, self.frame_dt))
            times.append(time.perf_counter() - start)
        cost_per_substep = sorted(times)[len(times) // 2] / n_max

        n_substeps = n_max
        if cost_per_substep > 0.0:
            n_fit = int(AUTO_SIM_DT_BUDGET_FRAC * self.frame_dt // cost_per_substep)
            n_substeps = max(1, min(n_max, n_fit))
        self.sim_dt = self.frame_dt / n_substeps


class ClockedStepper:
    """
    A step diagram or a sampled loop over a frame, a whole number of ticks: ``x_{k+1} = step(x_k, u, k)``, ``t_k = t0 + k Δ``.

    :meth:`read` evaluates every block of the frame's first tick once; the scene,
    the outputs and the step read those signals, so a solve in the loop runs
    once per tick. The tick runs on NumPy, the plant's advance over the period
    compiled when JAX traces it.
    """

    auto_sim_dt = False

    def __init__(
        self,
        loop,
        *,
        period=None,
        frame_dt=None,
        backend=None,
        overlays=(),
        blocks=(),
    ):
        if backend == BACKEND_JAX:
            raise ValueError(
                "a loop on a clock runs its ticks on NumPy: leave backend= out (JAX "
                "still compiles the plant's advance), or pass 'numpy' for no JAX"
            )

        self.sys = loop
        self.period = period_of(loop, period)

        # A frame holds a whole number of ticks
        if frame_dt is not None and float(frame_dt) <= 0.0:
            raise ValueError(f"frame_dt must be positive, got {frame_dt}")
        self.n_ticks = (
            1 if frame_dt is None else max(int(round(frame_dt / self.period)), 1)
        )
        self.frame_dt = self.n_ticks * self.period

        self.backend = BACKEND_NUMPY
        self.evaluator = loop.compile(backend=BACKEND_NUMPY)
        self.sim_dt = self.period / self.evaluator.plan.dense_points
        self.plant_advance = (
            None
            if backend == BACKEND_NUMPY
            else compiled_plant_advance(loop, self.evaluator)
        )
        self.scene = LoopScene(loop, self.evaluator, overlays, blocks)

        # The simulation's own: the clock's origin, the tick, the signals read at it
        self.t0 = 0.0
        self.k = 0
        self.signals = None

    def start(self, x, u, t0):
        """Set the clock's origin and run a tick before the wall clock does; its result is discarded."""
        self.t0, self.k = t0, 0
        self.read(x, u, t0)
        self.step(x, u)

    def read(self, x, u, t):
        """Every signal of tick ``k``, from one pass of the blocks, and what the scene draws of them."""
        self.signals = self.evaluator.signals(x, u, self.k, t0=self.t0)
        self.scene.read(x, u, self.signals)

    def outputs(self):
        """The signals read, by name: the boundary outputs (``"y"``) and every block's (``"controller:u"``)."""
        evaluator = self.evaluator

        return {
            **signals_by_name(self.signals, evaluator.layout),
            **evaluator.boundary_outputs(self.signals),
        }

    def advance(self, x, u, t, *, hold=None, tf=None):
        """The samples of the frame's ticks, ``([t_{k+1}, …], [x_{k+1}, …])``, stopped at ``tf``."""
        ts, xs = [], []
        for i in range(self.n_ticks):
            if i > 0:
                self.signals = self.evaluator.signals(x, u, self.k, t0=self.t0)
            x = self.step(x, u)
            self.k += 1

            ts.append(self.t0 + self.k * self.period)
            xs.append(x)
            if tf is not None and ts[-1] >= tf - 1e-12:
                break

        return ts, xs

    ###########################################################################
    # Internal machinery
    ###########################################################################

    def step(self, x, u):
        """``x_{k+1} = step(x_k, u_k, k)``, on the signals already read."""
        x_next = self.evaluator.next_from_signals(
            x, u, self.k, None, self.signals, t0=self.t0, advance=self.plant_advance
        )

        return np.asarray(x_next, dtype=float)


###############################################################################
# Internal machinery
###############################################################################


class LiveScene:
    """The system a live view draws, with the fixed ``overlays``; ``x`` and ``u`` are the drawn body's at the frame.

    Every attribute but the drawings is the body's own (its camera, its skin).
    """

    def __init__(self, body, overlays=()):
        self.body = body
        self.overlays = tuple(overlays)
        self.x = np.zeros(0)
        self.u = np.zeros(0)

    def __getattr__(self, name):
        return getattr(self.body, name)

    def get_kinematic_geometry(self):
        geometry = merged({}, self.body.get_kinematic_geometry())
        for overlay in self.overlays:
            geometry = merged(geometry, overlay.get_kinematic_geometry())

        return geometry

    def get_dynamic_geometry(self, x, u, t=0, params=None):
        geometry = merged({}, self.body.get_dynamic_geometry(x, u, t, params))
        for overlay in self.overlays:
            geometry = merged(geometry, overlay.get_dynamic_geometry(t))

        return geometry


class LoopScene(LiveScene):
    """A loop's scene: its continuous plant at the input the loop holds on it (the loop itself when it has none), and the ``blocks`` named, each at the input the loop feeds it."""

    def __init__(self, loop, evaluator, overlays=(), blocks=()):
        self.evaluator = evaluator
        self.plant_op = evaluator.plan.plant_op
        if self.plant_op is None:
            body = loop
        else:
            body = getattr(self.plant_op.system, "source", self.plant_op.system)
        super().__init__(body, overlays)

        # The other blocks drawn, each with the operation that gathers its input
        self.blocks = []
        for entry in blocks:
            path, drawing = (
                (entry, "get_dynamic_geometry") if isinstance(entry, str) else entry
            )
            block = loop.of(path)
            op = evaluator.operation_of(path.split("/"))
            self.blocks.append((block, op, getattr(block, drawing)))
        self.drawings = {}

    def read(self, x, u, signals):
        """Take a tick's state, input and signals: the body's own ``x`` and ``u``, and the blocks' drawings."""
        op = self.plant_op
        if op is None:
            self.x, self.u = x, u
        else:
            self.x = x[op.local_x_slice]
            self.u = np.asarray(self.evaluator.plant_input_from(signals, u))

        self.drawings = {}
        for _, op, drawing in self.blocks:
            u_block = np.asarray(gather_u(op.gather_sources, op.u_dim, signals, u))
            x_slice = getattr(op, "local_x_slice", None)
            x_block = np.zeros(0) if x_slice is None else x[x_slice]
            self.drawings = merged(self.drawings, drawing(x_block, u_block))

    def get_kinematic_geometry(self):
        geometry = super().get_kinematic_geometry()
        for block, _, _ in self.blocks:
            geometry = merged(geometry, block.get_kinematic_geometry())

        return geometry

    def get_dynamic_geometry(self, x, u, t=0, params=None):
        return merged(super().get_dynamic_geometry(x, u, t, params), self.drawings)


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


def ready(x):
    """``x`` once computed: a JAX array is waited for, so that a timing holds its whole cost."""
    return np.asarray(x)
