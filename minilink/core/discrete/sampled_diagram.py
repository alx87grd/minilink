"""The sampled diagram: a step diagram with a clocked block, the computer and ``computer @ plant``."""

from __future__ import annotations

import copy
import warnings
from math import gcd

import numpy as np

from minilink.core.backends import array_module
from minilink.core.discrete.sampled_system import (
    DiscretizedSystem,
    NativeSampledSystem,
    SampledSystem,
    sampled_substeps,
)
from minilink.core.discrete.step_diagram import StepDiagramSystem
from minilink.core.system import DynamicSystem, System
from minilink.core.trajectory import Trajectory
from minilink.core.wiring import (
    WiredDiagramMixin,
    diagram_inside,
    require_x0_size,
    stacked_x0,
    write_through_x0,
)

# The clocks' grid: every period is a whole number of nanoseconds, to a relative
# tolerance, and their common base is the greatest common divisor on that grid
NANOSECONDS_PER_SECOND = 10**9
PERIOD_RATIO_TOL = 1e-9


###############################################################################
# Public API
###############################################################################


class SampledDiagramSystem(StepDiagramSystem):
    """
    A step diagram on a clock: its blocks fire on a common base tick ``Δ``.

    The base period ``Δ`` (:attr:`sample_period`) is the greatest common divisor
    of the clocked blocks' periods; a block of period ``d·Δ`` fires on the ticks
    ``k mod d = 0`` and holds its outputs in between, each held output a state
    slot after the blocks' states (a zero-order hold is a memory). One pure map
    on the base tick, ``X_{k+1} = F(X_k, U_k, k)``, whose plan hands every
    block the time of the loop: ``t_k = t0 + k·Δ`` in seconds to a block
    whose equations are in seconds (a static block, a system on a clock), its
    own count ``k // d`` to a tick law on a clock, the base count ``k`` to a bare
    tick law. Signals propagate within the tick. A sampled box nested inside is
    inlined into the one plan at compile.

    ``(filt % 0.01) >> (ctl % 0.1)`` is a sampled diagram (a multi-rate
    computer); ``(pid % 0.01) @ plant`` is one, its plant the one continuous
    block, found by its type and integrated inside every base period (the
    compile's ``substeps`` and ``solver``).
    """

    @property
    def sample_period(self):
        """The base period ``Δ`` in seconds: the greatest common divisor of the clocked blocks' periods."""
        return base_period_of(clock_periods(self))

    def add_subsystem(self, sys, sys_id=None):
        """Add a step, static or clocked block (or a box of them) under a unique id, and return the id."""
        sys_id = super().add_subsystem(sys, sys_id)
        self.add_hold_slots()

        return sys_id

    @property
    def x0(self):
        """The loop's initial state: its blocks' ``x0`` (a view), then the held outputs' own start."""
        x0 = np.concatenate([stacked_x0(self.subsystems), self.hold_x0])
        x0.flags.writeable = False

        return x0

    @x0.setter
    def x0(self, value):
        value = np.array(value, dtype=float).reshape(-1)
        require_x0_size(self, value, self.n)

        # The blocks' slices to the blocks, the held outputs' to this level
        n_blocks = self.n - self.hold_dim
        write_through_x0(self, value[:n_blocks], n_blocks)
        self.hold_x0 = value[n_blocks:]

    def divisor_of(self, sys) -> int:
        """The block's divisor ``d``: it fires on the ticks ``k mod d = 0`` of the base clock."""
        if not isinstance(sys, SampledSystem):
            return 1

        return divisor_of(sys.sample_period, self.sample_period)

    def step(self, x, u, k=0, params=None):
        """
        ``X_{k+1}`` of the loop at its tick ``k``, the clock's origin at 0.

        The compiled plan is the one owner of the schedule (the divisors, the
        holds and each block's time): this runs it on the array's backend.
        """
        xp = array_module(x, u)
        backend = "numpy" if xp is np else "jax"
        ev = self.compile(backend=backend)

        x_next = ev.step(x, u, k, params)

        return x_next

    def h(self, x, u, k=0, params=None):
        """
        Output ``y_k`` of the loop at its tick ``k``, the clock's origin at 0.

        The compiled plan hands each block its own time (seconds or its count),
        as in :meth:`step`; a loop without a ``y`` port has the empty output.
        """
        xp = array_module(x, u)

        if "y" not in self.outputs:
            return xp.zeros(0)

        backend = "numpy" if xp is np else "jax"
        ev = self.compile(backend=backend)

        y = ev.outputs(x, u, k, params)["y"]

        return y

    def compile(self, *, backend="numpy", verbose=False, substeps=None, solver=None):
        """
        Compile the sampled diagram into its stateless evaluator, the schedule in its plan.

        ``substeps`` and ``solver`` choose the plant's integration inside each
        base period (``None`` keeps the automatic step, ``⌈Δ / Δt⌉`` RK4 steps);
        a diagram with no continuous plant takes neither.
        """
        # Lazy import: a cycle, the compiler reads SampledDiagramSystem from here
        from minilink.core.compile.compiler import compile

        return compile(
            self, backend=backend, verbose=verbose, substeps=substeps, solver=solver
        )

    def animate(
        self,
        traj=None,
        *,
        speed=1.0,
        is_3d=False,
        scene_title: str | None = None,
        camera=None,
        overlays=None,
        renderer="matplotlib",
        show=True,
    ):
        """
        Animate the loop on its own run: its plant, and every other block that draws.

        The plant is drawn at its states and the input the loop held on it each
        period. Another block with a drawing (a sensor's field of view, a path
        it perceives) is drawn beside it at the input it read
        (:meth:`block_overlays`), from what the run holds: no block of the
        computer is evaluated to draw, so a controller never solves again. A
        run that does not record the plant's input reads it once per tick (a
        pure MPC solves once per tick), never once per frame. A loop with no
        plant (a computer alone) animates as any diagram. The keywords are
        :meth:`~minilink.core.facades.animation.SystemAnimation.animate`'s.
        """
        # The animation's keywords, handed on unchanged to the plant's animate
        options = dict(
            speed=speed,
            is_3d=is_3d,
            renderer=renderer,
            show=show,
            scene_title=scene_title,
            camera=camera,
            overlays=overlays,
        )

        # The run passed, else the last one computed, else a fresh one
        if traj is None:
            traj = self.traj if self.traj is not None else self.compute_trajectory()

        # The plant's own run, drawn by the continuous plant it samples
        plant = self.continuous_plant()
        if plant is None:
            return super().animate(traj, **options)

        # The other blocks that draw, each at the input it read, under the caller's overlays
        plant_traj = self.subsystem_trajectory("plant", traj)
        options["overlays"] = [
            *block_overlays_of(self, traj, plant_traj),
            *(overlays or []),
        ]

        return plant.animate(plant_traj, **options)

    def block_overlays(self, traj):
        """
        The drawing of every block beside the plant along ``traj``: one overlay per block that draws.

        A block's input along the run is read, port by port, from what the run
        holds: a recorded signal, an output of the plant (computed from its
        state), an input on the loop's edge, or the port's nominal value when
        it is open. No block of the computer is evaluated. A block that reads
        the plant is drawn at the plant's output of each frame, moving with it
        between two ticks; one that reads a recorded output of the computer
        changes at the ticks. A block whose input
        comes from an output the run does not hold is left out, with a warning
        that names the signal to record; so is a block with states of its own.
        """
        plant_traj = self.subsystem_trajectory("plant", traj)

        return block_overlays_of(self, traj, plant_traj)

    def rebuilt_trajectory(self, path, traj, params=None):
        """
        The plant's trajectory with the input the loop fed it, gathered again at each tick.

        ``x`` is the plant's state slice; ``u`` the input the compiled plan
        gathers at each tick, held over the samples of its period, the end
        sample holding the last tick's. Another block's input is not rebuilt.
        """
        ev = self.compile()
        op = ev.plan.plant_op
        if path != "plant" or op is None:
            return super().rebuilt_trajectory(path, traj, params)
        t0 = float(traj.t[0])
        n_samples = traj.t.size

        # S = the samples per period of this trajectory: a dense one's substeps, a rollout's one
        S = samples_per_period(traj, self.sample_period)

        # u_k = the plant's gathered input at tick k, held over the samples of its period
        # and, for the last tick, over the end sample
        ticks = np.minimum(np.arange(n_samples) // S, (n_samples - 1) // S - 1)
        u = np.zeros((int(op.u_dim), n_samples))
        for k in np.unique(ticks):
            samples = np.flatnonzero(ticks == k)
            first = samples[0]
            u_k = ev.plant_input(
                traj.x[:, first], traj.u[:, first], int(k), params, t0=t0
            )
            u[:, samples] = np.asarray(u_k).reshape(-1, 1)

        x = traj.x[op.local_x_slice]

        return Trajectory(t=traj.t, x=x, u=u)

    ###########################################################################
    # Internal machinery
    ###########################################################################

    def continuous_plant(self):
        """The loop's continuous plant, ``None`` for a loop of step blocks alone."""
        op = self.compile().plan.plant_op
        if op is None:
            return None

        return getattr(op.system, "source", op.system)

    def require_subsystem(self, sys, sys_id):
        """Refuse a second continuous block with states: the loop has one plant, every other block joins it on a clock."""
        require_sampled_subsystem(sys, sys_id, self.subsystems)

    def add_hold_slots(self):
        """Append one state slot per output of a block that fires slower than the base tick.

        A sampled box inside holds its own slow blocks in its own state; this
        level adds the blocks it makes slower than they are in their box.
        """
        holds = held_ports(self)

        # The slots after the blocks' states, zero at the start (every block fires at
        # k = 0); a start set on them stays while their size does, and a layout change
        # under a start that is not zero is refused
        start = self.n
        self.hold_index = {}
        labels = []
        for path, port_id, dim in holds:
            self.hold_index[(path, port_id)] = (start, start + dim)
            labels.extend(
                f"{'/'.join(path)}:{port_id}[{i}] (memory)"
                if dim > 1
                else f"{'/'.join(path)}:{port_id} (memory)"
                for i in range(dim)
            )
            start += dim
        self.hold_dim = start - self.n
        if self.hold_x0.size != self.hold_dim:
            require_no_hold_start(self, labels)
            self.hold_x0 = np.zeros(self.hold_dim)
        if not self.hold_dim:
            return

        state = self.state
        state.dim = start
        state.labels = list(state.labels) + labels
        state.units = list(state.units) + [""] * self.hold_dim
        state.lower = np.concatenate([state.lower, np.full(self.hold_dim, -np.inf)])
        state.upper = np.concatenate([state.upper, np.full(self.hold_dim, np.inf)])
        state.nominal_value = np.concatenate(
            [state.nominal_value, np.zeros(self.hold_dim)]
        )
        self.n = start


def require_no_hold_start(diagram, labels) -> None:
    """Refuse a change of the held outputs' layout under a start set on them: it would be dropped."""
    if np.any(diagram.hold_x0 != 0.0):
        raise ValueError(
            f"{diagram.name} holds a start on its held outputs "
            f"({diagram.hold_x0.size} slots) and its layout changed to {labels}: set "
            "the start (x0) again after adding blocks"
        )


def diagram_on_clock(diagram, dt):
    """
    ``diagram % dt``: a sampled diagram of the same blocks and wiring, each block ``% dt``.

    A sampled diagram keeps its kind and its own attributes (a zero-delay MPC
    its planner's face); a tick diagram becomes a :class:`SampledDiagramSystem`.
    """
    require_no_clocks(diagram)

    # The same kind with empty wiring, or a sampled diagram for a tick diagram
    if isinstance(diagram, SampledDiagramSystem):
        clocked = copy.copy(diagram)
        StepDiagramSystem.__init__(clocked)
    else:
        clocked = SampledDiagramSystem()

    # Each block on the clock: a static block reads seconds, a tick law its count
    for sys_id, sys in diagram.subsystems.items():
        clocked.add_subsystem(sys % dt, sys_id)

    # The edge inputs, the wiring and the edge outputs, as they were
    for port_id, port in diagram.inputs.items():
        clocked.inputs[port_id] = copy.copy(port)
    for target_sys_id, sources in diagram.connections.items():
        if target_sys_id == "output":
            continue
        for target_port_id, source in sources.items():
            if source is not None:
                clocked.connect(*source, target_sys_id, target_port_id)
    for port_id, port in diagram.outputs.items():
        clocked.connect_new_output_port(
            *port.source,
            port_id,
            port.declared_dependencies,
            nominal_value=port.nominal_value,
            labels=port.labels,
            units=port.units,
            lower=port.lower,
            upper=port.upper,
        )
    clocked.name = f"{diagram.name} % {float(dt):g}"

    return clocked


def plants_on_the_base_clock(diagram, substeps=None, solver=None):
    """
    ``(clocked, paths)``: the diagram with each continuous system on its base clock, a view sharing every block, and their paths.

    The plant of a loop is the one continuous system among its blocks, at any
    depth: it is integrated inside every base period ``Δ`` in ``substeps`` steps
    of ``solver`` (``None``: the automatic step, ``⌈Δ / Δt⌉`` RK4 steps, ``Δt``
    the continuous simulator's automatic step of the plant). The copy shares
    the blocks, their numbers and their starts. A diagram with no plant refuses
    the knobs: it has nothing integrated inside its periods.
    """
    base = diagram.sample_period
    clocked, paths = clock_plants(diagram, base, substeps, solver)
    if not paths and (substeps is not None or solver is not None):
        raise ValueError(
            f"{diagram.name} has no continuous plant: its blocks run on the clock "
            "alone, there is no integration step to choose (dt=, substeps=, solver=)"
        )

    return clocked, paths


def clock_plants(diagram, base, substeps, solver, prefix=()):
    """A shallow copy of ``diagram`` with every continuous block on the clock ``base``, at any depth, and their paths."""
    subsystems = dict(diagram.subsystems)
    paths = []
    for sys_id, sys in diagram.subsystems.items():
        path = (*prefix, sys_id)
        if has_continuous_states(sys):
            subsystems[sys_id] = plant_on_clock(sys, base, substeps, solver)
            paths.append(path)
        elif isinstance(sys, StepDiagramSystem):
            inner, inner_paths = clock_plants(sys, base, substeps, solver, path)
            subsystems[sys_id] = inner
            paths.extend(inner_paths)
    if not paths:
        return diagram, ()

    clocked = copy.copy(diagram)
    clocked.subsystems = subsystems

    return clocked, tuple(paths)


def plant_on_clock(plant, base, substeps, solver):
    """The plant on the clock ``base``: ``substeps`` steps of ``solver`` per period, ``None`` the automatic step (RK4)."""
    substeps = sampled_substeps(plant, base) if substeps is None else substeps
    solver = "rk4" if solver is None else solver
    sampled = DiscretizedSystem(plant, base, solver=solver, substeps=substeps)
    sampled.name = plant.name

    return sampled


def has_continuous_states(sys) -> bool:
    """Whether ``sys`` is a continuous system with states: a loop's plant."""
    return isinstance(sys, DynamicSystem) and sys.n > 0


def samples_per_period(rollout, period) -> int:
    """``S``, the samples per base period of a run: its own spacing read (the dense run's substeps, a ticks run's one)."""
    n_samples = rollout.t.size
    period = float(period)
    spacing = float(rollout.t[1] - rollout.t[0]) if n_samples > 1 else period

    return max(1, int(round(period / spacing)))


def clock_periods(diagram):
    """The periods of every clocked block of ``diagram``, nested boxes included."""
    periods = []
    for sys in diagram.subsystems.values():
        if isinstance(sys, SampledSystem):
            periods.append(sys.sample_period)
        elif isinstance(sys, WiredDiagramMixin):
            periods.extend(clock_periods(sys))
    return periods


def base_period_of(periods):
    """The greatest common divisor of ``periods`` on a nanosecond grid, refused off the grid."""
    if not periods:
        return None
    require_clocks(periods)

    # Δ = gcd of the periods counted in nanoseconds
    ticks = [round(float(p) * NANOSECONDS_PER_SECOND) for p in periods]
    for p, n in zip(periods, ticks):
        off_grid = abs(
            float(p) - n / NANOSECONDS_PER_SECOND
        ) > PERIOD_RATIO_TOL * float(p)
        if n < 1 or off_grid:
            raise ValueError(
                f"a block's period {p!r} s is not a whole number of nanoseconds; "
                "give the clocks commensurate periods"
            )
    base = gcd(*ticks)

    return base / NANOSECONDS_PER_SECOND


def divisor_of(period, base) -> int:
    """``d = period / Δ``, a whole number to :data:`PERIOD_RATIO_TOL`, else refused."""
    ratio = float(period) / float(base)
    d = round(ratio)
    if d < 1 or abs(ratio - d) > PERIOD_RATIO_TOL * max(1.0, ratio):
        raise ValueError(
            f"a block's period {period:g} s is not a whole multiple of the base "
            f"period {base:g} s; give the clocks commensurate periods"
        )
    return int(d)


###############################################################################
# Internal machinery
###############################################################################


def held_ports(diagram):
    """``(block path, port, dim)`` of every output this level holds: slower than its base, not held by a box inside."""
    base = diagram.sample_period
    holds = []
    for path, sys, held_inside in leaves_of(diagram):
        if held_inside or not isinstance(sys, SampledSystem):
            continue
        if divisor_of(sys.sample_period, base) == 1:
            continue
        for port_id, port in sys.outputs.items():
            holds.append((path, port_id, port.dim))
    return holds


def leaves_of(diagram, prefix=()):
    """``(path, leaf, held inside)`` of every leaf block, nested boxes walked; a box's own holds marked."""
    for sys_id, sys in diagram.subsystems.items():
        path = (*prefix, sys_id)
        if not isinstance(sys, WiredDiagramMixin):
            yield path, sys, False
            continue
        hold_index = getattr(sys, "hold_index", {})
        for leaf_path, leaf, held in leaves_of(sys, path):
            inside = leaf_path[len(path) :]
            held_here = held or any(
                (inside, port) in hold_index for port in leaf.outputs
            )
            yield leaf_path, leaf, held_here


def require_no_clocks(diagram):
    """Refuse to clock a diagram that already holds a clocked block: clock each block once."""
    periods = clock_periods(diagram)
    if periods:
        raise TypeError(
            f"{diagram.name} already holds blocks on a clock of {periods[0]:g} s: "
            "clock the unclocked diagram, or clock its blocks one by one"
        )


def require_sampled_subsystem(sys, sys_id, subsystems):
    """Refuse a continuous block with states beside the level's plant: it joins the loop on a clock (``% dt``)."""
    if not has_continuous_states(sys):
        return
    plants = [
        other for other, block in subsystems.items() if has_continuous_states(block)
    ]
    if plants:
        raise TypeError(
            f"{type(sys).__name__} {sys_id!r} has continuous states and cannot "
            f"join a SampledDiagramSystem beside its plant {plants[0]!r}: put it on "
            "a clock (block % dt, or discretize(plant, dt)), or compose it with the "
            "plant into one continuous system (actuator >> plant >> sensor)"
        )


def require_clocks(periods):
    """Refuse a block on a clock with no period: a native sampled law takes its period from ``%``."""
    if any(p is None for p in periods):
        raise TypeError(
            "a sampled law in the loop has no period: put it on its clock "
            "(law % dt), e.g. (mpc % 0.05) @ plant"
        )


def block_overlays_of(loop, traj, plant_traj):
    """One :class:`BlockOverlay` per block of ``loop`` beside the plant that draws, its input read from the run; warn of the blocks left out."""
    # Lazy import: the graphics load on first use, not with the core
    from minilink.graphical.animation.drawables import BlockOverlay

    plant = loop.continuous_plant()
    plant_ids = loop.compile().plan.plant_op.params_path

    overlays = []
    left_out = []
    for chain, ids, block in drawing_blocks(loop):
        # The plant draws itself, the blocks inside it included
        if ids[: len(plant_ids)] == plant_ids:
            continue
        path = "/".join(ids)
        if block.n:
            left_out.append(f"{path!r} has states of its own")
            continue

        # The block's input along the run, or the signal the run does not hold
        source_of = (loop, plant, plant_ids, traj, plant_traj)
        u, missing = input_along(source_of, chain, ids, block)
        if missing is not None:
            left_out.append(
                f"{path!r} reads {missing[0]!r} from {missing[1]!r}, which this run "
                f"does not hold (record=({missing[1]!r},))"
            )
            continue

        overlays.append(BlockOverlay(block, traj.t, u))

    if left_out:
        warnings.warn(
            "the animation leaves out the drawing of: " + "; ".join(left_out),
            stacklevel=3,
        )

    return overlays


def input_along(run, chain, ids, block):
    """
    ``(u, missing)``: the block's stacked input along the run as ``(m, N)``.

    ``run`` is ``(loop, plant, plant_ids, traj, plant_traj)``: the loop, its
    plant with its path and the two trajectories. ``missing`` names the first
    port whose signal the run does not hold, ``(port, signal)``, and ``u`` is
    then ``None``.
    """
    loop, plant, plant_ids, traj, plant_traj = run

    rows = []
    for port_id, port in block.inputs.items():
        source = source_of_input(chain, ids, port_id, plant_ids)
        signal = signal_along(loop, plant, plant_ids, traj, plant_traj, source, port)
        if signal is None:
            name = f"{'/'.join(source[0])}:{source[1]}"
            return None, (port_id, name)
        rows.append(signal)

    # u = the block's ports stacked
    u = np.vstack(rows) if rows else np.zeros((0, traj.t.size))

    return u, None


def draws(block) -> bool:
    """Whether a block has a drawing of its own: a skin, or a drawing method it defines; a block on a clock, as its source."""
    source = getattr(block, "source", None)
    if isinstance(source, System):
        return draws(source)
    if getattr(block, "skin", None) is not None:
        return True

    # A law written on its tick forwards the three hooks to the base class
    shells = (System, NativeSampledSystem)
    return any(
        all(getattr(type(block), hook) is not getattr(shell, hook) for shell in shells)
        for hook in ("tf", "get_kinematic_geometry", "get_dynamic_geometry")
    )


def drawing_blocks(diagram, chain=(), ids=()):
    """``(chain, ids, block)`` of every leaf block that draws: ``ids`` its path, ``chain[i]`` the diagram that holds ``ids[i]``."""
    chain = (*chain, diagram)
    for sys_id, block in diagram.subsystems.items():
        inner = diagram_inside(block)
        if inner is not None:
            yield from drawing_blocks(inner, chain, (*ids, sys_id))
        elif draws(block):
            yield chain, (*ids, sys_id), block


def source_of_input(chain, ids, port_id, plant_ids):
    """
    Where the input ``port_id`` of the block ``ids`` comes from, through the boxes' edges.

    ``(ids, port)`` of a leaf block's output; ``((), port)`` for an input on
    the loop's own edge; ``None`` for an open port. The plant at ``plant_ids``
    is one block, whatever it holds.
    """
    source = chain[-1].connections[ids[-1]][port_id]
    if source is None:
        return None
    source_id, source_port = source

    # From the box's edge: the same question one level up, on the box's own input
    if source_id == "input":
        if len(chain) == 1:
            return (), source_port
        return source_of_input(chain[:-1], ids[:-1], source_port, plant_ids)

    # From a block of this level: its output, followed inside while it is a box
    ids = (*ids[:-1], source_id)
    inner = diagram_inside(chain[-1].subsystems[source_id])
    while inner is not None and ids != plant_ids:
        inner_id, source_port = inner.connections["output"][source_port]
        chain = (*chain, inner)
        ids = (*ids, inner_id)
        inner = diagram_inside(inner.subsystems[inner_id])

    return ids, source_port


def signal_along(loop, plant, plant_ids, traj, plant_traj, source, port):
    """The signal ``source`` along ``traj`` as ``(dim, N)``, from what the run holds; ``None`` when it holds none."""
    n_samples = traj.t.size

    # An open port reads its nominal value
    if source is None:
        return np.tile(np.reshape(port.nominal_value, (-1, 1)), (1, n_samples))
    ids, source_port = source

    # An input on the loop's edge
    if not ids:
        return traj.u[loop.get_input_port_slice(source_port)]

    # A recorded signal
    name = f"{'/'.join(ids)}:{source_port}"
    if name in traj.signals:
        return traj.signals[name]

    # An output of the plant: y = h(x, u, t) at each sample
    if ids == plant_ids:
        output = plant.outputs[source_port]
        samples = [
            output.compute(plant_traj.x[:, i], plant_traj.u[:, i], plant_traj.t[i])
            for i in range(n_samples)
        ]
        return np.asarray(samples, dtype=float).reshape(n_samples, -1).T

    return None
