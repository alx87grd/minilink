"""The System contract: the base class every block, plant and controller extends."""

import copy
from typing import TYPE_CHECKING

import numpy as np

from minilink.core.backends import array_module
from minilink.core.facades.analysis import DynamicAnalysis, SystemAnalysis
from minilink.core.facades.animation import DynamicAnimation, SystemAnimation
from minilink.core.facades.plotting import DynamicPlotting, SystemPlotting
from minilink.core.facades.simulation import DynamicSimulation, SystemSimulation
from minilink.core.inspect import inspect_text, repr_line
from minilink.core.params import own_params
from minilink.core.signals import InputPort, OutputPort, VectorSignal

if TYPE_CHECKING:
    from minilink.core.diagram import DiagramSystem

# Automatic step of a fixed-step simulation, smooth or discontinuous loop alike:
# dt = AUTO_DT_SCALE × solver_info["smallest_time_constant"] (automatic_step_of)
AUTO_DT_SCALE = 0.1

# Automatic step of a system that states no time constant, τ_min = ∞ (seconds)
DEFAULT_STEP = 0.001


###############################################################################
# Public API
###############################################################################


class System(SystemSimulation, SystemAnalysis, SystemPlotting, SystemAnimation):
    """Static input-output shell: ports, parameters, metadata, and facades.

    ``y = h(x, u, t; p)`` (via port ``compute`` / :meth:`h`).

    A static block is its output maps on its ports. Default ``n = 0`` (no
    states). State dimension :attr:`n` is the number of state slots this block
    contributes when stacked in a diagram (zero for static blocks). Continuous
    evolution ``dx = f(x, u, t; p)`` is defined on :class:`DynamicSystem` only,
    and a discrete step ``x_{k+1} = step(x, u, k; p)`` on :class:`StepSystem`.

    A :class:`System` serves several roles at once:

    - **IO contract**: output ports (and optional :meth:`h`) as functions of
      ``(x, u, t, params)``.
    - **Structural model description**: dimensions, ports, state metadata,
      labels, units, bounds, and nominal values.
    - **Model defaults and metadata**: default parameters (:attr:`params`),
      default initial condition (:attr:`x0`), and solver hints
      (:attr:`solver_info`).
    - **Visualization contract**: forward-kinematic geometry for rendering
      and animation.
    - **User shortcuts** (:mod:`minilink.core.facades`), by what they do:
      simulation (:meth:`compile`, :meth:`compute_trajectory`), analysis,
      plotting and animation (:meth:`render`, :meth:`animate`); a
      :class:`DynamicSystem` adds the continuous analysis and :meth:`game`.
    - **Inspect**: :meth:`__str__` is a short summary (name, class, ``n``,
      ports with dimensions; a diagram adds its keys). A notebook last
      expression still draws the Graphviz block.
    - **Names**: :attr:`name` is the display name, the class name unless the
      block sets its own; :attr:`id` is the key the block takes in a diagram
      built by ``+``, ``>>`` or a loop (``None``: its name; in
      ``@`` the role names ``plant``, ``controller`` and ``observer`` win).

    Overridden :meth:`h` and port ``compute`` functions are functions of
    ``(x, u, t, params)`` alone: no memory between calls, no cached side
    effects. This is the first invariant of CONSTITUTION.md, and it is what
    lets diagrams nest, solvers step, and JAX trace. Python cannot check it,
    so the burden sits with whoever writes the equation.
    """

    #: Opt-in swappable look: a callable ``(plant) -> dict[str, list[prim]]`` or
    #: ``None``. ``get_kinematic_geometry`` delegates to ``skin``; ``None`` means
    #: no skin (empty geometry). Set per instance/class to swap a look without
    #: touching ``f``/``tf`` (``skin`` is to ``get_kinematic_geometry`` as
    #: ``params`` is to ``f``).
    skin = None

    #: The block's numbers: one dict, kept by identity when a new one is assigned
    params = own_params(
        "The block's numbers: a dict of floats and arrays (``{}`` for none), read when a call passes ``params=None``."
    )

    #: Whether the block draws random numbers from a seed in its ``params``.
    is_random = False

    def __init__(
        self,
        state_dim=0,
        *,
        input_dim=None,
        output_dim=None,
        expose_state=False,
        y_dependencies=None,
    ):
        """
        Initialize the system with ``state_dim`` states (default 0), :attr:`n`.

        Static blocks use ``state_dim = 0``. The keyword shortcuts create the
        standard ports, as :class:`DynamicSystem` and ``StepSystem`` do: the
        input ``u`` (``input_dim``), the output ``y = h(x, u, t)``
        (``output_dim``) and the state output ``x`` (``expose_state``). A
        static map feeds its input through by definition, so ``y_dependencies``
        defaults to ``("u",)`` when an input is given (``()`` otherwise). Add
        other ports with :meth:`add_input_port` and :meth:`add_output_port`;
        the input and output dimensions :attr:`m` and :attr:`p` are totals over
        the ports.
        """
        # Structural model description: the state dimension n
        self.n = int(state_dim)
        require_nonnegative_dimension(self.n)

        # The display name, the class name unless a subclass sets its own, and
        # the optional diagram key override (see the composition shortcuts)
        self.name = type(self).__name__
        self.id = None

        # State metadata
        self.state = VectorSignal("x", dim=self.n)

        # Ports, each when asked: the input u, the output y = h(x, u), the state x; a
        # static map's output reads its input, y = h(u, t)
        self.inputs = {}
        self.outputs = {}
        if y_dependencies is None:
            y_dependencies = ("u",) if input_dim is not None else ()
        add_standard_ports(self, input_dim, output_dim, expose_state, y_dependencies)

        # Model defaults: the initial condition of a simulation (the operating
        # point the analysis tools read is the nominal state,
        # ``self.state.nominal_value``), and the parameter set, which an explicit
        # ``params=...`` passed to ``f`` / ``h`` overrides
        self.x0 = np.zeros(self.n)
        self.params = {}

        # Solver hints: plain numbers, each written once by the block that knows it,
        # as built (an edit of params does not move them)
        self.solver_info = {
            "smallest_time_constant": np.inf,
            "discontinuous_behavior": False,
        }

        # Memory: the last trajectory ``compute_trajectory`` produced
        self.traj = None

        # Graphics: camera hints, resolved by the Animator. ``camera_scale=None``
        # (default) fits the view to the drawn geometry; a half-width in metres
        # frames the scene yourself. ``camera_follow_frame`` is a ``tf`` key to
        # track (``None`` for a fixed view); ``camera_priority`` tie-breaks between
        # drawables.
        self.camera_target = np.zeros(3, dtype=float)
        self.camera_plot_axes = (0, 1)
        self.camera_scale = None
        self.camera_follow_frame = None
        self.camera_priority = 0.0

        # Graphics: the backdrop hint read by the meshcat viewer, whether its
        # ground grid and axes are drawn (``False`` for an underwater scene)
        self.scene_grid = True

    # Structural model: the dimensions the ports define

    @property
    def m(self):
        """Total input dimension: the sum of all input-port dimensions."""
        return sum(port.dim for port in self.inputs.values())

    @property
    def p(self):
        """Primary output dimension: the dimension of the ``"y"`` port, or 0."""
        return self.outputs["y"].dim if "y" in self.outputs else 0

    @property
    def state_box(self):
        """The state's bounds as a set, ``lower <= x <= upper``: ``X=sys.state_box``."""
        return self.state.box

    @property
    def input_box(self):
        """The input ports' bounds as an input set, stacked in port order: ``U=sys.input_box``."""
        # Lazy import: the sets import the backends, which load after the system
        from minilink.core.sets import BoxInputSet, BoxSet

        boxes = [port.box for port in self.inputs.values()]
        lower = np.concatenate([box.lower for box in boxes]) if boxes else np.zeros(0)
        upper = np.concatenate([box.upper for box in boxes]) if boxes else np.zeros(0)

        return BoxInputSet(BoxSet(lower, upper))

    # Core output contract (static IO)

    def h(self, x, u, t=0, params=None):
        """
        Output ``y = h(x, u, t; p)``.

        Same purity contract as port ``compute`` (convention only; not enforced).

        Parameters
        ----------
        x : array of shape (n,)
        u : array of shape (m,)
        t : float
        params : dict, optional

        Returns
        -------
        y : array of shape (p,)
        """
        xp = array_module(x, u)

        p = self.p

        # y = 0 ∈ ℝᵖ: the static shell writes no output map of its own
        y = xp.zeros(p)

        return y

    def compute_state(self, x, u, t=0, params=None):
        """Output helper returning the state vector directly (``y = x``)."""
        return x

    def realize(self, key):
        """
        The params of one realization of the block's randomness under ``key``.

        A block with no randomness returns its ``params`` unchanged. A random
        block returns a copy with a fresh seed derived from ``key``, or with
        ``seed=None``, the mean, when ``key`` is ``None``. A diagram realizes
        every subsystem, each under its own stream named by its id, so the
        result nests like :attr:`params` and can be assigned to it.
        """
        return self.params

    # Ports

    def add_input_port(
        self,
        id,
        *,
        dim=None,
        nominal_value=None,
        labels=None,
        units=None,
        lower=None,
        upper=None,
    ):
        """
        Add a new input port to the system.

        Parameters
        ----------
        id : str
            The programmatic identifier for the port.
        dim : int, optional
            Dimension of the input port. If omitted, inferred from supplied
            metadata or defaults to 1.
        nominal_value : np.ndarray, optional
            The nominal value of the signal, used as the constant fallback
            when the port is unconnected.
        """
        self.inputs[id] = InputPort(
            id,
            dim=dim,
            nominal_value=nominal_value,
            labels=labels,
            units=units,
            lower=lower,
            upper=upper,
        )

    def add_output_port(
        self,
        id,
        *,
        dim=None,
        function=None,
        dependencies=(),
        nominal_value=None,
        labels=None,
        units=None,
        lower=None,
        upper=None,
    ):
        """
        Add a new output port to the system.

        Parameters
        ----------
        id : str
            The programmatic identifier for the port.
        dim : int, optional
            Dimension of the output port. If omitted, inferred from supplied
            metadata or defaults to 1.
        function : callable, optional
            The function ``(x, u, t, params) -> value`` computing the port's
            signal.
        dependencies : sequence of str, or "all", optional
            The input-port ids this output directly feeds through from
            (default: no direct feedthrough).
        """
        self.check_output_dependencies(id, dependencies)

        self.outputs[id] = OutputPort(
            id,
            dim=dim,
            function=function,
            dependencies=dependencies,
            nominal_value=nominal_value,
            labels=labels,
            units=units,
            lower=lower,
            upper=upper,
        )

    def rename_ports(self, **names):
        """
        Rename ports at creation: ``Saturation(-1, 1).rename_ports(u="u_cmd", y="u")``.

        A port name is the block's outside: wiring, ``autowire``, plot signals,
        drawings. The equations read the stacked ``u`` by position, so a rename
        changes nothing inside. The renames of one call apply at once (a chain
        such as ``u="u_cmd", y="u"`` is one step), the port order is kept, and
        the output dependency lists follow. Refused: a name that is not a port,
        a new name that is a port not renamed in the same call, two equal new
        names, and a diagram, whose edge is named with ``expose``. Rename a
        block before placing it in a diagram, whose wiring refers to the names.

        Returns the block, for chaining.
        """
        require_port_renames(self, names)

        # Each port renamed as a copy: a view sharing the source's ports keeps them
        def renamed(table):
            renamed_table = {}
            for old, port in table.items():
                port = copy.copy(port)
                port.id = names.get(old, old)
                renamed_table[port.id] = port
            return renamed_table

        # The port tables under their new names, in the same order
        self.inputs = renamed(self.inputs)
        self.outputs = renamed(self.outputs)

        # The output dependency lists follow the renames
        for port in self.outputs.values():
            if port.dependencies != "all":
                port.dependencies = tuple(names.get(d, d) for d in port.dependencies)

        return self

    def param_ports(self, bindings):
        """
        Return this block reading some of its numbers from input ports: ``PI(...).param_ports({"u_max": "u_max"})``.

        ``bindings`` maps a leaf of ``params`` (a dotted path) to the name of a
        new input port, sized as the leaf: the block's equations are evaluated
        on its tree with those leaves read from the ports, ``f(x, u, t; p[w])``.
        A port left unwired reads the leaf's own value. The block itself is not
        modified: the result is a view that shares its state and its ``params``.
        Put a block on its clock after binding (``block.param_ports({...}) % dt``).
        See :class:`~minilink.core.param_ports.ParamPorts`.
        """
        # A real cycle: the view imports System from this module
        from minilink.core.param_ports import param_ports_of

        view = param_ports_of(self, bindings)

        return view

    @property
    def u_nominal(self):
        """
        The input ports' nominal values, concatenated in port order (read-only).

        This is what an unconnected port reads: the input of a standalone
        system and of the evaluator's IVP tier. It is not an operating point
        (``u_bar``, which a linearization carries in its ``params``).
        """
        u = np.zeros(self.m)

        # Each port's slice of u holds its constant default value, what an
        # unconnected port contributes
        i = 0
        for port in self.inputs.values():
            u[i : i + port.dim] = port.nominal_value
            i += port.dim

        return u

    def ports(self, u, *port_ids):
        """
        Extract named port signals from the concatenated input vector ``u``.

        * No port ids: return a dict mapping every input-port id to its value.
        * One port id: return that port's value.
        * Several port ids: return a tuple in the requested order.
        """
        # Each port's slice of u, in port order
        input_signals = {}
        i = 0
        for port_id, port in self.inputs.items():
            input_signals[port_id] = u[i : i + port.dim]
            i += port.dim

        # Every port, the one asked for, or several in the requested order
        if not port_ids:
            return input_signals
        if len(port_ids) == 1:
            return input_signals[port_ids[0]]

        return tuple(input_signals[port_id] for port_id in port_ids)

    def get_input_port_slice(self, port_id):
        """Return the slice of one input port inside the flat input vector ``u``."""
        i = 0
        for current_port_id, port in self.inputs.items():
            port_slice = slice(i, i + port.dim)
            if current_port_id == port_id:
                return port_slice
            i += port.dim

        raise KeyError(f"Unknown input port '{port_id}'")

    def get_all_input_labels_and_units(self):
        """Flattened component labels and units across all input ports."""
        input_labels = []
        input_units = []

        for port in self.inputs.values():
            input_labels.extend(port.labels)
            input_units.extend(port.units)

        return input_labels, input_units

    # Visualization and kinematic contract (frame-keyed)
    #
    # The three drawable hooks return **frame-keyed dicts**: ``tf`` gives world
    # poses per named frame (forward kinematics), ``get_kinematic_geometry``
    # gives the static skin (cached once), and ``get_dynamic_geometry`` gives
    # per-frame geometry rebuilt each frame (force/torque arrows). The base
    # ``get_kinematic_geometry`` delegates to the opt-in ``skin`` attribute, so a
    # plant gets a look by setting ``skin`` without overriding the method.

    def get_kinematic_geometry(self):
        """Static skin as ``dict[str, list[primitive]]`` (delegates to ``skin``)."""
        return {} if self.skin is None else self.skin(self)

    def tf(self, x, u, t=0, params=None):
        """World transforms as ``dict[str, 4x4]`` (the forward-kinematics hook).

        Return only named articulation frames (``body``, ``link0``, …). Do not
        emit ``"world": I`` — the animator injects an implicit identity root
        for geometry keyed to ``"world"``.
        """
        return {}

    def get_dynamic_geometry(self, x, u, t=0, params=None):
        """Per-frame geometry as ``dict[str, list[primitive]]`` (rebuilt each frame)."""
        return {}

    # Composition operators

    def __add__(self, other: object) -> "DiagramSystem":
        """Return a new diagram containing ``self`` and ``other`` side by side.

        Neither operand is modified: a diagram operand is laid out flat in the
        result, which shares its blocks and carries the left operand's name,
        ``x0`` and camera settings. See
        :func:`~minilink.core.operators.add_systems`.
        """
        # A real cycle: the operators import System from this module
        from minilink.core.operators import add_systems

        return add_systems(self, other)

    def __rshift__(self, other: object) -> "DiagramSystem":
        """Return a new diagram with ``self`` connected in series to ``other``.

        Neither operand is modified: a diagram operand is laid out flat in the
        result, which shares its blocks, carries the left operand's ``x0`` and
        camera settings, and is named after every operand. Python binds ``@``
        before ``>>``: ``filt >> ctl @ plant`` is ``filt >> (ctl @ plant)``, the
        filter feeding the closed loop's reference; a filter on the measurement
        takes the parentheses, ``(filt >> ctl) @ plant``. See
        :func:`~minilink.core.operators.series`.
        """
        # A real cycle: the operators import System from this module
        from minilink.core.operators import series

        return series(self, other)

    def __matmul__(self, other: object) -> "DiagramSystem":
        """Return a closed-loop diagram ``self @ other``.

        ``controller @ plant`` wires the standard feedback ports; an
        error-driven left operand (a compensator, a transfer function, a
        series diagram ``C >> G``) gets an Error block ``e = r - y``
        inserted. A number on the right is refused: ``feedback(L)`` and
        ``feedback(L, K)`` close an open loop on itself. Neither operand is
        modified: the loop is a new diagram. See
        :func:`~minilink.core.closed_loop.closed_loop` and
        :func:`~minilink.core.closed_loop.feedback`.
        """
        # A real cycle: the closed loop imports System from this module
        from minilink.core.closed_loop import closed_loop

        return closed_loop(self, other)

    def __mod__(self, dt: float):
        """Return this block on the computer at period ``dt``: one meaning, the block's kind decides the rest.

        A continuous law becomes its Euler difference equation,
        ``z_{k+1} = z_k + dt·f(z_k, e_k, t_k)``, receiving seconds
        ``t_k = t0 + k·dt``; a static block is sampled and held, receiving
        seconds; a tick law (a :class:`~minilink.core.discrete.step_system.StepSystem`)
        gets its clock and receives ``k``, its own count of firings. It is never
        integrated inside the period: the continuous plant a loop closes on is
        (``(block % dt) @ plant``). See
        :class:`~minilink.core.discrete.sampled_system.DigitalSystem`.
        """
        # A real cycle: the sampled system imports System from this module
        from minilink.core.discrete.sampled_system import DigitalSystem

        sampled = DigitalSystem(self, dt)

        return sampled

    # Display

    def __str__(self):
        return inspect_text(self)

    def __repr__(self):
        return repr_line(self)

    def _repr_pretty_(self, p, cycle):
        p.text("..." if cycle else str(self))

    # Contract guard

    def __getattr__(self, name):
        # Reached only when normal lookup fails; on a System the usual cause is a
        # subclass whose __init__ never called super().__init__(...)
        require_initialized(self, name)

        # A property whose getter raised AttributeError, which Python discarded:
        # run it again so the real missing name reaches the user
        descriptor = getattr(type(self), name, None)
        if isinstance(descriptor, property):
            return descriptor.__get__(self, type(self))

        raise AttributeError(
            f"{type(self).__name__!r} object has no attribute {name!r}"
        )

    ###########################################################################
    # Internal machinery
    ###########################################################################

    def check_output_dependencies(self, output_id, dependencies):
        """Check the declared dependencies of an output port."""
        if dependencies == "all":
            return
        if dependencies in ("", None):
            raise ValueError(
                f"dependencies for output port '{output_id}' must be (), "
                "a sequence of input-port ids, or 'all'"
            )
        if isinstance(dependencies, str):
            raise ValueError(
                f"dependencies for output port '{output_id}' must be a sequence "
                "of input-port ids or 'all', not a bare string"
            )

        unknown = [
            port_id for port_id in tuple(dependencies) if port_id not in self.inputs
        ]
        if unknown:
            names = ", ".join(repr(port_id) for port_id in unknown)
            raise ValueError(
                f"Unknown input dependencies for output port '{output_id}': {names}"
            )


# Specialized system types


class DynamicSystem(
    DynamicSimulation, DynamicAnalysis, DynamicPlotting, DynamicAnimation, System
):
    """
    A system with continuous evolution ``dx = f(x, u, t; p)``.

        dx = f(x, u, t; p)
        y  = h(x, u, t; p)

    Leaf plants use ``n > 0``; :class:`~minilink.core.diagram.DiagramSystem`
    subclasses this type with ``n = 0`` when the stacked subsystem states sum
    to zero (signal-flow diagrams still simulate via :class:`~minilink.simulation.simulator.Simulator`).

    The constructor can create the standard ports in one line: an input ``u``,
    a primary output ``y`` wired to :meth:`~System.h`, and optionally an
    auxiliary state output ``x``.
    """

    def __init__(
        self,
        state_dim,
        *,
        input_dim=None,
        output_dim=None,
        expose_state=False,
        y_dependencies=(),
    ):
        """
        Initialize a DynamicSystem.

        Parameters
        ----------
        state_dim : int
            Number of continuous states, :attr:`n`.
        input_dim : int, optional
            If provided, create a standard input port named ``u``.
        output_dim : int, optional
            If provided, create a standard primary output port named ``y``
            (``y = x`` by default when ``output_dim == n``; override :meth:`h`).
        expose_state : bool, optional
            If True, create an auxiliary state output port named ``x``.
        y_dependencies : tuple or "all", optional
            Direct-feedthrough dependencies for the standard ``y`` output.
        """
        # Ports, each when asked: the input u, the output y = h(x, u), the state x
        System.__init__(
            self,
            state_dim,
            input_dim=input_dim,
            output_dim=output_dim,
            expose_state=expose_state,
            y_dependencies=y_dependencies,
        )

    def f(self, x, u, t=0, params=None):
        """
        State derivative ``dx = f(x, u, t; p)``.

        Subclasses should treat this as a function of ``(x, u, t, params)``
        only; the library does not verify purity.

        Parameters
        ----------
        x : array of shape (n,)
        u : array of shape (m,)
        t : float
        params : dict, optional
            ``None`` means "use ``self.params``".

        Returns
        -------
        dx : array of shape (n,)
        """
        n = self.n

        # ẋ = 0: a plant that writes no dynamics holds its state
        dx = np.zeros(n)

        return dx

    def h(self, x, u, t=0, params=None):
        """
        Output ``y = h(x, u, t; p)``.

        Default: the full state, ``y = x``, when the ``y`` port has the state
        dimension (``p == n``); zeros otherwise. Override for any other
        measurement.

        Parameters
        ----------
        x : array of shape (n,)
        u : array of shape (m,)
        t : float
        params : dict, optional

        Returns
        -------
        y : array of shape (p,)
        """
        xp = array_module(x, u)

        p = self.p
        n = self.n

        # y = x when the output carries the full state (p = n), y = 0 otherwise
        if p == n:
            return x

        y = xp.zeros(p)

        return y


def automatic_step_of(solver_info) -> float:
    """
    The step of a fixed-step simulation that names none: ``Δt = AUTO_DT_SCALE · τ_min``, rounded down to divide the hold period.

    ``τ_min`` is the hints' smallest time constant, the blocks' physics. A
    system that states none, ``τ_min = ∞``, takes :data:`DEFAULT_STEP`. A
    block holding a signal over
    ``T_s`` places the grid's points: ``Δt = T_s / ⌈T_s / Δt⌉``. The continuous
    simulator, a sampled loop's plant and a planner's evidence share this rule.
    """
    tau = solver_info.get("smallest_time_constant", np.inf)
    period = solver_info.get("sample_period")

    # Δt = 0.1 τ_min, or the default step when no time constant is stated
    dt = tau * AUTO_DT_SCALE if np.isfinite(tau) else DEFAULT_STEP

    # Δt = T_s / n, n = ⌈T_s / Δt⌉: the largest step under it that divides the period
    # (a multiple landing on its round despite the division, as a loop's substeps)
    if period is not None:
        dt = period / steps_per_period(period, dt)

    return dt


def steps_per_period(period, dt) -> int:
    """``n = ⌈T / Δt⌉``: the steps of at most ``dt`` that make up ``period`` (a multiple's round)."""
    dt = float(dt)
    if dt <= 0.0:
        raise ValueError(f"dt must be positive, got {dt}")

    # n = ⌈T / Δt⌉, a multiple of Δt landing on its round despite the division
    n = int(np.ceil(float(period) / dt - 1e-9))

    return max(1, n)


def fastest_time_constant(eigenvalues) -> float:
    """``τ = 1 / max |λᵢ|``: a linear block's fastest mode; ``∞`` for an all-zero spectrum (an integrator)."""
    rate = float(np.max(np.abs(np.asarray(eigenvalues)), initial=0.0))
    if rate == 0.0:
        return np.inf

    # τ = 1 / max |λᵢ|
    tau = 1.0 / rate

    return tau


###############################################################################
# Internal machinery
###############################################################################


def require_nonnegative_dimension(n):
    """Refuse a negative state dimension."""
    if n < 0:
        raise ValueError("System dimension n must be nonnegative")


def require_port_renames(system, names):
    """Refuse a rename of a diagram's ports, of an unknown port, to two equal names, or onto a kept port."""
    if hasattr(system, "subsystems"):
        raise ValueError(
            f"rename_ports renames the ports of a block; {system.name!r} is a "
            "diagram, whose edge is named with expose(...)"
        )

    ports = {**system.inputs, **system.outputs}
    unknown = [old for old in names if old not in ports]
    if unknown:
        raise ValueError(
            f"{system.name!r} has no port {', '.join(map(repr, unknown))}; "
            f"its ports are {', '.join(ports)}"
        )

    new_names = list(names.values())
    if len(set(new_names)) != len(new_names):
        raise ValueError(f"two ports cannot take the same name: {new_names}")

    untouched = set(ports) - set(names)
    taken = [new for new in new_names if new in untouched]
    if taken:
        raise ValueError(
            f"{', '.join(map(repr, taken))} is already a port of {system.name!r}; "
            "rename that port in the same call, or pick another name"
        )


def require_initialized(system, name):
    """Refuse an attribute lookup on a system whose ``__init__`` skipped ``System.__init__``."""
    if "inputs" not in vars(system):
        raise AttributeError(
            f"{type(system).__name__}.__init__() must call "
            f"super().__init__(state_dim=...) before the system is used "
            f"(missing attribute {name!r})"
        )


def add_standard_ports(system, input_dim, output_dim, expose_state, y_dependencies):
    """Add the standard ports a constructor asks for: the input ``u``, the output ``y`` wired to ``h``, the state output ``x``."""
    if input_dim is not None:
        system.add_input_port("u", dim=input_dim)
    if output_dim is not None:
        system.add_output_port(
            "y", dim=output_dim, function=system.h, dependencies=y_dependencies
        )
    if expose_state:
        system.add_output_port("x", dim=system.n, function=system.compute_state)


if __name__ == "__main__":
    # Hello world: a double integrator dx = [x[1], u[0]]
    class DoubleIntegrator(DynamicSystem):
        def __init__(self):
            super().__init__(state_dim=2, input_dim=1, output_dim=2)

        def f(self, x, u, t=0, params=None):
            xp = array_module(x)

            position, velocity = x
            force = u[0]

            # ẋ = [v, F]
            dx = xp.array([velocity, force])

            return dx

    sys = DoubleIntegrator()
    print(sys.f(x=np.array([0.0, 1.0]), u=np.array([2.0])))
