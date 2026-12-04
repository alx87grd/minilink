"""The system page: a static law ``y = h(u, t; p)``, a continuous model ``ẋ = f(x, u, t; p)``, a step model ``x⁺ = step(x, u, k; p)``.

The page is today's (ports, labels, ``params``, ``x0``, ``solver_info``, the drawing hooks);
the round-2 picks change what sits under it:

- ``params`` is a plain attribute: an assignment rebinds, two objects share a part by being
  built on one dict (round 2, parameters (ii) (a));
- the state is always readable as the implicit port ``x``; ``expose_state=True`` warns;
- an output port's default dependencies follow the system's kind: none for a system with a
  state, every input for a stateless block (round 2, ports);
- the verbs are one section of delegations per kind, keywords written out, no mixins
  (round 2, facades (a)). The plotting and animation sections are today's (graphics is
  stage C3's), listed in BORROWED.md.
"""

import warnings

import numpy as np

from minilink.core.backends import array_module
from minilink.core.facades.animation import DynamicAnimation, SystemAnimation
from minilink.core.facades.plotting import (
    DynamicPlotting,
    StepPlotting,
    SystemPlotting,
)
from minilink.core.inspect import inspect_text, repr_line
from minilink.core.signals import InputPort, OutputPort, VectorSignal

# Solver hint of a system that declares no time constant of its own [s]
DEFAULT_SMALLEST_TIME_CONSTANT = 0.001

# Automatic step of a fixed-step run: Δt = AUTO_DT_SCALE τ_min
AUTO_DT_SCALE = 0.1

# The default of an output's dependencies: the system's kind decides
BY_KIND = "by kind"

###############################################################################
# Public API
###############################################################################


class System(SystemPlotting, SystemAnimation):
    """A static law ``y = h(x, u, t; p)``: ports, parameters, and no state of its own."""

    #: The look of the system for the animation (a callable on the system), or none
    skin = None

    #: Whether the block draws random numbers from a seed in its ``params``
    is_random = False

    def __init__(self, state_dim=0, *, input_dim=None, output_dim=None,
                 expose_state=False, y_dependencies=None):
        self.n = int(state_dim)
        if self.n < 0:
            raise ValueError("System dimension n must be nonnegative")
        self.name = type(self).__name__
        self.id = None
        self.state = VectorSignal("x", dim=self.n)
        self.inputs = {}
        self.outputs = {}
        if y_dependencies is None:
            y_dependencies = ("u",) if input_dim is not None else ()
        add_standard_ports(self, input_dim, output_dim, expose_state, y_dependencies)

        # The numbers the equations read when called with params=None, and the run's start
        self.x0 = np.zeros(self.n)
        self.params = {}

        # Hints for the simulator: the fastest time constant, a switching law
        self.solver_info = {
            "smallest_time_constant": DEFAULT_SMALLEST_TIME_CONSTANT,
            "discontinuous_behavior": False,
        }
        self.traj = None

        # Hints for the drawing
        self.camera_target = np.zeros(3, dtype=float)
        self.camera_plot_axes = (0, 1)
        self.camera_scale = None
        self.camera_follow_frame = None
        self.camera_priority = 0.0
        self.scene_grid = True

    # Dimensions and boxes

    @property
    def m(self):
        return sum(port.dim for port in self.inputs.values())

    @property
    def p(self):
        return self.outputs["y"].dim if "y" in self.outputs else 0

    @property
    def u_nominal(self):
        values = [port.nominal_value for port in self.inputs.values()]
        return np.concatenate(values) if values else np.zeros(0)

    @property
    def state_box(self):
        return self.state.box

    @property
    def input_box(self):
        # Lazy import: the sets are a mathematical object beside the page
        from minilink.core.sets import BoxInputSet, BoxSet

        lower = [port.lower for port in self.inputs.values()]
        upper = [port.upper for port in self.inputs.values()]
        if not lower:
            return BoxInputSet(BoxSet(np.zeros(0), np.zeros(0)))
        return BoxInputSet(BoxSet(np.concatenate(lower), np.concatenate(upper)))

    # Equations

    def h(self, x, u, t=0, params=None):
        xp = array_module(x, u)

        # y = 0: a law that writes no output map of its own
        y = xp.zeros(self.p)

        return y

    def compute_state(self, x, u, t=0, params=None):
        return x

    def realize(self, key):
        return self.params

    # Ports

    def add_input_port(self, id, *, dim=None, nominal_value=None, labels=None, units=None,
                       lower=None, upper=None):
        self.inputs[id] = InputPort(id, dim=dim, nominal_value=nominal_value, labels=labels,
                                    units=units, lower=lower, upper=upper)

    def add_output_port(self, id, *, dim=None, function=None, dependencies=BY_KIND,
                        nominal_value=None, labels=None, units=None, lower=None, upper=None):
        if dependencies == BY_KIND:
            dependencies = () if self.n else "all"
        if dependencies != "all":
            unknown = [d for d in dependencies if d not in self.inputs]
            if unknown or isinstance(dependencies, str):
                raise ValueError(f"{self.name}:{id} depends on unknown inputs {unknown or dependencies}")
        self.outputs[id] = OutputPort(id, dim=dim, function=function, dependencies=dependencies,
                                      nominal_value=nominal_value, labels=labels, units=units,
                                      lower=lower, upper=upper)

    def rename_ports(self, **names):
        """Rename ports before the block is placed: ``Saturation(-1, 1).rename_ports(u="u_cmd", y="u")``."""
        def renamed(table):
            out = {}
            for old, port in table.items():
                port.id = names.get(old, old)
                out[port.id] = port
            return out

        self.inputs = renamed(self.inputs)
        self.outputs = renamed(self.outputs)
        for port in self.outputs.values():
            if port.dependencies != "all":
                port.dependencies = tuple(names.get(d, d) for d in port.dependencies)
        return self

    def ports(self, u, *port_ids):
        """The named inputs out of the stacked ``u``: all as a dict, one, or a tuple."""
        values, i = {}, 0
        for port_id, port in self.inputs.items():
            values[port_id] = u[i : i + port.dim]
            i += port.dim
        if not port_ids:
            return values
        if len(port_ids) == 1:
            return values[port_ids[0]]
        return tuple(values[port_id] for port_id in port_ids)

    def get_input_port_slice(self, port_id):
        i = 0
        for current, port in self.inputs.items():
            if current == port_id:
                return slice(i, i + port.dim)
            i += port.dim
        raise KeyError(f"Unknown input port '{port_id}'")

    def get_all_input_labels_and_units(self):
        labels = [label for port in self.inputs.values() for label in port.labels]
        units = [unit for port in self.inputs.values() for unit in port.units]
        return labels, units

    # The drawing hooks: frames, a static look, geometry rebuilt each frame

    def get_kinematic_geometry(self):
        return {} if self.skin is None else self.skin(self)

    def tf(self, x, u, t=0, params=None):
        return {}

    def get_dynamic_geometry(self, x, u, t=0, params=None):
        return {}

    # Composition: the operators are today's, borrowed (BORROWED.md)

    def __add__(self, other):
        # A real cycle: a diagram is a System, and the operators build diagrams
        from minilink.core.operators import add_systems

        return add_systems(self, other)

    def __rshift__(self, other):
        # A real cycle: a diagram is a System, and the operators build diagrams
        from minilink.core.operators import series

        return series(self, other)

    def __matmul__(self, other):
        # A real cycle: a diagram is a System, and the operators build diagrams
        from minilink.core.closed_loop import closed_loop

        return closed_loop(self, other)

    def __mod__(self, dt):
        # A real cycle: the clock holds a System
        from integrated.core.sampled import SampledSystem

        sampled = SampledSystem(self, dt)
        sampled.name = f"{self.name} % {float(dt):g}"
        return sampled

    # Verbs: the simulation and analysis sections

    def compile(self, *, backend="numpy", verbose=False):
        # A real cycle: the compile reads systems
        from integrated.core.compile import compile_system

        return compile_system(self, backend=backend)

    def compute_trajectory(self, tf=10, u=None, *, port=None, t0=0, n_samples=None, dt=None,
                           solver=None, show=False, x0=None, backend="numpy", verbose=False,
                           record="plant"):
        # A real cycle: the simulator compiles the system
        from integrated.simulation.simulator import simulate

        traj = simulate(self, tf, u, port=port, t0=t0, n_samples=n_samples, dt=dt,
                        solver=solver, x0=x0, backend=backend, verbose=verbose, record=record)
        if show:
            from minilink.graphical.signals import plot_time_signals

            plot_time_signals(self, traj)
        self.traj = traj
        return traj

    def compute_cost(self, cost, *, of=None, traj=None):
        """``J = ∫ g dt + h(x(t_N), t_N)`` of a run of this system, or of one block (``of``) as it ran inside."""
        from minilink.core.facades.simulation import scored_trajectory

        scored = scored_trajectory(self, of, traj)
        _, running = cost.integrate(scored)

        # J = ∫ g dt + h(x(t_N), t_N)
        J = float(running[-1]) + float(cost.h(scored.x[:, -1], float(scored.t[-1])))

        return J

    def jacobian(self, of="f", wrt="x", x_bar=None, u_bar=None, t=0.0, params=None, *, method="auto", eps=None):
        from minilink.analysis.derivatives import jacobian

        return jacobian(self, of, wrt, x_bar, u_bar, t, params, method=method, eps=eps)

    # Display

    def __str__(self):
        return inspect_text(self)

    def __repr__(self):
        return repr_line(self)

    def _repr_pretty_(self, p, cycle):
        p.text("..." if cycle else str(self))

    def __getattr__(self, name):
        # Reached only when normal lookup fails: a subclass that skipped super().__init__()
        if "inputs" not in vars(self):
            raise AttributeError(f"{type(self).__name__}.__init__() must call super().__init__(state_dim=...) "
                                 f"before the system is used (missing attribute {name!r})")
        descriptor = getattr(type(self), name, None)
        if isinstance(descriptor, property):
            return descriptor.__get__(self, type(self))
        raise AttributeError(f"{type(self).__name__!r} object has no attribute {name!r}")


class DynamicSystem(DynamicPlotting, DynamicAnimation, System):
    """A continuous model ``ẋ = f(x, u, t; p)``, ``y = h(x, u, t; p)``."""

    def __init__(self, state_dim, *, input_dim=None, output_dim=None, expose_state=False,
                 y_dependencies=()):
        System.__init__(self, state_dim, input_dim=input_dim, output_dim=output_dim,
                        expose_state=expose_state, y_dependencies=y_dependencies)

    def f(self, x, u, t=0, params=None):
        xp = array_module(x, u)

        # ẋ = 0: a model that writes no dynamics holds its state
        dx = xp.zeros(self.n)

        return dx

    def h(self, x, u, t=0, params=None):
        xp = array_module(x, u)

        # y = x when the output carries the whole state, y = 0 otherwise
        if self.p == self.n:
            return x
        y = xp.zeros(self.p)

        return y

    # Verbs: the continuous analysis section

    def linearize(self, x_bar=None, u_bar=None, t=0.0, params=None, *, of=None, wrt=None, method="auto",
                  eps=None):
        from minilink.analysis.linearization import linearize

        return linearize(self, x_bar, u_bar, t, params, of=of, wrt=wrt, method=method, eps=eps)

    def discretize(self, dt, *, solver="rk4", substeps=1):
        from integrated.core.sampled import discretize

        return discretize(self, dt, solver=solver, substeps=substeps)

    def find_equilibrium(self, x_guess=None, u_guess=None, **options):
        from minilink.analysis.equilibria import find_equilibrium

        return find_equilibrium(self, x_guess, u_guess, **options)

    def game(self, *, frame_dt=1 / 30.0, sim_dt=None, renderer="pygame", is_3d=False, input=None, output=None,
             joystick_axes=None, camera_axes=((3, -1.0), (4, -1.0)), plot=False, plot_renderer=None,
             backend=None, tf=None, x0=None, t0=0.0, verbose=False):
        """A live session: the keys or a joystick drive the plant, drawn each frame."""
        from minilink.simulation.realtime import PygameInput, RealtimeSimulator

        if input is None and renderer is not None:
            input = PygameInput(joystick_axes=joystick_axes, camera_axes=camera_axes)
        session = RealtimeSimulator(self, frame_dt=frame_dt, sim_dt=sim_dt, renderer=renderer, is_3d=is_3d,
                                    input=input, output=output, camera_axes=camera_axes, plot=plot,
                                    plot_renderer=plot_renderer, backend=backend, tf=tf, verbose=verbose)
        self.traj = session.run(x0=x0, t0=t0)
        return self.traj

    def transfer_function(self, x_bar=None, u_bar=None, t=0.0, params=None, *, of=None, wrt=None,
                          method="auto", eps=None, minimal=None):
        from minilink.analysis.frequency import transfer_function

        return transfer_function(self, x_bar, u_bar, t, params, of=of, wrt=wrt, method=method,
                                 eps=1e-6 if eps is None else eps, minimal=minimal)


class StepSystem(StepPlotting, System):
    """A step model on a tick ``k``: ``x⁺ = step(x, u, k; p)``, ``y = h(x, u, k; p)``."""

    #: The period of its clock [s]; a bare tick law has none
    sample_period = None

    def __init__(self, state_dim, *, input_dim=None, output_dim=None, expose_state=False,
                 y_dependencies=()):
        System.__init__(self, state_dim, input_dim=input_dim, output_dim=output_dim,
                        expose_state=expose_state, y_dependencies=y_dependencies)

    def step(self, x, u, k=0, params=None):
        # x⁺ = x: a model that writes no step holds its state
        return x

    def h(self, x, u, k=0, params=None):
        xp = array_module(x, u)
        if self.p == self.n:
            return x
        return xp.zeros(self.p)

    # Verbs: the step section

    def compute_rollout(self, n_steps, u=None, *, x0=None, k0=0, backend="numpy"):
        from integrated.simulation.simulator import tick_run

        self.traj = tick_run(self, n_steps, u, x0=x0, k0=k0, backend=backend)
        return self.traj

    def compute_trajectory(self, tf=10.0, u=None, *, x0=None, t0=0.0, dt=None, solver=None,
                           backend="numpy", record="plant", show=False, verbose=False):
        from integrated.simulation.simulator import clocked_run

        self.traj = clocked_run(self, tf, u, x0=x0, t0=t0, dt=dt, solver=solver,
                                backend=backend, record=record)
        if show:
            from minilink.graphical.signals import plot_time_signals

            plot_time_signals(self, self.traj)
        return self.traj

    def linearize(self, x_bar=None, u_bar=None, t=0.0, params=None, *, of=None, wrt=None, method="auto",
                  eps=None):
        from minilink.analysis.linearization import linearize

        return linearize(self, x_bar, u_bar, t, params, of=of, wrt=wrt, method=method, eps=eps)


def automatic_step_of(solver_info):
    """``Δt = 0.1 τ_min``, the largest step under it that divides a hold period ``T_s``."""
    tau = solver_info.get("smallest_time_constant", DEFAULT_SMALLEST_TIME_CONSTANT)
    period = solver_info.get("sample_period")
    if not np.isfinite(tau):
        tau = DEFAULT_SMALLEST_TIME_CONSTANT

    # Δt = 0.1 τ_min
    dt = tau * AUTO_DT_SCALE

    # Δt = T_s / ⌈T_s / Δt⌉
    if period is not None:
        n = max(1, int(np.ceil(period / dt - 1e-9)))
        dt = period / n

    return dt


def fastest_time_constant(eigenvalues):
    """``τ = 1 / max |λᵢ|``; ``∞`` for an all-zero spectrum."""
    rate = float(np.max(np.abs(np.asarray(eigenvalues)), initial=0.0))
    if rate == 0.0:
        return np.inf

    # τ = 1 / max |λᵢ|
    tau = 1.0 / rate

    return tau


###############################################################################
# Internal machinery
###############################################################################


def add_standard_ports(system, input_dim, output_dim, expose_state, y_dependencies):
    """The ports a constructor asks for: ``u``, and ``y = h(x, u, t)``; the state is the implicit port ``x``."""
    if input_dim is not None:
        system.add_input_port("u", dim=input_dim)
    if output_dim is not None:
        system.add_output_port("y", dim=output_dim, function=system.h, dependencies=y_dependencies)
    if expose_state:
        warnings.warn(
            "expose_state=True is not needed: the state is always readable as the port 'x'",
            DeprecationWarning,
            stacklevel=4,
        )
        # A page that labels the old port writes the state's labels: outputs["x"] reads the state
        system.outputs = StatePortView(system.state, system.outputs)


class StatePortView(dict):
    """The output ports; ``["x"]`` the state's signal, for a page written for ``expose_state=True`` (not a port: not listed, not wired)."""

    def __init__(self, state, ports):
        super().__init__(ports)
        self.state = state

    def __missing__(self, key):
        if key == "x":
            return self.state
        raise KeyError(key)
