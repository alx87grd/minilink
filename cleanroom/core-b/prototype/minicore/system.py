"""The model page: a system, its ports, its state, its parameters, ``f`` and ``h``."""

import numpy as np


def array_module(*values):
    """NumPy, or ``jax.numpy`` when any value is a JAX array or tracer."""
    for value in values:
        if type(value).__module__.startswith("jax"):
            import jax.numpy as jnp

            return jnp
    return np


###############################################################################
# Public API
###############################################################################


class Port:
    """A named vector: its dimension, labels, units, nominal value and bounds.

    The same class describes an input, an output (with ``function`` and
    ``dependencies``) and the state.
    """

    def __init__(
        self,
        dim=1,
        nominal_value=None,
        lower=None,
        upper=None,
        labels=None,
        units=None,
        function=None,
        dependencies="all",
    ):
        self.dim = int(dim)
        self.nominal_value = np.zeros(self.dim) if nominal_value is None else nominal_value
        self.lower = -np.inf * np.ones(self.dim) if lower is None else lower
        self.upper = np.inf * np.ones(self.dim) if upper is None else upper
        self.labels = list(labels) if labels else [f"{i + 1}" for i in range(self.dim)]
        self.units = list(units) if units else [""] * self.dim
        self.function = function
        self.dependencies = dependencies

    @property
    def nominal_value(self):
        return self.own_nominal_value

    @nominal_value.setter
    def nominal_value(self, value):
        self.own_nominal_value = np.array(value, dtype=float).reshape(self.dim)

    @property
    def lower(self):
        return self.own_lower

    @lower.setter
    def lower(self, value):
        self.own_lower = np.array(value, dtype=float).reshape(self.dim)

    @property
    def upper(self):
        return self.own_upper

    @upper.setter
    def upper(self, value):
        self.own_upper = np.array(value, dtype=float).reshape(self.dim)

    @property
    def box(self):
        # Lazy import: the sets are a mathematical object outside the page
        from minilink.core.sets import BoxSet

        return BoxSet(self.lower, self.upper)


class System:
    """A static system, ``y = h(u, t; p)``: ports, parameters, and no state.

    A dynamic system adds a state and ``f``; a diagram is a system of systems.
    """

    #: The look of the system for the animation (a callable on the system), or none
    skin = None

    def __init__(self):
        self.name = type(self).__name__
        self.id = None

        # Parameters: the numbers the equations read when called with params=None
        self.params = {}

        # Ports and state: the stacked order of u and y is the order they are added
        self.inputs = {}
        self.outputs = {}
        self.state = Port(0)

        # The last trajectory a run of this system returned
        self.traj = None

    # Dimensions and nominal values

    @property
    def n(self):
        return self.state.dim

    @property
    def m(self):
        return sum(port.dim for port in self.inputs.values())

    @property
    def p(self):
        return self.outputs["y"].dim if "y" in self.outputs else 0

    @property
    def x0(self):
        return self.state.nominal_value

    @x0.setter
    def x0(self, value):
        self.state.nominal_value = value

    @property
    def u_nominal(self):
        values = [port.nominal_value for port in self.inputs.values()]
        return np.concatenate(values) if values else np.zeros(0)

    @property
    def input_box(self):
        # Lazy import: the sets are a mathematical object outside the page
        from minilink.core.sets import BoxInputSet, BoxSet

        lower = [port.lower for port in self.inputs.values()]
        upper = [port.upper for port in self.inputs.values()]
        return BoxInputSet(BoxSet(np.concatenate(lower), np.concatenate(upper)))

    # Ports

    def add_input_port(self, id, dim=1, nominal_value=None, lower=None, upper=None, labels=None, units=None):
        self.inputs[id] = Port(dim, nominal_value, lower, upper, labels, units)

    def add_output_port(self, id, dim=1, function=None, dependencies="all", labels=None, units=None):
        self.outputs[id] = Port(dim, labels=labels, units=units, function=function, dependencies=dependencies)

    def ports(self, u, *names):
        """The named inputs' values out of the stacked input ``u``."""
        values = {}
        i = 0
        for name, port in self.inputs.items():
            values[name] = u[i : i + port.dim]
            i += port.dim

        if len(names) == 1:
            return values[names[0]]
        return tuple(values[name] for name in names)

    # Equations

    def h(self, x, u, t=0.0, params=None):
        xp = array_module(x, u)

        y = xp.zeros(self.p)

        return y

    def tf(self, x, u, t=0.0, params=None):
        return {}

    # Composition: series, feedback, side by side, and the clock

    def __rshift__(self, other):
        # A real cycle: the diagram imports System from this module
        from .diagram import series

        return series(self, other)

    def __matmul__(self, other):
        from .diagram import feedback_loop

        return feedback_loop(self, other)

    def __add__(self, other):
        from .diagram import side_by_side

        return side_by_side(self, other)

    def __mod__(self, dt):
        from .step import discretize

        return discretize(self, dt, solver="euler")

    # Facades: one delegation each, to the tools

    def compile(self, backend="numpy"):
        from .compile import compile_system

        return compile_system(self, backend)

    def compute_trajectory(self, tf=10.0, **options):
        from .simulate import simulate

        self.traj = simulate(self, tf, **options)
        return self.traj

    def jacobian(self, of="f", wrt="x", x_bar=None, u_bar=None, t=0.0, method="auto"):
        from .compile import jacobian

        return jacobian(self.compile(), of, wrt, x_bar, u_bar, t, method)

    def linearize(self, x_bar=None, u_bar=None, method="auto"):
        from .linear import linearize

        return linearize(self, x_bar, u_bar, method)


class DynamicSystem(System):
    """A dynamic system, ``dx/dt = f(x, u, t; p)``, ``y = h(x, u, t; p)``."""

    def __init__(self, state_dim, input_dim=0, output_dim=0):
        super().__init__()

        # The state, and the standard ports when asked: u in, y = h(x, u, t) out
        self.state = Port(state_dim)
        if input_dim:
            self.add_input_port("u", dim=input_dim)
        if output_dim:
            self.add_output_port("y", dim=output_dim, function=self.h, dependencies=())

    def f(self, x, u, t=0.0, params=None):
        xp = array_module(x, u)

        # dx = 0: a system that writes no dynamics holds its state
        dx = xp.zeros(self.n)

        return dx

    def h(self, x, u, t=0.0, params=None):
        xp = array_module(x, u)

        # y = x when the output carries the whole state
        if self.p == self.n:
            return x
        y = xp.zeros(self.p)

        return y


class StepSystem(System):
    """A discrete-time system on a tick ``k``: ``x[k+1] = step(x[k], u[k], k; p)``."""

    #: The period of its clock in seconds; a bare tick law has none
    sample_period = None

    def __init__(self, state_dim, input_dim=0, output_dim=0):
        super().__init__()

        self.state = Port(state_dim)
        if input_dim:
            self.add_input_port("u", dim=input_dim)
        if output_dim:
            self.add_output_port("y", dim=output_dim, function=self.h, dependencies=())

    def step(self, x, u, k=0, params=None):
        return x

    def h(self, x, u, k=0, params=None):
        return x
