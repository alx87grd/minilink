"""Systems: a static law, a continuous model, a step model; their ports, parameters and verbs."""

import numpy as np

###############################################################################
# Public API
###############################################################################


class Port:
    """A named signal of a system: an input, an output, or the state ``x``."""

    def __init__(self, id, dim=1, nominal_value=None, lower=None, upper=None,
                 labels=None, units=None, function=None, dependencies="all"):
        self.id = id
        self.dim = int(dim)
        nominal = np.zeros(self.dim) if nominal_value is None else nominal_value
        self.nominal_value = np.broadcast_to(np.asarray(nominal, float), (self.dim,)).copy()
        self.lower = np.full(self.dim, -np.inf) if lower is None else np.asarray(lower, float)
        self.upper = np.full(self.dim, np.inf) if upper is None else np.asarray(upper, float)
        self.labels = labels or [f"{id}{i + 1}" for i in range(self.dim)]
        self.units = units or [""] * self.dim
        self.function = function
        self.dependencies = dependencies

    @property
    def box(self):
        # Lazy import: the sets are a textbook object outside this prototype
        from minilink.core.sets import BoxSet

        return BoxSet(self.lower, self.upper)


class System:
    """A memoryless law ``y = h(u, t; p)``: the author adds the ports."""

    kind = "static"

    def __init__(self):
        self.name = type(self).__name__
        self.id = None
        self.params = {}
        self.state = Port("x", 0)
        self.x0 = np.zeros(0)
        self.inputs = {}
        self.outputs = {}
        self.solver_info = {}
        self.traj = None

    @property
    def n(self):
        return self.state.dim

    @property
    def m(self):
        return sum(port.dim for port in self.inputs.values())

    @property
    def p(self):
        return sum(port.dim for port in self.outputs.values())

    @property
    def u_nominal(self):
        return np.concatenate([port.nominal_value for port in self.inputs.values()] or [np.zeros(0)])

    @property
    def input_box(self):
        # Lazy import: the sets are a textbook object outside this prototype
        from minilink.core.sets import BoxInputSet

        return BoxInputSet(self.inputs["u"].box)

    def add_input_port(self, id, dim=1, nominal_value=None, **description):
        self.inputs[id] = Port(id, dim, nominal_value, **description)
        return self.inputs[id]

    def add_output_port(self, id, dim=1, function=None, dependencies="all", **description):
        self.outputs[id] = Port(id, dim, function=function, dependencies=dependencies, **description)
        return self.outputs[id]

    def ports(self, u, *ids):
        """The named inputs, sliced out of the stacked inputs ``u``."""
        values = tuple(u[self.input_slice(id)] for id in ids)
        return values[0] if len(values) == 1 else values

    def input_slice(self, id):
        start = 0
        for port in self.inputs.values():
            if port.id == id:
                return slice(start, start + port.dim)
            start += port.dim
        raise KeyError(f"{self.name} has no input {id!r}; its inputs: {list(self.inputs)}")

    def tf(self, x, u, t=0.0, params=None):
        return {}

    # Composition

    def __rshift__(self, other):
        # A real cycle: the diagram is a System and the operators build diagrams
        from prototype.diagram import series

        return series(self, other)

    def __matmul__(self, other):
        # A real cycle: the diagram is a System and the operators build diagrams
        from prototype.diagram import closing

        return closing(self, other)

    def __add__(self, other):
        # A real cycle: the diagram is a System and the operators build diagrams
        from prototype.diagram import side_by_side

        return side_by_side(self, other)

    def __mod__(self, sample_period):
        # A real cycle: the clock wraps a System
        from prototype.diagram import SampledSystem

        return SampledSystem(self, sample_period)

    # Verbs: one line each to the tool

    def compile(self, backend="numpy"):
        # A real cycle: the compiler reads systems
        from prototype.compile import compile_system

        return compile_system(self, backend)

    def compute_trajectory(self, tf=10.0, dt=None, n_samples=None, solver=None, record=()):
        # A real cycle: the runner compiles the system
        from prototype.run import simulate

        self.traj = simulate(self, tf, dt, n_samples, solver, record)
        return self.traj

    def jacobian(self, of="f", wrt="x", x_bar=None, u_bar=None, method="auto", eps=1e-6):
        compiled = self.compile()
        return compiled.jacobian(of, wrt, x_bar, u_bar, method=method, eps=eps)

    def linearize(self, x_bar=None, u_bar=None, method="auto", eps=1e-6):
        # A real cycle: the linear model is a DynamicSystem
        from prototype.abstraction import linearize

        return linearize(self, x_bar, u_bar, method, eps)

    def __str__(self):
        return f"{self.name}: n={self.n}, inputs {list(self.inputs)}, outputs {list(self.outputs)}"


class DynamicSystem(System):
    """A continuous model ``ẋ = f(x, u, t; p)``, ``y = h(x, u, t; p)``."""

    kind = "continuous"

    def __init__(self, state_dim, input_dim=0, output_dim=None):
        super().__init__()
        self.state = Port("x", state_dim)
        self.x0 = np.zeros(state_dim)
        if input_dim:
            self.add_input_port("u", input_dim)
        if output_dim != 0:
            dim = state_dim if output_dim is None else output_dim
            self.add_output_port("y", dim, function=self.h, dependencies=())

    def f(self, x, u, t=0.0, params=None):
        raise NotImplementedError(f"{self.name} writes no f")

    def h(self, x, u, t=0.0, params=None):
        return x


class StepSystem(DynamicSystem):
    """A step model ``x⁺ = step(x, u, k; p)``, ``y = h(x, u, k; p)``."""

    kind = "step"

    def step(self, x, u, k=0, params=None):
        raise NotImplementedError(f"{self.name} writes no step")
