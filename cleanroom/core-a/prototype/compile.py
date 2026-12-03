"""The compiler: any system, one pure function of ``(x, u, t, params)`` on NumPy or JAX."""

import copy

import numpy as np

from prototype.backends import array_module, require_jax, require_jax_numpy
from prototype.diagram import DiagramSystem, SampledSystem

###############################################################################
# Public API
###############################################################################


def compile_system(sys, backend="numpy"):
    """Flatten ``sys`` to its leaves, order their outputs, close ``f`` (or ``step``) over the plan."""
    top = sys if isinstance(sys, DiagramSystem) else alone(sys)

    leaves = flatten(top, (), None, lambda port, parts: ("u", port, parts))
    order = ordered(leaves)
    check_feedthrough(leaves)

    return Compiled(sys, top, leaves, order, backend)


class Compiled:
    """A compiled system: its plan, a snapshot of its numbers, and its pure functions."""

    def __init__(self, sys, top, leaves, order, backend):
        self.sys = sys
        self.wrapped = top is not sys
        self.leaves = leaves
        self.order = order
        self.backend = backend
        self.by_path = {leaf.path: leaf for leaf in leaves}
        self.kind = kind_of(leaves)
        self.n = sum(leaf.sys.n for leaf in leaves)
        self.m = top.m
        self.input_slices = slices_of(top.inputs)
        self.output_sources = {id: resolve_top_output(top, id) for id in top.outputs}
        self.u_nominal = top.u_nominal
        self.sample_period = min((leaf.period for leaf in leaves if leaf.period), default=None)
        self.snapshot = copy.deepcopy(top.params)
        self.x0 = np.concatenate([np.asarray(leaf.sys.x0, float) for leaf in leaves] or [np.zeros(0)])
        if backend == "jax":
            jnp = require_jax_numpy()
            self.snapshot = require_jax().tree_util.tree_map(jnp.asarray, self.snapshot)

    @property
    def params(self):
        """A fresh copy of the compiled numbers: edit it, pass it back."""
        tree = copy.deepcopy(self.snapshot)
        return tree["sys"] if self.wrapped else tree

    def signals(self, x, u, t=0.0, params=None, held=None):
        """Every leaf output, ``"path:port" → value``, in the compiled order."""
        P = self.tree(params)
        x, u = self.arrays(x, u)
        values = self.evaluate(x, u, t, P, held)
        return {f"{path}:{port}": value for (path, port), value in values.items()}

    def f(self, x, u=None, t=0.0, params=None):
        """``Ẋ = F(X, U, t; P)``: each continuous leaf's ``f`` at its inputs."""
        P = self.tree(params)
        x, u = self.arrays(x, u)
        xp = array_module(x, u)

        values = self.evaluate(x, u, t, P)
        rates = [
            leaf.sys.f(x[leaf.x], self.leaf_input(leaf, values, x, u, xp), t, leaf.params_in(P))
            if leaf.flows else xp.zeros(leaf.sys.n)
            for leaf in self.leaves
        ]
        dx = xp.concatenate(rates) if rates else xp.zeros(0)

        return dx

    def h(self, x, u=None, t=0.0, params=None):
        """``Y = H(X, U, t; P)``: the system's outputs, stacked."""
        P = self.tree(params)
        x, u = self.arrays(x, u)
        xp = array_module(x, u)

        values = self.evaluate(x, u, t, P)
        outputs = [self.read(source, values, x, u, xp) for source in self.output_sources.values()]
        y = xp.concatenate(outputs) if outputs else xp.zeros(0)

        return y

    def output(self, id, x, u=None, t=0.0, params=None):
        """One output of the system."""
        P = self.tree(params)
        x, u = self.arrays(x, u)
        xp = array_module(x, u)

        values = self.evaluate(x, u, t, P)
        y = self.read(self.output_sources[id], values, x, u, xp)

        return y

    def step(self, x, u=None, k=0, params=None, n_substeps=1):
        """``X_{k+1}``: a step diagram's steps, or one period of a sampled loop."""
        P = self.tree(params)
        x, u = self.arrays(x, u)
        x_next, _ = self.tick(x, u, k, P, n_substeps)

        return x_next

    def rollout(self, x0, n_steps, dt=None, t0=0.0, params=None, n_substeps=1):
        """The states ``(n_steps + 1, n)`` from ``x0``: RK4 steps of ``dt``, or ticks of a clocked system."""
        P = self.tree(params)
        x0, u = self.arrays(x0, None)

        def advance(x, k):
            if self.kind == "continuous":
                x_next = rk4(lambda z, t: self.f(z, u, t, P), x, t0 + k * dt, dt)
            else:
                x_next, _ = self.tick(x, u, k, P, n_substeps)
            return x_next, x_next

        if self.backend == "jax":
            jax, jnp = require_jax(), require_jax_numpy()
            _, xs = jax.lax.scan(advance, x0, jnp.arange(n_steps))
            return jnp.concatenate([x0[None, :], xs])
        xs = [x0]
        for k in range(n_steps):
            xs.append(advance(xs[-1], k)[0])
        return np.stack(xs)

    def jacobian(self, of="f", wrt="x", x=None, u=None, t=0.0, params=None, method="auto", eps=1e-6):
        """``∂F/∂wrt`` (or ``∂H``) at a point: forward mode under JAX, central differences otherwise."""
        x = self.x0 if x is None else np.asarray(x, float)
        u = self.u_nominal if u is None else np.asarray(u, float)
        function = {"f": self.f, "h": self.h}.get(of) or (lambda x, u, t, p: self.output(of, x, u, t, p))
        P = self.tree(params)

        if wrt == "params":
            g, z = (lambda p: function(x, u, t, self.untree(p))), P
        elif wrt == "x":
            g, z = (lambda z: function(z, u, t, params)), x
        else:
            part = slice(0, self.m) if wrt == "u" else self.input_slices[wrt]
            g, z = (lambda z: function(x, spliced(u, part, z), t, params)), u[part]

        return derivative(g, z, method, eps)

    ###########################################################################
    # Internal machinery
    ###########################################################################

    def tree(self, params):
        """The nested tree a run reads: the snapshot, or the caller's complete tree."""
        if params is None:
            return self.snapshot
        return {"sys": params} if self.wrapped else params

    def untree(self, P):
        return P["sys"] if self.wrapped else P

    def arrays(self, x, u):
        u = self.u_nominal if u is None else u
        if self.backend == "jax":
            jnp = require_jax_numpy()
            return jnp.asarray(x), jnp.asarray(u)
        return x, u

    def evaluate(self, x, u, t, P, held=None):
        """The leaf outputs in their order; a held clocked output is read, not recomputed."""
        xp = array_module(x, u)
        values = {}
        for node in self.order:
            path, port = node
            leaf = self.by_path[path]
            if held is not None and node in held:
                values[node] = held[node]
                continue
            output = leaf.sys.outputs[port]
            u_leaf = self.leaf_input(leaf, values, x, u, xp)
            y = output.function(x[leaf.x], u_leaf, t, leaf.params_in(P))
            values[node] = xp.reshape(xp.asarray(y), (output.dim,))
        return values

    def leaf_input(self, leaf, values, x, u, xp):
        """A leaf's inputs, stacked in port order; a source not yet evaluated reads the nominal value."""
        parts = []
        for id, port in leaf.sys.inputs.items():
            value = self.read(leaf.sources[id], values, x, u, xp)
            parts.append(port.nominal_value if value is None else value)
        return xp.concatenate(parts) if parts else xp.zeros(0)

    def read(self, source, values, x, u, xp):
        kind, *rest = source
        if kind == "out":
            path, port, parts = rest
            value = values.get((path, port))
            if value is None:
                return None
        elif kind == "x":
            path, parts = rest
            value = x[self.by_path[path].x]
        elif kind == "u":
            port, parts = rest
            value = u[self.input_slices[port]]
        else:
            value, parts = rest
        for part in parts:
            value = value[part]
        return value

    def tick(self, x, u, k, P, n_substeps):
        """One period: the clocked outputs held, the flow integrated, the clocked states stepped."""
        xp = array_module(x, u)
        period = self.sample_period
        t_k = k * period
        dt = period / n_substeps

        # The tick: every output on the state at t_k, the clocked ones held for the period
        values = self.evaluate(x, u, t_k, P)
        held = {node: value for node, value in values.items() if self.by_path[node[0]].period}

        # The flow over [t_k, t_k + Δ] under the held commands, n_substeps RK4 steps
        def flow(z, t):
            held_values = self.evaluate(z, u, t, P, held)
            rates = [
                leaf.sys.f(z[leaf.x], self.leaf_input(leaf, held_values, z, u, xp), t, leaf.params_in(P))
                if leaf.flows else xp.zeros(leaf.sys.n)
                for leaf in self.leaves
            ]
            return xp.concatenate(rates)

        z = x
        path = [z]
        for j in range(n_substeps):
            z = rk4(flow, z, t_k + j * dt, dt)
            path.append(z)

        # The clocked states: x⁺ = step(x, u_k, k), or x + Δ f(x, u_k, t_k) for a continuous block
        states = []
        for leaf in self.leaves:
            if leaf.period is None:
                states.append(z[leaf.x])
                continue
            x_leaf = x[leaf.x]
            u_leaf = self.leaf_input(leaf, values, x, u, xp)
            if leaf.sys.kind == "step":
                states.append(xp.reshape(leaf.sys.step(x_leaf, u_leaf, k, leaf.params_in(P)), (leaf.sys.n,)))
            elif leaf.sys.n:
                states.append(x_leaf + period * leaf.sys.f(x_leaf, u_leaf, t_k, leaf.params_in(P)))
        x_next = xp.concatenate(states) if states else xp.zeros(0)

        return x_next, (path, held)


class Leaf:
    """One leaf of the flattened diagram: its path, its state's slice, its clock, its input sources."""

    def __init__(self, path, sys, period):
        self.path = "/".join(path)
        self.keys = path
        self.sys = sys
        self.period = period
        self.flows = sys.kind == "continuous" and period is None
        self.x = None
        self.sources = {}

    def params_in(self, P):
        for key in self.keys:
            P = P[key]
        return P


def rk4(f, x, t, dt):
    """x_{k+1} = x_k + Δt/6 (k₁ + 2k₂ + 2k₃ + k₄)."""
    k1 = f(x, t)
    k2 = f(x + 0.5 * dt * k1, t + 0.5 * dt)
    k3 = f(x + 0.5 * dt * k2, t + 0.5 * dt)
    k4 = f(x + dt * k3, t + dt)

    x_next = x + dt / 6.0 * (k1 + 2.0 * k2 + 2.0 * k3 + k4)

    return x_next


###############################################################################
# Internal machinery: the plan
###############################################################################


def alone(sys):
    """A leaf compiled on its own: a one-subsystem diagram with its ports."""
    top = DiagramSystem()
    top.add_subsystem(sys, "sys")
    for id, port in sys.inputs.items():
        top.inputs[id] = port
        top.connections[("sys", id)] = ("input", id, None)
    for id, port in sys.outputs.items():
        top.outputs[id] = port
        top.output_sources[id] = ("sys", id, None)
    return top


def flatten(diagram, prefix, period, outer):
    """The leaves under ``diagram``, each with its state slice and the source of each input."""
    leaves = []
    for id, sub in diagram.subsystems.items():
        path = prefix + (id,)
        body, clock = (sub.sys, sub.sample_period) if isinstance(sub, SampledSystem) else (sub, period)
        if isinstance(body, DiagramSystem):
            inner = inputs_of(diagram, prefix, id, outer)
            leaves += flatten(body, path, clock, inner)
            continue
        leaf = Leaf(path, body, clock)
        leaf.sources = {port: input_source(diagram, prefix, id, port, (), outer) for port in body.inputs}
        leaves.append(leaf)

    # The state: the leaves' states stacked in their order
    if not prefix:
        start = 0
        for leaf in leaves:
            leaf.x = slice(start, start + leaf.sys.n)
            start += leaf.sys.n
    return leaves


def inputs_of(diagram, prefix, id, outer):
    return lambda port, parts: input_source(diagram, prefix, id, port, parts, outer)


def input_source(diagram, prefix, id, port, parts, outer):
    """Where ``id:port`` of ``diagram`` reads from, through nested diagrams; its nominal value when unwired."""
    if (id, port) not in diagram.connections:
        return ("value", diagram.subsystems[id].inputs[port].nominal_value, parts)
    source_id, source_port, part = diagram.connections[(id, port)]
    parts = ((part,) if part is not None else ()) + parts
    return output_source(diagram, prefix, source_id, source_port, parts, outer)


def output_source(diagram, prefix, id, port, parts, outer):
    if id == "input":
        return outer(port, parts)
    sub = diagram.subsystems[id]
    body = sub.sys if isinstance(sub, SampledSystem) else sub
    path = prefix + (id,)
    if isinstance(body, DiagramSystem):
        inner_id, inner_port, part = body.output_sources[port]
        parts = ((part,) if part is not None else ()) + parts
        return output_source(body, path, inner_id, inner_port, parts, inputs_of(diagram, prefix, id, outer))
    if port in body.outputs:
        return ("out", "/".join(path), port, parts)
    return ("x", "/".join(path), parts)


def resolve_top_output(top, id):
    source_id, source_port, part = top.output_sources[id]
    parts = (part,) if part is not None else ()
    return output_source(top, (), source_id, source_port, parts, lambda port, parts: ("u", port, parts))


def ordered(leaves):
    """The outputs in an order where each comes after the outputs it reads; a cycle is an algebraic loop."""
    by_path = {leaf.path: leaf for leaf in leaves}
    order, state = [], {}

    def visit(node, trail):
        if state.get(node) == "done":
            return
        if state.get(node) == "open":
            loop = " -> ".join(f"{p}:{q}" for p, q in trail + [node])
            raise ValueError(f"algebraic loop: {loop}")
        state[node] = "open"
        leaf = by_path[node[0]]
        for id in dependencies_of(leaf, node[1]):
            source = leaf.sources[id]
            if source[0] == "out":
                visit((source[1], source[2]), trail + [node])
        state[node] = "done"
        order.append(node)

    for leaf in leaves:
        for port in leaf.sys.outputs:
            visit((leaf.path, port), [])
    return order


def dependencies_of(leaf, port):
    dependencies = leaf.sys.outputs[port].dependencies
    if dependencies == "all":
        return tuple(leaf.sys.inputs)
    return tuple(dependencies or ())


def check_feedthrough(leaves):
    """Refuse an output that moves with an input it does not declare: one unit on each, at the nominal point."""
    for leaf in leaves:
        sys = leaf.sys
        for port in sys.outputs.values():
            undeclared = [id for id in sys.inputs if id not in dependencies_of(leaf, port.id)]
            if not undeclared:
                continue
            x, u = np.asarray(sys.x0, float), sys.u_nominal
            y = np.asarray(port.function(x, u, 0.0, None), float)
            for id in undeclared:
                y_moved = np.asarray(port.function(x, spliced(u, sys.input_slice(id), u[sys.input_slice(id)] + 1.0), 0.0, None), float)
                if not np.array_equal(y, y_moved):
                    raise ValueError(f"{leaf.path}:{port.id} moves with the input {id!r}; declare it in dependencies")


def kind_of(leaves):
    clocked = any(leaf.period for leaf in leaves)
    flows = any(leaf.flows for leaf in leaves)
    if clocked:
        return "sampled" if flows else "step"
    return "step" if any(leaf.sys.kind == "step" for leaf in leaves) else "continuous"


def slices_of(ports):
    slices, start = {}, 0
    for id, port in ports.items():
        slices[id] = slice(start, start + port.dim)
        start += port.dim
    return slices


def spliced(u, part, z):
    xp = array_module(u, z)
    return xp.concatenate([u[: part.start], z, u[part.stop :]])


def derivative(g, z, method, eps):
    """``∂g/∂z``: ``jax.jacfwd`` when asked or when the function traces, else central differences."""
    if method in ("auto", "jax"):
        try:
            jax, jnp = require_jax(), require_jax_numpy()
            point = jax.tree_util.tree_map(jnp.asarray, z)
            return jax.tree_util.tree_map(np.asarray, jax.jacfwd(g)(point))
        except Exception:
            if method == "jax":
                raise
    if isinstance(z, dict):
        return {key: derivative(lambda leaf, key=key: g({**z, key: leaf}), value, "fd", eps)
                for key, value in z.items()}
    z = np.asarray(z, float)
    columns = []
    for i in range(z.size):
        step = np.zeros(z.size)
        step[i] = eps
        dz = step.reshape(z.shape)
        columns.append((np.asarray(g(z + dz)) - np.asarray(g(z - dz))) / (2.0 * eps))
    return np.stack(columns, axis=-1)
