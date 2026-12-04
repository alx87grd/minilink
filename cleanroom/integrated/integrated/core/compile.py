"""The compile: any system, leaf or diagram of any depth, as pure functions of ``(x, u, t, p)`` on NumPy or JAX.

One class, ``Compiled`` (round 2, core 1 (a)): ``f``, ``h``, ``output``, ``signal``, ``step``,
``rollout`` and ``jacobian``, read off one plan of the leaves. The plan walks nested diagrams
by path (no interpreted reference, no flattening). Under it, what round 2 keeps:

- the canonical boundary on JAX: each leaf cast to its dtype and shape, ``t`` to float64, so
  a Python ``9.0``, a ``np.float64`` and an ``int`` trace once; the snapshot of the numbers
  put on the device once;
- the shared part held once: a dict two blocks hold appears once in ``params`` (its first
  path); the functions spread it back to every holder, so an edit, ``jax.grad`` and a family
  over it see one number; a tree that splits it is refused;
- one ``rollout`` (``vmap`` over one run axis is the caller's), with the ``rate=`` hook that
  integrates a running cost beside the state, and the sampled loop's tick, the plant
  integrated inside each period;
- gate 1: the shape check, the feedthrough probe and the ``super().__init__()`` guard.
"""

import math

import numpy as np

from minilink.core.backends import array_module

###############################################################################
# Public API
###############################################################################


def compile_system(sys, backend="numpy"):
    """The plan of ``sys``'s leaves, ordered, checked, and closed into a :class:`Compiled`."""
    if "inputs" not in vars(sys):
        raise TypeError(f"{type(sys).__name__}.__init__() must call super().__init__(...)")
    if backend == "auto":
        backend = "jax" if jax_available() else "numpy"
    if backend == "jax":
        require_x64()
    leaves, top_inputs, top_outputs = plan_of(sys)
    order = ordered(leaves)
    check_feedthrough(leaves)
    compiled = Compiled(sys, leaves, order, top_inputs, top_outputs, backend)
    compiled.boxes = boxes_of(sys)
    return compiled


class Compiled:
    """A system's pure functions over one plan; ``params`` is the tree they read, each shared part once."""

    def __init__(self, sys, leaves, order, top_inputs, top_outputs, backend):
        self.sys = sys
        self.leaves = leaves
        self.order = order
        self.backend = backend
        self.by_name = {leaf.name: leaf for leaf in leaves}
        self.input_slices = slices_of(top_inputs)
        self.output_sources = top_outputs
        self.output_dims = {id: port.dim for id, port in sys.outputs.items()}
        self.n = sum(leaf.sys.n for leaf in leaves)
        self.m = sum(port.dim for port in top_inputs.values())
        self.u_nominal = (np.concatenate([np.asarray(p.nominal_value, float) for p in top_inputs.values()])
                          if top_inputs else np.zeros(0))
        self.x0 = (np.concatenate([np.asarray(leaf.sys.x0, float).reshape(-1) for leaf in leaves])
                   if leaves else np.zeros(0))
        self.flows = [leaf for leaf in leaves if leaf.flows]
        self.clocked = [leaf for leaf in leaves if leaf.period]
        self.ticks = [leaf for leaf in leaves if leaf.ticks and not leaf.period]
        periods = sorted({leaf.period for leaf in self.clocked})
        self.sample_period = periods[0] if periods else None
        if len(periods) > 1:
            raise NotImplementedError("multi-rate loops: one clock period per loop in the integrated spine")
        self.kind = ("sampled" if self.clocked and self.flows
                     else "step" if self.clocked or self.ticks else "continuous")

        # The numbers: a snapshot, each shared part held once (its first path)
        self.aliases = once(live_tree(sys))[1]
        self.snapshot = snapshot_of(sys)
        if backend == "jax":
            self.snapshot = on_device(self.snapshot)
            self.jitted = {}

    # The numbers

    @property
    def params(self):
        """The tree the functions read, each shared part at its first path only: edit it, pass it back."""
        return once(snapshot_of_tree(self.snapshot))[0]

    # The functions

    def f(self, x, u=None, t=0.0, params=None):
        """``Ẋ = F(X, U, t; P)``: each flowing leaf's ``f`` at its inputs, stacked."""
        return self.call("f", x, u, t, params)

    def h(self, x, u=None, t=0.0, params=None):
        """``Y = H(X, U, t; P)``: the system's outputs, stacked."""
        return self.call("h", x, u, t, params)

    def output(self, id, x, u=None, t=0.0, params=None):
        """One output port of the system."""
        x, u, t, P = self.boundary(x, u, t, params)
        values = self.evaluate(x, u, t, P)
        return self.read(self.output_sources[id], values, x, u)

    def signal(self, name, x, u=None, t=0.0, params=None):
        """A named signal inside: ``"path:port"`` (an output, or ``"path:u"`` a block's whole input, ``"path:x"`` its state)."""
        x, u, t, P = self.boundary(x, u, t, params)
        values = self.evaluate(x, u, t, P)
        return self.named(name, values, x, u)

    def input_of(self, path, x, u=None, t=0.0, params=None):
        """The stacked input of the block at ``path``, a leaf or a nested box."""
        x, u, t, P = self.boundary(x, u, t, params)
        if path in self.boxes:
            body, inner, _ = self.boxes[path]
            values = self.evaluate(x, u, t, P, nodes=self.upstream(inner(port) for port in body.inputs))
            return self.box_input(path, values, x, u)
        leaf = self.by_name[path]
        values = self.evaluate(x, u, t, P, nodes=self.upstream(leaf.sources.values()))
        return self.leaf_input(leaf, values, x, u)

    @property
    def flow_nodes(self):
        """The outputs the flowing leaves' inputs read: all a step of the flow evaluates."""
        if not hasattr(self, "_flow_nodes"):
            self._flow_nodes = self.upstream(src for leaf in self.flows for src in leaf.sources.values())
        return self._flow_nodes

    def nodes_for(self, names):
        """The outputs the named signals read (``"path:port"``): what recording them evaluates."""
        sources = []
        for name in names:
            path, _, port = name.rpartition(":")
            if path in self.boxes:
                body, inner, _ = self.boxes[path]
                if port in body.outputs:
                    sources.append(output_source(body, tuple(path.split("/")), port, self.boxes[path][2].start,
                                                 inner))
                else:
                    sources.extend(inner(p) for p in body.inputs)
                continue
            leaf = self.by_name.get(path)
            if leaf is None:
                continue
            if port in leaf.sys.outputs:
                sources.append(("out", (path, port)))
            else:
                sources.extend(leaf.sources.values())
        return self.upstream(sources)

    def upstream(self, sources):
        """The outputs the given sources read, and every output those read: what an input needs, nothing more."""
        needed, stack = set(), [ref for kind, ref in sources if kind == "out"]
        while stack:
            node = stack.pop()
            if node in needed:
                continue
            needed.add(node)
            leaf = self.by_name[node[0]]
            for port_id in dependencies_of(leaf.sys, node[1]):
                kind, ref = leaf.sources[port_id]
                if kind == "out":
                    stack.append(ref)
        return needed

    def outputs(self, x, u=None, t=0.0, params=None):
        """Every output port of the system, by id."""
        x, u, t, P = self.boundary(x, u, t, params)
        values = self.evaluate(x, u, t, P)
        return {id: self.read(source, values, x, u) for id, source in self.output_sources.items()}

    def compute_internal_signals_dict(self, x, u=None, t=0.0, params=None):
        """Every block output inside, ``"path:port" → value``."""
        x, u, t, P = self.boundary(x, u, t, params)
        values = self.evaluate(x, u, t, P)
        return {f"{name}:{port}": value for (name, port), value in values.items()}

    def signal_names(self):
        """Every block output (a nested box's own outputs among them) and every state without an ``x`` port."""
        outputs = [f"{leaf.name}:{port}" for leaf in self.leaves for port in leaf.sys.outputs]
        boxes = [f"{path}:{port}" for path, (body, _, _) in self.boxes.items() for port in body.outputs]
        states = [f"{leaf.name}:x" for leaf in self.leaves if leaf.sys.n and "x" not in leaf.sys.outputs]
        return outputs + boxes + states

    def step(self, x, u=None, k=0, params=None, *, dt=None, solver="rk4", substeps=1):
        """``X_{k+1}``: one tick of a step or sampled system, or one ``dt`` of a continuous one."""
        x, u, t, P = self.boundary(x, u, k, params)
        if self.kind == "continuous":
            return self.advance(x, u, t, P, dt, solver, substeps)
        return self.tick(x, u, k, P, substeps)[0]

    def rollout(self, x0=None, u=None, *, n_steps, dt=None, t0=0.0, params=None, solver="rk4",
                substeps=1, record=(), rate=None):
        """The run from ``x0``: states ``(N + 1, n)``, and the recorded signals and running cost asked for.

        ``u`` is ``None`` (the nominal input), a constant ``(m,)`` or a sequence ``(N, m)`` held
        over each step. A continuous system takes ``N`` steps of ``dt`` by ``solver``; a step
        system ``N`` ticks; a sampled loop ``N`` periods, its plant integrated inside each in
        ``substeps`` RK4 steps. ``record`` names signals read at each step's start, ``(N, dim)``
        each. ``rate = (g, names)`` integrates ``ċ = g(t, *signals)`` beside the state, the
        running cost ``c (N + 1,)``.
        """
        x0 = self.x0 if x0 is None else x0
        x0, _, t0, P = self.boundary(x0, None, t0, params)
        xp = array_module(x0)
        U = self.input_sequence(u, n_steps, xp)
        record = tuple(record)
        if self.backend == "jax":
            import jax

            key = ("rollout", n_steps, solver, substeps, record, id(rate))
            run = self.jitted.get(key)
            if run is None:
                run = self.jitted[key] = jax.jit(
                    lambda x0, U, dt, t0, P: self.run(x0, U, dt, t0, P, n_steps, solver, substeps, record, rate))
            xs, recs, cs = run(x0, U, xp.asarray(dt if dt is not None else 0.0, dtype=float), t0, P)
        else:
            xs, recs, cs = self.run(x0, U, dt, t0, P, n_steps, solver, substeps, record, rate)
        return xs, dict(zip(record, recs)), cs

    def run(self, x0, U, dt, t0, P, n_steps, solver, substeps, record, rate):
        """The body of :meth:`rollout`: a ``lax.scan`` on JAX, a loop on NumPy."""
        xp = array_module(x0, U)
        g, names = rate if rate is not None else (None, ())

        def advance(carry, k):
            x, c = carry
            u_k = U[k]
            t_k = t0 + k * (dt if self.kind == "continuous" else (self.sample_period or 1.0))
            values = self.evaluate(x, u_k, t_k, P, k=k)
            recorded = tuple(self.named(name, values, x, u_k) for name in record)
            if self.kind == "continuous":
                x_next, dc = self.advance(x, u_k, t_k, P, dt, solver, substeps, g, names)
            else:
                x_next, _, dc = self.tick(x, u_k, k, P, substeps, g, names)
            return (x_next, c + dc), (x_next, c + dc, recorded)

        c0 = xp.zeros(())
        if self.backend == "jax":
            import jax

            _, (xs, cs, recs) = jax.lax.scan(advance, (x0, c0), xp.arange(n_steps))
        else:
            carry, outs = (x0, c0), []
            for k in range(n_steps):
                carry, out = advance(carry, k)
                outs.append(out)
            xs = np.stack([o[0] for o in outs]) if outs else np.zeros((0, self.n))
            cs = np.stack([o[1] for o in outs]) if outs else np.zeros(0)
            recs = tuple(np.stack([o[2][i] for o in outs]) for i in range(len(record)))
        xs = xp.concatenate([x0[None, :], xs])
        cs = xp.concatenate([c0[None], cs])
        return xs, recs, cs

    def jacobian(self, of="f", wrt="x", x=None, u=None, t=0.0, params=None, *, eps=1e-6):
        """``∂of/∂wrt`` at a point: forward mode on JAX, central differences of step ``eps`` on NumPy.

        ``of`` is ``"f"``, ``"step"``, an output port or a signal ``"block:port"``; ``wrt`` is
        ``"x"``, ``"u"``, an input port, ``"t"`` or ``"params"`` (a tree of float leaves).
        """
        x = self.x0 if x is None else np.asarray(x, float)
        u = self.u_nominal if u is None else np.asarray(u, float)
        P = self.snapshot if params is None else params

        def function(x_, u_, t_, p_):
            if of == "f":
                return self.f(x_, u_, t_, p_)
            if of == "step":
                return self.step(x_, u_, t_, p_)
            if of in self.output_sources:
                return self.output(of, x_, u_, t_, p_)
            return self.signal(of, x_, u_, t_, p_)

        if wrt == "params":
            pruned = once(P)[0]
            numbers, rest = float_part(pruned)
            g, z = (lambda q: function(x, u, t, joined(q, rest))), numbers
        elif wrt == "x":
            g, z = (lambda z: function(z, u, t, P)), x
        elif wrt == "t":
            g, z = (lambda z: function(x, u, z, P)), np.asarray(float(t))
        elif wrt == "u" or wrt in self.input_slices:
            part = slice(0, self.m) if wrt == "u" else self.input_slices[wrt]
            g, z = (lambda z: function(x, spliced(u, part, z), t, P)), u[part]
        else:
            raise NotImplementedError(f"wrt={wrt!r}: a wire's perturbation is not in the integrated compile")

        J = derivative(g, z, "jax") if self.backend == "jax" else central_difference(g, z, eps)
        return in_order_of(J, z)

    ###########################################################################
    # Internal machinery
    ###########################################################################

    def call(self, which, x, u, t, params):
        """``f`` or ``h`` through the boundary: jitted once on JAX, plain on NumPy."""
        if self.backend == "jax":
            function = self.jitted.get(which)
            if function is None:
                import jax

                body = self.f_body if which == "f" else self.h_body
                function = self.jitted[which] = jax.jit(body)
            x, u, t, P = self.canonical(x, u, t, params)
            return function(x, u, t, P)
        x, u, t, P = self.boundary(x, u, t, params)
        return (self.f_body if which == "f" else self.h_body)(x, u, t, P)

    def f_body(self, x, u, t, P):
        xp = array_module(x, u)
        values = self.evaluate(x, u, t, P)
        rates = [leaf.sys.f(x[leaf.x], self.leaf_input(leaf, values, x, u), t, leaf.params_in(P))
                 for leaf in self.flows]

        # Ẋ = [ẋ_1; ẋ_2; …]: a leaf that does not flow holds its state over the instant
        dx = self.stacked(rates, self.flows, xp)

        return dx

    def h_body(self, x, u, t, P):
        xp = array_module(x, u)
        values = self.evaluate(x, u, t, P)
        outputs = [xp.reshape(self.read(source, values, x, u), (-1,)) for source in self.output_sources.values()]
        return xp.concatenate(outputs) if outputs else xp.zeros(0)

    def boundary(self, x, u, t, params):
        """``(x, u, t, P)`` as the functions read them: the nominal input, the snapshot or the caller's tree spread."""
        u = self.u_nominal if u is None else u
        if self.backend == "jax":
            return self.canonical(x, u, t, params)
        P = self.snapshot if params is None else spread_checked(params, self.aliases)
        return x, u, t, P

    def canonical(self, x, u, t, params):
        """The canonical boundary: float64 arrays of fixed shape, ``t`` a float64 scalar, the tree spread."""
        import jax.numpy as jnp

        require_x64()
        u = self.u_nominal if u is None else u
        x = jnp.asarray(x, dtype=jnp.float64).reshape(self.n)
        u = jnp.asarray(u, dtype=jnp.float64).reshape(self.m)
        t = jnp.asarray(t, dtype=jnp.float64)
        P = self.snapshot if params is None else spread_checked(params, self.aliases)
        return x, u, t, P

    def evaluate(self, x, u, t, P, held=None, k=None, nodes=None):
        """Every leaf output in the plan's order (or only ``nodes``); a held clocked output read, not recomputed."""
        xp = array_module(x, u)
        values = {}
        for node in self.order:
            if nodes is not None and node not in nodes:
                continue
            if held is not None and node in held:
                values[node] = held[node]
                continue
            name, port_id = node
            leaf = self.by_name[name]
            port = leaf.sys.outputs[port_id]
            clock = k if (leaf.ticks and k is not None) else t
            y = port.compute(x[leaf.x], self.leaf_input(leaf, values, x, u), clock, leaf.params_in(P))
            values[node] = xp.reshape(xp.asarray(y), (port.dim,))
        return values

    def leaf_input(self, leaf, values, x, u):
        """A leaf's inputs stacked in port order; an output not yet evaluated reads its port's nominal value."""
        xp = array_module(x, u)
        parts = []
        for port_id, port in leaf.sys.inputs.items():
            value = self.read(leaf.sources[port_id], values, x, u)
            parts.append(xp.reshape(xp.asarray(port.nominal_value if value is None else value), (-1,)))
        return xp.concatenate(parts) if parts else xp.zeros(0)

    def read(self, source, values, x, u):
        kind, ref = source
        if kind == "out":
            return values.get(ref)
        if kind == "x":
            return x[ref]
        if kind == "u":
            return u[self.input_slices[ref]]
        return ref

    def box_input(self, path, values, x, u):
        """A nested box's boundary inputs, stacked in port order: what its inner wires read from outside."""
        xp = array_module(x, u)
        body, inner, _ = self.boxes[path]
        parts = []
        for port_id, port in body.inputs.items():
            value = self.read(inner(port_id), values, x, u)
            parts.append(xp.reshape(xp.asarray(port.nominal_value if value is None else value), (-1,)))
        return xp.concatenate(parts) if parts else xp.zeros(0)

    def named(self, name, values, x, u):
        path, _, port = name.rpartition(":")
        leaf = self.by_name.get(path)
        if leaf is None and path in self.boxes:
            body, _, states = self.boxes[path]
            if port == "x":
                return x[states]
            if port in body.outputs:
                return self.read(output_source(body, tuple(path.split("/")), port, states.start,
                                               self.boxes[path][1]), values, x, u)
            whole = self.box_input(path, values, x, u)
            return whole if port == "u" else whole[body.get_input_port_slice(port)]
        if leaf is None:
            raise KeyError(f"{name!r}: no block {path!r}; the blocks are {list(self.by_name)}")
        if port in leaf.sys.outputs:
            return values[(path, port)]
        if port == "x":
            return x[leaf.x]
        whole = self.leaf_input(leaf, values, x, u)
        return whole if port == "u" else whole[leaf.sys.get_input_port_slice(port)]

    def stacked(self, parts, leaves, xp):
        """The leaves' pieces placed in the state's order; zeros for the leaves without one."""
        if len(leaves) == len(self.leaves):
            return xp.concatenate([xp.reshape(p, (-1,)) for p in parts]) if parts else xp.zeros(0)
        by_name = {leaf.name: xp.reshape(p, (-1,)) for leaf, p in zip(leaves, parts)}
        pieces = [by_name.get(leaf.name, xp.zeros(leaf.sys.n)) for leaf in self.leaves]
        return xp.concatenate(pieces) if pieces else xp.zeros(0)

    def advance(self, x, u, t, P, dt, solver, substeps, g=None, names=()):
        """One ``dt`` of ``Ẋ = F(X, U, t)`` under the held ``u``, with ``ċ = g`` beside it: ``(X⁺, Δc)``."""
        xp = array_module(x, u)

        def F(z, tau):
            values = self.evaluate(z, u, tau, P, nodes=None if names else self.flow_nodes)
            rates = [leaf.sys.f(z[leaf.x], self.leaf_input(leaf, values, z, u), tau, leaf.params_in(P))
                     for leaf in self.flows]
            dz = self.stacked(rates, self.flows, xp)
            dc = g(tau, *(self.named(n, values, z, u) for n in names)) if g is not None else 0.0
            return dz, dc

        return integrate(F, x, t, dt, solver, substeps)

    def flow_substep(self, z, u, t, dt, P, held, g, names, xp):
        def F(state, tau):
            current = self.evaluate(state, u, tau, P, held, nodes=None if names else self.flow_nodes)
            rates = [leaf.sys.f(state[leaf.x], self.leaf_input(leaf, current, state, u), tau, leaf.params_in(P))
                     for leaf in self.flows]
            rate_c = g(tau, *(self.named(n, current, state, u) for n in names)) if g is not None else 0.0
            return self.stacked(rates, self.flows, xp), rate_c

        return integrate(F, z, t, dt, "rk4", 1)

    def tick(self, x, u, k, P, substeps, g=None, names=(), dense=False, values=None):
        """One period ``Δ``: the clocked outputs held, the flow integrated, the clocked states stepped."""
        xp = array_module(x, u)
        period = self.sample_period or 1.0
        t_k = k * period

        # The instant t_k: every output on the state, the clocked ones held for the period
        values = self.evaluate(x, u, t_k, P, k=k) if values is None else values
        held = {node: value for node, value in values.items() if self.by_name[node[0]].period}

        # The flow over [t_k, t_k + Δ] under the held commands, with ċ = g beside it
        z, dc, path = x, 0.0, [x]
        if self.flows and dense:
            dt = period / substeps
            for j in range(substeps):
                z, dc_j = self.flow_substep(z, u, t_k + j * dt, dt, P, held, g, names, xp)
                dc = dc + dc_j
                path.append(z)
        elif self.flows:
            def F(state, tau):
                current = self.evaluate(state, u, tau, P, held, nodes=None if names else self.flow_nodes)
                rates = [leaf.sys.f(state[leaf.x], self.leaf_input(leaf, current, state, u), tau, leaf.params_in(P))
                         for leaf in self.flows]
                rate_c = g(tau, *(self.named(n, current, state, u) for n in names)) if g is not None else 0.0
                return self.stacked(rates, self.flows, xp), rate_c

            z, dc = integrate(F, x, t_k, period, "rk4", substeps)

        # The clocked and ticking states: x⁺ = step(x, u_k, k), or the block's own solver over Δ
        steps = []
        for leaf in self.leaves:
            if leaf.flows:
                continue
            if not leaf.sys.n:
                continue
            x_leaf = x[leaf.x]
            u_leaf = self.leaf_input(leaf, values, x, u)
            p_leaf = leaf.params_in(P)
            if leaf.ticks:
                x_next = leaf.sys.step(x_leaf, u_leaf, k, p_leaf)
            else:
                # A real cycle: the clock's flow step lives beside SampledSystem
                from integrated.core.sampled import flow_step

                x_next = flow_step(leaf.sys.f, x_leaf, u_leaf, t_k, period, p_leaf, leaf.solver, leaf.substeps)
            steps.append(xp.reshape(x_next, (-1,)))
        stepped = [leaf for leaf in self.leaves if not leaf.flows and leaf.sys.n]
        x_next = merge(z, stepped, steps, self.leaves, xp) if stepped else z
        if dense:
            path[-1] = x_next
        return x_next, path, dc

    def input_sequence(self, u, n_steps, xp):
        if u is None:
            u = self.u_nominal
        u = xp.asarray(u, dtype=float)
        if u.ndim <= 1:
            return xp.broadcast_to(xp.reshape(u, (1, self.m)), (n_steps, self.m))
        return u


class Leaf:
    """One leaf of the plan: its path, its state's slice, its clock, the source of each input."""

    def __init__(self, keys, sys, period, solver, substeps):
        # A real cycle: the step kind is the page's
        from integrated.core.system import DynamicSystem, StepSystem

        self.keys = keys
        self.name = "/".join(keys)
        self.sys = sys
        self.period = period
        self.solver = solver
        self.substeps = substeps
        self.ticks = isinstance(sys, StepSystem)
        self.flows = isinstance(sys, DynamicSystem) and not self.ticks and sys.n > 0 and period is None
        self.x = None
        self.sources = {}

    def params_in(self, P):
        for key in self.keys:
            P = P[key]
        return P


###############################################################################
# Internal machinery: the plan
###############################################################################


def plan_of(sys):
    """The leaves under ``sys`` with their state slices and input sources; the top's inputs and output sources."""
    if not is_box(sys) and not is_clocked(sys):
        leaf = Leaf((), sys, None, "euler", 1)
        leaf.x = slice(0, sys.n)
        leaf.sources = {port: ("u", port) for port in sys.inputs}
        outputs = {id: ("out", ("", id)) for id in sys.outputs}
        return [leaf], dict(sys.inputs), outputs

    if is_clocked(sys) and not is_box(sys.source):
        leaf = Leaf((), sys.source, sys.sample_period, sys.solver, sys.substeps)
        leaf.x = slice(0, sys.n)
        leaf.sources = {port: ("u", port) for port in sys.inputs}
        outputs = {id: ("out", ("", id)) for id in sys.outputs}
        return [leaf], dict(sys.inputs), outputs

    box, clock = (sys.source, (sys.sample_period, sys.solver, sys.substeps)) if is_clocked(sys) else (sys, None)
    leaves = []
    walk(box, (), 0, clock, lambda port: ("u", port), leaves)
    outputs = {id: output_source(box, (), id, 0, lambda port: ("u", port)) for id in box.outputs}
    return leaves, dict(box.inputs), outputs


def walk(box, prefix, offset, clock, outer, leaves):
    """The leaves of ``box`` at ``prefix``: a nested box walked by path, a clocked block given its period."""
    for sys_id, sub in box.subsystems.items():
        keys = prefix + (sys_id,)
        start = offset + box.state_index[sys_id][0]
        sub_clock = (sub.sample_period, sub.solver, sub.substeps) if is_clocked(sub) else clock
        body = sub.source if is_clocked(sub) else sub
        if is_box(body):
            inner = boundary_of(box, prefix, sys_id, offset, outer)
            walk(body, keys, start, sub_clock, inner, leaves)
            continue
        period, solver, substeps = sub_clock if sub_clock else (None, "euler", 1)
        leaf = Leaf(keys, body, period, solver, substeps)
        leaf.x = slice(start, start + body.n)
        leaf.sources = {port: input_source(box, prefix, sys_id, port, offset, outer) for port in body.inputs}
        leaves.append(leaf)


def boxes_of(sys):
    """Every nested box under ``sys`` by path: ``(box, the source of each boundary input, its state slice)``."""
    boxes = {}
    if not is_box(sys) and not (is_clocked(sys) and is_box(sys.source)):
        return boxes
    top = sys.source if is_clocked(sys) else sys

    def visit(box, prefix, offset, outer):
        for sys_id, sub in box.subsystems.items():
            body = sub.source if is_clocked(sub) else sub
            if not is_box(body):
                continue
            keys = prefix + (sys_id,)
            start = offset + box.state_index[sys_id][0]
            inner = boundary_of(box, prefix, sys_id, offset, outer)
            boxes["/".join(keys)] = (body, inner, slice(start, start + body.n))
            visit(body, keys, start, inner)

    visit(top, (), 0, lambda port: ("u", port))
    return boxes


def boundary_of(box, prefix, sys_id, offset, outer):
    return lambda port: input_source(box, prefix, sys_id, port, offset, outer)


def input_source(box, prefix, sys_id, port, offset, outer):
    """Where ``sys_id:port`` of ``box`` reads from; its nominal value when unwired."""
    edge = box.connections.get(sys_id, {}).get(port)
    if edge is None:
        sub = box.subsystems[sys_id]
        return ("value", np.asarray(sub.inputs[port].nominal_value, float))
    return source_of(box, prefix, edge[0], edge[1], offset, outer)


def source_of(box, prefix, sys_id, port, offset, outer):
    """The source a wire from ``sys_id:port`` reads: a leaf output, a state slice, a top input or a value."""
    if sys_id == "input":
        return outer(port)
    sub = box.subsystems[sys_id]
    body = sub.source if is_clocked(sub) else sub
    start = offset + box.state_index[sys_id][0]
    keys = prefix + (sys_id,)
    if is_box(body):
        if port in body.outputs and hasattr(body.outputs[port], "source"):
            return output_source(body, keys, port, start, boundary_of(box, prefix, sys_id, offset, outer))
        if port == "x":
            return ("x", slice(start, start + body.n))
        raise KeyError(f"{'/'.join(keys)} has no output {port!r}")
    if port in body.outputs:
        return ("out", ("/".join(keys), port))
    if port == "x":
        return ("x", slice(start, start + body.n))
    raise KeyError(f"{'/'.join(keys)} has no output {port!r}; its outputs: {list(body.outputs)}")


def output_source(box, prefix, id, offset, outer):
    """The source of the boundary output ``id`` of ``box``."""
    port = box.outputs[id]
    if hasattr(port, "source"):
        return source_of(box, prefix, *port.source, offset, outer)
    if id == "x":
        return ("x", slice(offset, offset + box.n))
    raise KeyError(f"the output {id!r} of {box.name} has no source in the wiring")


def ordered(leaves):
    """The outputs in an order where each comes after the outputs it reads; a cycle is an algebraic loop."""
    by_name = {leaf.name: leaf for leaf in leaves}
    order, state = [], {}

    def visit(node, trail):
        if state.get(node) == "done":
            return
        if state.get(node) == "open":
            loop = " -> ".join(f"{p}:{q}" for p, q in trail + [node])
            raise RuntimeError(f"algebraic loop: {loop}")
        state[node] = "open"
        leaf = by_name[node[0]]
        for port_id in dependencies_of(leaf.sys, node[1]):
            kind, ref = leaf.sources[port_id]
            if kind == "out":
                visit(ref, trail + [node])
        state[node] = "done"
        order.append(node)

    for leaf in leaves:
        for port_id in leaf.sys.outputs:
            visit((leaf.name, port_id), [])
    return order


def dependencies_of(sys, port_id):
    dependencies = sys.outputs[port_id].dependencies
    if dependencies == "all":
        return tuple(sys.inputs)
    return tuple(dependencies or ())


def check_feedthrough(leaves):
    """Refuse an output that moves with an input it does not declare: one unit on each, at the nominal point."""
    for leaf in leaves:
        sys = leaf.sys
        for port in sys.outputs.values():
            undeclared = [id for id in sys.inputs if id not in dependencies_of(sys, port.id)]
            if not undeclared:
                continue
            x, u = np.asarray(sys.x0, float), np.asarray(sys.u_nominal, float)
            try:
                y = np.asarray(port.compute(x, u, 0.0, None), float)
                for id in undeclared:
                    part = sys.get_input_port_slice(id)
                    moved = u.copy()
                    moved[part] += 1.0
                    y_moved = np.asarray(port.compute(x, moved, 0.0, None), float)
                    if not np.allclose(y, y_moved, rtol=0.0, atol=0.0, equal_nan=True):
                        raise UndeclaredFeedthrough(f"{leaf.name or sys.name}:{port.id} moves with the input "
                                                    f"{id!r}: declare it in the port's dependencies")
            except UndeclaredFeedthrough:
                raise
            except Exception:  # noqa: BLE001 - an output that cannot run at the nominal point is not probed
                continue


class UndeclaredFeedthrough(ValueError):
    """An output that reads an input its port does not declare (gate 1)."""


def integrate(F, x, t, h, solver, substeps):
    """``(x(t + h), ∫ ċ)``: ``substeps`` steps of RK4 or Euler on ``(ẋ, ċ) = F(x, t)``.

    Under JAX the steps are one traced step looped (``fori_loop``), not ``substeps`` copies of it.
    """
    dt = h / substeps

    def step(j, carry):
        x, c = carry
        tj = t + j * dt
        if solver == "euler":
            dx, dc = F(x, tj)
            return x + dt * dx, c + dt * dc
        # x_{j+1} = x_j + Δt/6 (k₁ + 2k₂ + 2k₃ + k₄), the cost beside it
        k1, c1 = F(x, tj)
        k2, c2 = F(x + 0.5 * dt * k1, tj + 0.5 * dt)
        k3, c3 = F(x + 0.5 * dt * k2, tj + 0.5 * dt)
        k4, c4 = F(x + dt * k3, tj + dt)
        return x + dt / 6.0 * (k1 + 2.0 * k2 + 2.0 * k3 + k4), c + dt / 6.0 * (c1 + 2.0 * c2 + 2.0 * c3 + c4)

    if substeps > 1 and type(x).__module__.startswith("jax"):
        import jax
        import jax.numpy as jnp

        return jax.lax.fori_loop(0, substeps, step, (x, jnp.zeros((), dtype=x.dtype)))
    carry = (x, 0.0)
    for j in range(substeps):
        carry = step(j, carry)
    return carry


def merge(z, stepped, steps, leaves, xp):
    """The flowed state ``z`` with the stepped leaves' slices replaced by their new states."""
    new = {leaf.name: s for leaf, s in zip(stepped, steps)}
    pieces = [new[leaf.name] if leaf.name in new else z[leaf.x] for leaf in leaves]
    return xp.concatenate(pieces) if pieces else z


###############################################################################
# Internal machinery: the numbers
###############################################################################


def live_tree(sys):
    return sys.params


def snapshot_of(sys):
    """A copy of the live numbers: the dicts and arrays copied, one copy of a part two blocks hold, at both paths."""
    memo = {}

    def walk_(node):
        if id(node) in memo:
            return memo[id(node)]
        if isinstance(node, dict):
            copied = memo[id(node)] = {}
            copied.update({key: walk_(value) for key, value in node.items()})
            return copied
        if isinstance(node, np.ndarray):
            return node.copy()
        return node

    return walk_(sys.params)


def snapshot_of_tree(tree):
    class Holder:
        params = tree

    return snapshot_of(Holder)


def once(tree):
    """``(pruned, aliases)``: each dict held twice kept at its first path, ``{}`` at the others."""
    seen, aliases = {}, {}

    def walk_(node, path):
        if not isinstance(node, dict):
            return node
        if id(node) in seen and node:
            aliases[path] = seen[id(node)]
            return {}
        seen[id(node)] = path
        return {key: walk_(value, path + (key,)) for key, value in node.items()}

    return walk_(tree, ()), aliases


def spread_checked(tree, aliases):
    """The tree the blocks read: every alias path given its first path's dict; a split tree refused."""
    if not aliases:
        return tree
    tree = shallow(tree)
    for alias, first in aliases.items():
        given = at(tree, alias)
        source = at(tree, first)
        if given and given is not source and not is_traced(given) and not same_numbers(given, source):
            raise ValueError(
                f"the part at {'/'.join(alias)} is the one at {'/'.join(first)}: "
                f"edit it once, at {'/'.join(first)}")
        put(tree, alias, source)
    return tree


def shallow(tree):
    return {k: shallow(v) for k, v in tree.items()} if isinstance(tree, dict) else tree


def at(tree, path):
    for key in path:
        tree = tree[key]
    return tree


def put(tree, path, value):
    for key in path[:-1]:
        tree = tree[key]
    tree[path[-1]] = value


def same_numbers(a, b):
    try:
        la, lb = leaves_of(a), leaves_of(b)
        return len(la) == len(lb) and all(np.array_equal(np.asarray(p), np.asarray(q)) for p, q in zip(la, lb))
    except Exception:  # noqa: BLE001 - leaves that do not compare are different
        return False


def leaves_of(tree):
    if isinstance(tree, dict):
        return [leaf for key in sorted(tree) for leaf in leaves_of(tree[key])]
    return [tree]


def is_traced(tree):
    return any(type(leaf).__module__.startswith("jax") for leaf in leaves_of(tree))


def on_device(tree):
    """The snapshot as JAX arrays, once: float leaves float64, integers kept integral."""
    import jax.numpy as jnp

    def cast(leaf):
        if isinstance(leaf, (bool, np.bool_)):
            return leaf
        if isinstance(leaf, (int, np.integer)):
            return jnp.asarray(leaf)
        try:
            array = np.asarray(leaf)
        except Exception:  # noqa: BLE001 - an object leaf stays as it is
            return leaf
        if array.dtype.kind == "f":
            return jnp.asarray(array, dtype=jnp.float64)
        return leaf

    memo = {}

    def walk_(node):
        if not isinstance(node, dict):
            return cast(node)
        if id(node) not in memo:
            memo[id(node)] = {}
            memo[id(node)].update({k: walk_(v) for k, v in node.items()})
        return memo[id(node)]

    return walk_(tree)


###############################################################################
# Internal machinery: derivatives and helpers
###############################################################################


def require_x64():
    import jax

    jax.config.update("jax_enable_x64", True)


def derivative(g, z, method):
    """``∂g/∂z`` by ``jax.jacfwd`` (``"auto"`` falls back to central differences when the function does not trace)."""
    try:
        import jax
        import jax.numpy as jnp

        jax.config.update("jax_enable_x64", True)
        point = jax.tree_util.tree_map(lambda v: jnp.asarray(v, dtype=jnp.float64), z)
        return jax.tree_util.tree_map(np.asarray, jax.jacfwd(g)(point))
    except Exception:
        if method == "jax":
            raise
    return central_difference(g, z, 1e-6)


def in_order_of(J, z):
    """A derivative over a tree with its keys in the tree's own order."""
    if isinstance(z, dict) and isinstance(J, dict):
        return {key: in_order_of(J[key], z[key]) for key in z if key in J}
    return J


def float_part(tree):
    """``(numbers, rest)``: the float leaves (``None`` elsewhere) and the other leaves (``None`` at the floats)."""
    if isinstance(tree, dict):
        pairs = {key: float_part(value) for key, value in tree.items()}
        return {k: v[0] for k, v in pairs.items()}, {k: v[1] for k, v in pairs.items()}
    is_float = np.asarray(tree).dtype.kind == "f" if not isinstance(tree, (str, type(None))) else False
    return (tree, None) if is_float else (None, tree)


def joined(numbers, rest):
    if isinstance(numbers, dict):
        return {key: joined(numbers[key], rest[key]) for key in numbers}
    return rest if numbers is None else numbers


def central_difference(g, z, eps):
    """``(g(z + ε eᵢ) − g(z − ε eᵢ)) / 2ε``, column by column."""
    if isinstance(z, dict):
        return {key: central_difference(lambda leaf, key=key: g({**z, key: leaf}), value, eps)
                for key, value in z.items()}
    if z is None:
        return None
    z = np.asarray(z, float)
    columns = []
    for i in range(z.size):
        e = np.zeros(z.size)
        e[i] = eps
        dz = e.reshape(z.shape)
        columns.append((np.asarray(g(z + dz)) - np.asarray(g(z - dz))) / (2.0 * eps))
    J = np.stack(columns, axis=-1) if columns else np.zeros((np.size(g(z)), 0))
    return J.reshape(np.shape(g(z)) + z.shape) if z.ndim != 1 else J


def slices_of(ports):
    slices, start = {}, 0
    for id, port in ports.items():
        slices[id] = slice(start, start + port.dim)
        start += port.dim
    return slices


def spliced(u, part, z):
    xp = array_module(u, z)
    return xp.concatenate([u[: part.start], xp.reshape(z, (-1,)), u[part.stop :]])


def is_box(sys):
    return hasattr(sys, "subsystems") and hasattr(sys, "connections")


def is_clocked(sys):
    return hasattr(sys, "source") and hasattr(sys, "sample_period") and hasattr(sys, "substeps")


def jax_available():
    try:
        import jax  # noqa: F401

        return True
    except ImportError:
        return False


def ceil_div(a, b):
    return int(math.ceil(a / b - 1e-9))
