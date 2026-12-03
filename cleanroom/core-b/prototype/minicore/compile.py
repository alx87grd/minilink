"""The compile: any system, leaf or diagram of any depth, to one flat pure function of ``(x, u, t, params)``."""

import copy

import numpy as np

from .diagram import DiagramSystem
from .system import array_module

###############################################################################
# Public API
###############################################################################


def compile_system(sys, backend="numpy"):
    """The system as pure functions ``f``, ``h`` and ``signals`` on the stacked ``x`` and ``u``."""
    return Compiled(sys, backend)


class Compiled:
    """The flat system: ``f(x, u, t, params)``, ``h(x, u, t, params)``, ``signals(...)``.

    ``params`` is a snapshot of the system's tree, the numbers a call uses when
    it passes none; a tree passed in is the complete tree at other numbers.
    """

    def __init__(self, sys, backend="numpy"):
        self.sys = sys
        self.backend = backend

        # The leaves, their state slices, and where each of their inputs comes from
        self.leaves = leaves_of(sys)
        state_slices = {leaf["path"]: leaf["x"] for leaf in self.leaves}
        input_slices = {name: port_slice(sys, name) for name in sys.inputs}
        for leaf in self.leaves:
            leaf["feeds"] = {p: concrete(s, state_slices, input_slices) for p, s in leaf["feeds"].items()}
        self.sources = {}
        for leaf in self.leaves:
            for port in leaf["sys"].inputs:
                self.sources[(leaf["path"], port)] = leaf["feeds"][port]

        # The order in which the outputs are evaluated, refused on an algebraic loop
        self.order = evaluation_order(self.leaves, self.sources)

        # The numbers, the nominal input, the dimensions
        self.params = copy.deepcopy(sys.params)
        self.u_nominal = np.array(sys.u_nominal, dtype=float)
        self.n = sys.n
        self.m = sys.m
        self.outputs = {k: concrete(v, state_slices, input_slices) for k, v in top_outputs(sys).items()}
        self.inputs_by_path = {
            path: [concrete(s, state_slices, input_slices) for s in feeds]
            for path, feeds in subsystem_inputs(sys).items()
        }

        if backend == "jax":
            import jax

            jax.config.update("jax_enable_x64", True)
            self.f = jax.jit(self.f)
            self.h = jax.jit(self.h)

    def f(self, x, u=None, t=0.0, params=None):
        params = self.params if params is None else params
        u = self.u_nominal if u is None else u
        xp = array_module(x, u) if self.backend == "numpy" else jax_numpy()
        x, u = xp.asarray(x), xp.asarray(u)

        values = self.signals_at(x, u, t, params, xp)

        dx = []
        for leaf in self.leaves:
            if leaf["sys"].n == 0:
                continue
            sys = leaf["sys"]
            x_leaf = x[leaf["x"]]
            u_leaf = gather(leaf, values, x, u, xp)
            dx.append(xp.reshape(xp.asarray(sys.f(x_leaf, u_leaf, t, at(params, leaf["path"])), dtype=float), (sys.n,)))

        return xp.concatenate(dx) if dx else xp.zeros(0)

    def h(self, x, u=None, t=0.0, params=None):
        params = self.params if params is None else params
        u = self.u_nominal if u is None else u
        xp = array_module(x, u) if self.backend == "numpy" else jax_numpy()
        x, u = xp.asarray(x), xp.asarray(u)

        values = self.signals_at(x, u, t, params, xp)
        # y: the "y" port, the system's measurement
        if "y" not in self.outputs:
            return xp.zeros(0)
        y = read(self.outputs["y"], values, x, u, xp)

        return y

    def output(self, name, x, u=None, t=0.0, params=None):
        params = self.params if params is None else params
        u = self.u_nominal if u is None else u
        xp = array_module(x, u) if self.backend == "numpy" else jax_numpy()
        x, u = xp.asarray(x), xp.asarray(u)

        values = self.signals_at(x, u, t, params, xp)

        return read(self.outputs[name], values, x, u, xp)

    def signals(self, x, u=None, t=0.0, params=None):
        """Every output of every leaf, ``"path:port"``, and every subsystem's stacked input, ``"path:u"``."""
        params = self.params if params is None else params
        u = self.u_nominal if u is None else u
        xp = array_module(x, u) if self.backend == "numpy" else jax_numpy()
        x, u = xp.asarray(x), xp.asarray(u)

        values = self.signals_at(x, u, t, params, xp)
        named = {f"{'/'.join(path)}:{port}": value for (path, port), value in values.items()}
        for path, feeds in self.inputs_by_path.items():
            pieces = [read(source, values, x, u, xp) for source in feeds]
            named[f"{'/'.join(path)}:u"] = xp.concatenate(pieces) if pieces else xp.zeros(0)

        return named

    def index(self):
        """``{path: state slice}`` of every subsystem, for ``traj.of(path)``."""
        return subsystem_state_slices(self.sys)

    ###########################################################################
    # Internal machinery
    ###########################################################################

    def signals_at(self, x, u, t, params, xp):
        """The leaves' outputs, in the order their feedthrough allows."""
        values = {}
        by_path = {leaf["path"]: leaf for leaf in self.leaves}
        for path, port in self.order:
            leaf = by_path[path]
            sys = leaf["sys"]
            out = sys.outputs[port]
            u_leaf = gather(leaf, values, x, u, xp, only=dependencies_of(sys, port))
            y = out.function(x[leaf["x"]], u_leaf, t, at(params, path))
            values[(path, port)] = xp.reshape(xp.asarray(y, dtype=float), (out.dim,))
        return values


def jacobian(compiled, of="f", wrt="x", x_bar=None, u_bar=None, t=0.0, method="auto"):
    """``∂f/∂x``, ``∂f/∂u``, ``∂f/∂(a port)`` or ``∂f/∂p`` at ``(x̄, ū)``: autodiff on JAX, central differences otherwise."""
    sys = compiled.sys
    x_bar = np.array(sys.x0 if x_bar is None else x_bar, dtype=float)
    u_bar = np.array(compiled.u_nominal if u_bar is None else u_bar, dtype=float)
    params = compiled.params
    fun = compiled.f if of == "f" else compiled.h
    use_jax = method in ("auto", "jax") and jax_available()
    if use_jax:
        x_bar, u_bar = as_jax(x_bar), as_jax(u_bar)

    # The variable and the map from it, (x, u, p) the rest held at the point
    if wrt == "x":
        z0, g = x_bar, lambda z: fun(z, u_bar, t, params)
    elif wrt == "params":
        z0, g = params, lambda p: fun(x_bar, u_bar, t, p)
    else:
        sl = slice(0, u_bar.size) if wrt == "u" else port_slice(sys, wrt)
        z0 = u_bar[sl]

        def g(z):
            xp = array_module(z)
            u = xp.concatenate([u_bar[: sl.start], z, u_bar[sl.stop :]])
            return fun(x_bar, u, t, params)

    if use_jax:
        import jax

        jax.config.update("jax_enable_x64", True)
        return np_tree(jax.jacfwd(g)(as_jax(z0)))
    return central_differences(g, z0)


###############################################################################
# Internal machinery: the flattening
###############################################################################


def leaves_of(sys):
    """Every leaf of the system with its path, its state slice and the source of each input."""
    leaves = []
    offset = [0]

    def walk(chain):
        diagram = chain[-1][0]
        for sub_id, sub in diagram.subsystems.items():
            if isinstance(sub, DiagramSystem):
                walk(chain + [(sub, sub_id)])
                continue
            path = path_of(chain) + (sub_id,)
            feeds = {port: resolve_feed(chain, sub_id, port) for port in sub.inputs}
            leaves.append({"path": path, "sys": sub, "x": slice(offset[0], offset[0] + sub.n), "feeds": feeds})
            offset[0] += sub.n

    if isinstance(sys, DiagramSystem):
        walk([(sys, None)])
    else:
        feeds = {port: ("u", port, None) for port in sys.inputs}
        leaves.append({"path": (), "sys": sys, "x": slice(0, sys.n), "feeds": feeds})
    return leaves


def resolve_feed(chain, dst_id, dst_port):
    """The source of an input: a leaf's output, a leaf's state, the top input ``u``, or a constant."""
    diagram = chain[-1][0]
    connection = diagram.connections.get((dst_id, dst_port))
    if connection is None:
        port = diagram.subsystems[dst_id].inputs[dst_port]
        return ("const", np.array(port.nominal_value, dtype=float), None)
    src_id, src_port, index = connection
    return indexed(resolve_source(chain, src_id, src_port), index)


def resolve_source(chain, src_id, src_port):
    diagram = chain[-1][0]
    if src_id == "input":
        if len(chain) == 1:
            return ("u", src_port, None)
        return resolve_feed(chain[:-1], chain[-1][1], src_port)

    sub = diagram.subsystems[src_id]
    if isinstance(sub, DiagramSystem):
        inner_id, inner_port, index = sub.output_sources[src_port]
        return indexed(resolve_source(chain + [(sub, src_id)], inner_id, inner_port), index)

    path = path_of(chain) + (src_id,)
    if src_port in sub.outputs:
        return ("out", (path, src_port), None)
    return ("state", path, None)


def indexed(source, index):
    if index is None:
        return source
    kind, key, own = source
    if kind == "const":
        return (kind, key[list(index)], None)
    composed = index if own is None else tuple(own[i] for i in index)
    return (kind, key, composed)


def evaluation_order(leaves, sources):
    """The outputs sorted so that each one's feedthrough inputs come first; refuse a cycle."""
    by_path = {leaf["path"]: leaf for leaf in leaves}
    order, done, visiting = [], set(), []

    def visit(node):
        if node in done:
            return
        if node in visiting:
            cycle = " → ".join(f"{'/'.join(p)}.{q}" for p, q in visiting[visiting.index(node) :])
            raise ValueError(f"algebraic loop: {cycle}")
        visiting.append(node)
        path, port = node
        sys = by_path[path]["sys"]
        for dep in dependencies_of(sys, port):
            kind, key, _ = sources[(path, dep)]
            if kind == "out":
                visit(key)
        visiting.pop()
        done.add(node)
        order.append(node)

    for leaf in leaves:
        for port in leaf["sys"].outputs:
            visit((leaf["path"], port))
    return order


def dependencies_of(sys, port):
    deps = sys.outputs[port].dependencies
    return tuple(sys.inputs) if deps == "all" else tuple(deps)


def gather(leaf, values, x, u, xp, only=None):
    """The leaf's stacked input: its feeds, or its ports' nominal values outside ``only``."""
    pieces = []
    for port_name, port in leaf["sys"].inputs.items():
        source = leaf["feeds"][port_name]
        if only is not None and port_name not in only:
            pieces.append(xp.asarray(port.nominal_value, dtype=float))
        else:
            pieces.append(read(source, values, x, u, xp))
    return xp.concatenate(pieces) if pieces else xp.zeros(0)


def read(source, values, x, u, xp):
    kind, key, index = source
    if kind == "const":
        value = xp.asarray(key, dtype=float)
    elif kind == "out":
        value = values[key]
    elif kind == "x":
        value = x[key]
    else:
        value = u[key]
    return value if index is None else value[np.array(index)]


def concrete(source, state_slices, input_slices):
    """A source with its slice of the stacked ``x`` or ``u`` in place of a path or a port name."""
    kind, key, index = source
    if kind == "state":
        return ("x", state_slices[key], index)
    if kind == "u":
        return ("u", input_slices[key], index)
    return source


def at(params, path):
    for key in path:
        params = params[key]
    return params


def path_of(chain):
    return tuple(sub_id for _, sub_id in chain[1:])


def top_outputs(sys):
    if isinstance(sys, DiagramSystem):
        chain = [(sys, None)]
        return {name: indexed(resolve_source(chain, *sys.output_sources[name][:2]), sys.output_sources[name][2]) for name in sys.outputs}
    return {name: ("out", ((), name), None) for name in sys.outputs}


def subsystem_inputs(sys):
    """The sources of the stacked input of every subsystem, leaf or diagram, by path."""
    if not isinstance(sys, DiagramSystem):
        return {(): [("u", port, None) for port in sys.inputs]}
    feeds = {}

    def walk(chain):
        diagram = chain[-1][0]
        for sub_id, sub in diagram.subsystems.items():
            path = path_of(chain) + (sub_id,)
            feeds[path] = [resolve_feed(chain, sub_id, port) for port in sub.inputs]
            if isinstance(sub, DiagramSystem):
                walk(chain + [(sub, sub_id)])

    walk([(sys, None)])
    return feeds


def subsystem_state_slices(sys):
    slices = {}

    def walk(diagram, prefix, offset):
        for sub_id, sub in diagram.subsystems.items():
            path = prefix + (sub_id,)
            slices["/".join(path)] = slice(offset, offset + sub.n)
            if isinstance(sub, DiagramSystem):
                walk(sub, path, offset)
            offset += sub.n

    if isinstance(sys, DiagramSystem):
        walk(sys, (), 0)
    return slices


###############################################################################
# Internal machinery: the backends and the differences
###############################################################################


def jax_numpy():
    import jax.numpy as jnp

    return jnp


def jax_available():
    try:
        import jax  # noqa: F401
    except ImportError:
        return False
    return True


def as_jax(tree):
    import jax

    jax.config.update("jax_enable_x64", True)
    return jax.tree_util.tree_map(lambda v: jax.numpy.asarray(v, dtype=float), tree)


def np_tree(tree):
    import jax

    return jax.tree_util.tree_map(np.asarray, tree)


def central_differences(g, z0, eps=1e-6):
    z0 = np.asarray(z0, dtype=float)
    columns = []
    for i in range(z0.size):
        dz = np.zeros(z0.size)
        dz[i] = eps
        columns.append((np.asarray(g(z0 + dz)) - np.asarray(g(z0 - dz))) / (2 * eps))
    return np.stack(columns, axis=1)


def port_slice(sys, name):
    i = 0
    for port_name, port in sys.inputs.items():
        if port_name == name:
            return slice(i, i + port.dim)
        i += port.dim
    raise KeyError(name)
