"""
Jacobians of compiled evaluators — ``evaluator.jacobian(of, wrt, x, u, t, params)``.

``of`` names what is differentiated: ``"f"`` (continuous evolution),
``"step"`` (discrete evolution), a boundary output port id, or on a diagram
the wire ``"block:port"`` leaving a subsystem output port. ``wrt`` names the
variable: ``"x"`` (state), ``"u"`` (every input stacked), an input port id,
``"t"`` (time), ``"params"`` (the parameter dict), or a diagram wire, which
means an additive perturbation of that signal.

The mixin resolves the two names once and hands a *probe*
``(x, u, t, params, delta) -> vector`` to the backend, which builds the
Jacobian as a function with the signature of the evaluator's methods:
``(x, u, t, params)`` on continuous and static evaluators, ``(x, u, k, params)``
on step evaluators. The evaluator keeps each built derivative by ``(of, wrt)``
and evaluates it at the point given, so the public method returns the array,
as ``sys.jacobian`` does. JAX evaluators run ``jax.jacfwd`` eagerly on the
uncompiled body; NumPy evaluators use central finite differences.
"""

from __future__ import annotations

import numpy as np

from minilink.core.params import flatten, number_of, set_leaf, with_leaf

###############################################################################
# Public API
###############################################################################


class JacobianMixin:
    """Name resolution shared by every evaluator, and the Jacobian on its backend."""

    def jacobian(self, of, wrt, x, u, t=0.0, params=None, *, eps=None):
        """Return ``d(of)/d(wrt)`` at ``(x, u, t, params)``, an array.

        ``J`` has shape ``(dim(of), dim(wrt))``; ``wrt="t"`` gives ``(dim(of),)``
        and ``wrt="params"`` a dict shaped like ``params`` whose leaves are
        ``(dim(of), *leaf.shape)`` (integer and boolean leaves are skipped).
        ``t`` is the tick ``k`` on a step evaluator; ``params=None`` reads the
        compiled parameters; ``eps`` is the central-difference step on NumPy
        evaluators (``None``: ``1e-6``). The derivative is built once per
        ``(of, wrt)`` and kept, so a loop takes the method as its function,
        ``partial(ev.jacobian, "f", "x")``.
        """
        if params is None:
            params = self.call_params()
        self.require_parts_once(params)

        # The central-difference step (a JAX evaluator differentiates exactly)
        eps = 1e-6 if eps is None else float(eps)
        key = (of, wrt, eps)
        jac = self.jacobians.get(key)
        if jac is None:
            target = self.jacobian_target_of(of)
            variable = self.jacobian_variable_of(wrt)
            jac = self.build_jacobian(target, variable, eps)
            self.jacobians[key] = jac

        J = jac(x, u, t, params)

        return J

    def build_jacobian(self, target, variable, eps):
        """The Jacobian callable: ``jax.jacfwd`` on JAX, central differences on NumPy."""
        if self.backend == "jax":
            return forward_mode_jacobian(self, target, variable, eps)

        return finite_difference_jacobian(self, target, variable, eps)

    # The layout each evaluator's constructor registers

    def init_jacobians(self, system, kind, *, state_fn, outputs_fn, plan=None):
        """Record the port layout the resolver needs.

        ``kind`` is ``"dynamic"``, ``"static"`` or ``"step"``; ``state_fn`` is
        the evolution (``f`` / ``step``, taking ``params``, or ``None``) and
        ``outputs_fn`` the parametric output map returning a dict by port id.
        Diagrams pass their execution ``plan`` so wires become addressable.
        """
        self.jacobians = {}  # The built derivatives, by (of, wrt, eps)
        self._jac_kind = kind
        self._jac_state_fn = state_fn
        self._jac_outputs_fn = outputs_fn
        self._jac_input_slices = {
            port_id: system.get_input_port_slice(port_id) for port_id in system.inputs
        }
        if plan is None:
            self._jac_output_ids = tuple(system.outputs)
            self._jac_wires = {}
        else:
            self._jac_output_ids = tuple(plan.external_output_slices)
            self._jac_wires = {
                f"{sys_id}:{port_id}": sl
                for (sys_id, port_id), sl in plan.output_slices.items()
            }

    # The two names resolved

    def jacobian_target_of(self, of):
        """What ``of`` names: ``("state", None)``, ``("port", port_id)`` or ``("wire", slice)``."""
        kind = self._jac_kind
        evolution = {"dynamic": "f", "step": "step"}.get(kind)
        if evolution is not None and of == evolution:
            if of in self._jac_output_ids:
                raise ValueError(
                    f"of={of!r} is ambiguous: an output port is also named {of!r}; "
                    "rename the port"
                )
            return ("state", None)
        if isinstance(of, str) and of in self._jac_output_ids:
            return ("port", of)
        if isinstance(of, str) and ":" in of:
            return ("wire", self.wire_slice_of(of))
        choices = [repr(evolution)] if evolution else []
        choices += [repr(port_id) for port_id in self._jac_output_ids]
        if self._jac_wires:
            choices.append("a wire 'block:port'")
        raise ValueError(
            f"of must be {' or '.join(choices) or 'an output port (none declared)'}; "
            f"got {of!r}"
        )

    def jacobian_variable_of(self, wrt):
        """What ``wrt`` names: ``("x", None)``, ``("u", rows)`` (``None``: every input), ``("t", None)``, ``("params", None)`` or ``("wire", slice)``."""
        inputs = self._jac_input_slices
        has_state = self.n > 0
        if wrt == "x":
            if has_state and "x" in inputs:
                raise ValueError(
                    "wrt='x' is ambiguous: an input port is also named 'x'; "
                    "rename the port"
                )
            if has_state:
                return ("x", None)
            if "x" in inputs:
                return ("u", inputs["x"])
            raise ValueError("wrt='x': this system has no state")
        if wrt == "u":
            if not inputs:
                raise ValueError("wrt='u': this system has no input port")
            return ("u", None)
        if wrt in ("t", "params"):
            if wrt in inputs:
                raise ValueError(
                    f"wrt={wrt!r} is ambiguous: an input port is also named {wrt!r}; "
                    "rename the port"
                )
            if wrt == "t" and self._jac_kind == "step":
                raise ValueError(
                    "wrt='t' is not defined on a step system (k is an integer)"
                )
            return (wrt, None)
        if isinstance(wrt, str) and wrt in inputs:
            return ("u", inputs[wrt])
        if isinstance(wrt, str) and ":" in wrt:
            return ("wire", self.wire_slice_of(wrt))
        choices = ["'x'"] if has_state else []
        choices += ["'u'", "'t'" if self._jac_kind != "step" else None, "'params'"]
        choices += [repr(port_id) for port_id in inputs]
        if self._jac_wires:
            choices.append("a wire 'block:port'")
        choices = list(dict.fromkeys(c for c in choices if c))
        raise ValueError(f"wrt must be {' or '.join(choices)}; got {wrt!r}")

    def wire_slice_of(self, name):
        """The signal buffer's slice of the diagram wire ``"block:port"``."""
        if not self._jac_wires:
            raise ValueError(
                f"{name!r} names a diagram wire but this system is not a diagram"
            )
        try:
            return self._jac_wires[name]
        except KeyError:
            available = ", ".join(repr(key) for key in self._jac_wires)
            raise ValueError(f"Unknown wire {name!r}; available: {available}") from None

    # The probe of a leaf; a diagram's evaluator overrides it

    def probe_of(self, target, wire=None):
        """Return ``probe(x, u, t, params, delta) -> flat vector`` for ``target``."""
        kind, key = target
        if kind == "state":
            evolution = self._jac_state_fn

            def probe(x, u, t, params, delta):
                return flat_vector(evolution(x, u, t, params))

            return probe
        outputs = self._jac_outputs_fn

        def probe(x, u, t, params, delta):
            return flat_vector(outputs(x, u, t, params)[key])

        return probe


# The two builders


def finite_difference_jacobian(evaluator, target, variable, eps):
    """The Jacobian by central finite differences on the body (NumPy)."""
    wire = variable[1] if variable[0] == "wire" else None
    probe = evaluator.probe_of(target, wire)
    vkind, vsel = variable
    wire_dim = slice_dim(wire)
    require_params = evaluator.require_params

    def jac(x, u, t, params):
        require_params(params)
        x = np.asarray(x, dtype=float).reshape(-1)
        u = np.asarray(u, dtype=float).reshape(-1)
        zero = np.zeros(wire_dim)
        if vkind == "x":
            return central_difference(lambda z: probe(z, u, t, params, zero), x, eps)
        if vkind == "u" and vsel is None:
            return central_difference(lambda z: probe(x, z, t, params, zero), u, eps)
        if vkind == "u":

            def embedded(z):
                full = u.copy()
                full[vsel] = z
                return probe(x, full, t, params, zero)

            return central_difference(embedded, u[vsel], eps)
        if vkind == "wire":
            return central_difference(lambda z: probe(x, u, t, params, z), zero, eps)
        if vkind == "t":
            t = float(t)
            plus = probe(x, u, t + eps, params, zero)
            minus = probe(x, u, t - eps, params, zero)
            # ∂g/∂t ≈ (g(t + ε) − g(t − ε)) / 2ε
            dg_dt = (plus - minus) / (2.0 * eps)
            return dg_dt
        # params: one column per element of every float leaf
        result = {}
        for path, leaf in float_leaves_of(params):
            leaf = np.asarray(leaf, dtype=float)

            def perturbed(z, path=path, leaf=leaf):
                value = z.reshape(leaf.shape) if leaf.shape else float(z[0])
                return probe(x, u, t, with_leaf(params, path, value), zero)

            columns = central_difference(perturbed, leaf.reshape(-1), eps)
            set_leaf(result, path, columns.reshape(columns.shape[0], *leaf.shape))
        return result

    return jac


def forward_mode_jacobian(evaluator, target, variable, eps):
    """
    The Jacobian by ``jax.jacfwd`` on the uncompiled body, evaluated eagerly (JAX).

    The returned callable is not jitted: ``params`` stay concrete Python
    values, so blocks that build constant matrices from them (``np.array``
    in an ``A(t, params)``) differentiate exactly with respect to ``x``,
    ``u``, ``t`` and wires, and nothing recompiles when a parameter changes.
    Wrap the callable in ``jax.jit`` yourself for hot loops over a block
    written with ``xp = array_module(...)`` all the way through.
    """
    jax = evaluator.jax
    jnp = evaluator.jnp
    wire = variable[1] if variable[0] == "wire" else None
    probe = evaluator.probe_of(target, wire)
    vkind, vsel = variable
    wire_dim = slice_dim(wire)
    continuous = evaluator._jac_kind != "step"
    require_params = evaluator.require_params

    def jac(x, u, t, params):
        x = jnp.asarray(x, dtype=float).reshape(-1)
        u = jnp.asarray(u, dtype=float).reshape(-1)
        if continuous:
            t = jnp.asarray(t, dtype=float)
        zero = jnp.zeros(wire_dim)
        if vkind == "x":
            return jax.jacfwd(lambda z: probe(z, u, t, params, zero))(x)
        if vkind == "u" and vsel is None:
            return jax.jacfwd(lambda z: probe(x, z, t, params, zero))(u)
        if vkind == "u":
            return jax.jacfwd(lambda z: probe(x, u.at[vsel].set(z), t, params, zero))(
                u[vsel]
            )
        if vkind == "wire":
            return jax.jacfwd(lambda z: probe(x, u, t, params, z))(zero)
        if vkind == "t":
            return jax.jacfwd(lambda z: probe(x, u, z, params, zero))(t)
        # params: differentiate each float number once (a part held at two paths is one
        # dict), keep the rest fixed; its block is read at every path that reaches it
        numbers = {}
        for path, leaf in float_leaves_of(params):
            leaf_and_paths = numbers.setdefault(number_of(params, path), (leaf, []))
            leaf_and_paths[1].append(path)
        values = [jnp.asarray(leaf, dtype=float) for leaf, _ in numbers.values()]

        def with_leaves(new_values):
            tree = params
            for (_, paths), value in zip(numbers.values(), new_values):
                tree = with_leaf(tree, paths[0], value)
            return probe(x, u, t, tree, zero)

        blocks = jax.jacfwd(with_leaves)(values)
        result = {}
        for (_, paths), block in zip(numbers.values(), blocks):
            for path in paths:
                set_leaf(result, path, block)
        return result

    def call(x, u, t, params):
        require_params(params)
        return jac(x, u, t, params)

    return call


###############################################################################
# Internal machinery
###############################################################################


def central_difference(g, z, eps):
    """Central-difference Jacobian of ``g`` at ``z``: column ``i`` is ``dg/dz_i``."""
    z = np.asarray(z, dtype=float).reshape(-1)
    n = z.size
    columns = []
    for i in range(n):
        dz = np.zeros(n)
        dz[i] = eps
        plus = np.asarray(g(z + dz), dtype=float).reshape(-1)
        minus = np.asarray(g(z - dz), dtype=float).reshape(-1)
        # ∂g/∂zᵢ ≈ (g(z + ε eᵢ) − g(z − ε eᵢ)) / 2ε
        dg_dzi = (plus - minus) / (2.0 * eps)
        columns.append(dg_dzi)
    if not columns:  # nothing to perturb: only the row count is needed
        return np.zeros((np.asarray(g(z), dtype=float).reshape(-1).size, 0))
    return np.column_stack(columns)


def float_leaves_of(params):
    """``(path, leaf)`` pairs of the float leaves; raise when there is nothing to differentiate."""
    leaves = [(path, leaf) for path, leaf in flatten(params) if is_float_leaf(leaf)]
    if not leaves:
        raise ValueError(
            f"wrt='params' needs a params dict with float leaves; got {params!r}"
        )
    return leaves


def is_float_leaf(leaf):
    """Whether a parameter leaf holds floats (a bool or an int does not)."""
    dtype = getattr(leaf, "dtype", None)
    if dtype is not None:
        return np.issubdtype(np.dtype(dtype), np.floating)
    if isinstance(leaf, bool):
        return False
    if isinstance(leaf, (int, float)):
        return isinstance(leaf, float)
    return np.issubdtype(np.asarray(leaf).dtype, np.floating)


def flat_vector(value):
    """Flatten NumPy or JAX arrays alike (no host copy for tracers)."""
    if hasattr(value, "reshape"):
        return value.reshape(-1)
    return np.asarray(value, dtype=float).reshape(-1)


def slice_dim(sl):
    """The length of a slice; 0 for ``None`` (no wire)."""
    return 0 if sl is None else sl.stop - sl.start
