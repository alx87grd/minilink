"""
The compiled evaluators' base: the backend picked at construction, the parameters compiled in, the family runs.

Two evaluators build on it, the flow evaluator (a continuous leaf, a static
block, a flow diagram) and the step evaluator (a step leaf, a tick diagram, a
sampled diagram). Every method is one body taking ``params=None`` (``None``
reads the parameters compiled in), written once on the array module; on JAX
each is compiled once (:func:`~minilink.core.compile.evaluators.compiled.compiled`).
"""

from __future__ import annotations

import copy
import functools
import time
from dataclasses import dataclass

import numpy as np

from minilink.core.backends import (
    BACKEND_JAX,
    ensure_jax_x64,
    require_jax,
    require_jax_numpy,
)
from minilink.core.compile.evaluators.jacobian import JacobianMixin
from minilink.core.compile.plan import (
    EXTERNAL_INPUT,
    INTERNAL_SIGNAL,
    NOMINAL,
)
from minilink.core.params import (
    ParamTree,
    canonical_tree,
    flat_leaves,
    flatten,
    held_twice,
    is_tracer,
    lookup,
    map_leaves,
    require_held_once,
    tree_digest,
)

# Above this many numbers a frozen leaf is passed as an argument, not baked into the executable
LARGE_LEAF = 1_000


###############################################################################
# Public API
###############################################################################


class Evaluator(JacobianMixin):
    """
    A compiled system: its sizes, its backend, its nominal input and its boundary ``outputs``.

    ``backend`` is ``"numpy"`` or ``"jax"``; on JAX the constructor binds
    ``jax`` and ``jnp`` and starts the compiled forms empty, so JAX is imported
    only by a JAX evaluator.
    """

    # The compiled methods this evaluator does not have (a static block's evolution)
    absent = ()

    def __init__(self, n, m, p, backend, u_nominal):
        self.n = int(n)
        self.m = int(m)
        self.p = int(p)
        self.backend = backend
        self.compiled_forms = {}
        self.host_calls = {}

        # The array module: NumPy, or JAX imported here and only here, under the
        # float64 policy applied again for every evaluator
        if backend == BACKEND_JAX:
            ensure_jax_x64()
            self.jax = require_jax()
            self.jnp = require_jax_numpy()
            self.xp = self.jnp
        else:
            self.jax = None
            self.jnp = None
            self.xp = np
        self._u_nominal = self.xp.array(np.asarray(u_nominal, dtype=float))
        self._frozen_params = None
        self.params_reader = None
        self.frozen_on_device = None
        self.frozen_large = None

    @property
    def params(self):
        """
        The parameters taken at compile, a copy: ``params=None`` runs on them.

        A tool's snapshot never changes after its build (its frozen form compiled
        them as constants), so reading it gives a fresh copy, the tree a call at
        other numbers edits: ``p = ev.params; p["m"] = 2.0; ev.f(x, u, 0.0, p)``.
        """
        return copy.deepcopy(self._frozen_params)

    def call_params(self):
        """``None`` when the system's parameters still equal the compiled ones (the frozen form), else the live tree."""
        live = self.params_reader()
        if tree_digest(live) == tree_digest(self._frozen_params):
            return None

        return live

    def call_tree(self, params):
        """What a compiled method receives for ``params``: the frozen form, or a tree in its compiled types.

        ``None`` stays ``None`` (the compiled values constants of the trace), unless
        a leaf is large (network weights), where the frozen tree is passed as an
        argument instead, so the executable carries no copy. A tree is made the
        compiled dtypes and shapes, so every value of every number type is one
        trace, and passed as it is: no cache and no digest per call (a caller who
        repeats a value holds it on the device, ``jax.device_put(tree)``).
        """
        frozen = self._frozen_params
        if params is None:
            # The compiled tree never changes: whether it holds a large leaf is read once
            if self.frozen_large is None:
                self.frozen_large = has_large_leaf(frozen)
            if not self.frozen_large:
                return None
            # The compiled tree never changes: on the device once (put inside an
            # outer trace, the result is traced: returned, not kept)
            if self.frozen_on_device is not None:
                return self.frozen_on_device
            on_device = self.jax.device_put(frozen)
            if not any(is_tracer(leaf) for leaf in flat_leaves(on_device)):
                self.frozen_on_device = on_device
            return on_device

        # The tree checked, in its compiled types, passed as the traced argument: a host
        # leaf is transferred by the call, a device leaf in its types is passed as is
        self.require_parts_once(params)

        return canonical_tree(params, frozen)

    @property
    def nominal_input(self):
        """The input held when none is given: every port at its nominal value."""
        return self._u_nominal

    def indices(self, n):
        """The step indices ``0 … n − 1``: Python integers on NumPy, an array on JAX."""
        return range(n) if self.xp is np else self.jnp.arange(n)

    def outputs(self, x, u, t=0.0, params=None) -> dict:
        """Every boundary output port at ``(x, u, t)``; ``params=None`` reads the compiled ones."""
        raise NotImplementedError

    def h(self, x, u=None, t=0.0, params=None):
        """
        The output map ``y = h(x, u, t; p)``: the ``"y"`` port, as ``sys.h``; empty when there is none.

        ``u=None`` holds the nominal input; on a discrete evaluator ``t`` is
        the tick ``k``. The other ports are :meth:`outputs`'.
        """
        xp = self.xp
        u = self.nominal_input if u is None else u

        # Every output port at (x, u, t), then the y port among them
        outputs = self.outputs(x, u, t, params)
        if "y" not in outputs:
            return xp.zeros(0)
        y = outputs["y"]

        return y

    ###########################################################################
    # Internal machinery
    ###########################################################################

    @functools.cached_property
    def pairs_held_twice(self) -> list:
        """The pairs of paths at which the compiled tree holds one dict (:func:`~minilink.core.params.held_twice`): the compiled tree is frozen, so they are read once."""
        return held_twice(self._frozen_params)

    def require_parts_once(self, params):
        """Refuse a tree given to a verb that holds as two dicts a part the compiled tree holds once (``None`` passes)."""
        if params is not None and self.pairs_held_twice:
            require_held_once(params, self.pairs_held_twice)

    def batched_rollout(self, run, x0s, u_sequences, n_steps, params, *shared, tag=()):
        """``run(x0, u, p, *shared)`` over a family in one jitted ``jax.vmap`` (JAX).

        The family is the starts ``x0s`` ``(B, n)``, the inputs (the nominal one
        for ``n_steps``, one ``(N, m)`` sequence shared, or ``(B, N, m)``) and the
        parameter leaves with one more dimension than the compiled value; the
        ``shared`` arguments are the same for every member. ``tag`` names what
        ``run`` closes over (a solver), so each keeps its own compiled form.
        """
        require_jax_evaluator(self, "rollout_batch")
        jax = self.jax
        x0s, batch, u_seq, u_axis = self.family_inputs_of(
            self.jnp, x0s, u_sequences, n_steps
        )
        shared_axes = (None,) * len(shared)

        # One jitted vmap per (input layout, family layout): repeated sweeps
        # with the same shapes reuse the compiled rollout instead of re-tracing.
        cache = self.compiled_forms.setdefault("rollout_batch", {})
        if params is None:
            key = (tag, u_axis, None)
            fn = cache.get(key)
            if fn is None:
                fn = jax.jit(
                    jax.vmap(
                        lambda x0, u, *rest: run(x0, u, None, *rest),
                        in_axes=(0, u_axis, *shared_axes),
                    )
                )
                cache[key] = fn
            return fn(x0s, u_seq, *shared)
        # A ParamTree, as the axes tree map_leaves builds: in_axes matches its type
        if not isinstance(params, ParamTree):
            params = ParamTree(params)
        axes = batch_axes_of(params, self._frozen_params)
        leaves, treedef = jax.tree_util.tree_flatten(axes, is_leaf=lambda a: a is None)
        key = (tag, u_axis, str(treedef), tuple(leaves))
        fn = cache.get(key)
        if fn is None:
            fn = jax.jit(
                jax.vmap(
                    lambda x0, u, p, *rest: run(x0, u, p, *rest),
                    in_axes=(0, u_axis, axes, *shared_axes),
                )
            )
            cache[key] = fn
        return fn(x0s, u_seq, params, *shared)

    def looped_rollout(self, run, x0s, u_sequences, n_steps, params, *shared):
        """``run(x0, u, p, *shared)`` over a family, one member after another (NumPy).

        The family is the one :meth:`batched_rollout` maps; returns ``(B, N + 1, n)``.
        """
        x0s, batch, u_seq, u_axis = self.family_inputs_of(np, x0s, u_sequences, n_steps)
        require_family_size(params, self._frozen_params, batch)

        runs = [
            run(
                x0s[i],
                u_seq if u_axis is None else u_seq[i],
                member_params(params, self._frozen_params, i),
                *shared,
            )
            for i in range(batch)
        ]

        return np.stack(runs, axis=0)

    def family_inputs_of(self, xp, x0s, u_sequences, n_steps):
        """``(x0s, B, u_seq, u_axis)``: the starts, their number, the inputs (the nominal one held for ``n_steps``) and the axis that carries one sequence per member (``None``: shared)."""
        x0s = xp.asarray(x0s, dtype=float)
        if x0s.ndim != 2 or x0s.shape[1] != self.n:
            raise ValueError(f"x0s must have shape (B, {self.n}); got {x0s.shape}")
        batch = int(x0s.shape[0])

        if u_sequences is None:
            if n_steps is None:
                raise ValueError("n_steps is required when u_sequences is None")
            u_seq = xp.broadcast_to(
                xp.asarray(self._u_nominal, dtype=float), (int(n_steps), self.m)
            )
            return x0s, batch, u_seq, None

        u_seq = xp.asarray(u_sequences, dtype=float)
        if u_seq.ndim == 2:
            u_axis = None
        elif u_seq.ndim == 3 and u_seq.shape[0] == batch:
            u_axis = 0
        else:
            raise ValueError(
                f"u_sequences must have shape (N, {self.m}) or "
                f"({batch}, N, {self.m}); got {u_seq.shape}"
            )
        if n_steps is not None and u_seq.shape[-2] != int(n_steps):
            raise ValueError("n_steps disagrees with u_sequences")

        return x0s, batch, u_seq, u_axis


@dataclass(frozen=True)
class Layout:
    """
    The read-only layout of a compiled system, by path (a block's keys in the nested diagram).

    ``state`` maps a block's path to its slice of the state ``x`` (a leaf is
    the path ``()``); ``outputs`` maps ``(path, port)`` to its slice of the
    signal buffer (:meth:`signals`); ``plant`` is the path of the loop's plant,
    the block a running cost reads (``None`` with none); ``divisors`` maps a
    block's path to its divisor on the base clock (1 off a clock).
    """

    state: dict
    outputs: dict
    plant: tuple | None
    divisors: dict


def signals_by_name(signals, layout) -> dict:
    """Every block output of one signal buffer, keyed ``"path/block:port"`` (a top-level block ``"block:port"``)."""
    return {
        f"{'/'.join(path)}:{port_id}": signals[sl]
        for (path, port_id), sl in layout.outputs.items()
    }


def require_held_run(hold, record):
    """Refuse a running cost on a run with a linear input or a record: the cost run holds its input and records nothing."""
    if hold != "zoh" or record:
        raise ValueError(
            "running_cost= integrates the cost over a held input and records "
            "nothing: give hold='zoh' and no record"
        )


def require_plant_path(path):
    """Refuse a running cost on a system with no plant: the cost reads the plant's state and input."""
    if path is None:
        raise ValueError(
            "running_cost= reads the plant's state and input: the diagram has no "
            "block 'plant'"
        )


def require_plant_block(evaluator, sys_id):
    """Refuse a running cost on a block other than the loop's plant."""
    plant = evaluator.layout.plant
    if plant is None or (plant and plant != (sys_id,)):
        raise ValueError(
            f"the running cost is the plant's; {sys_id!r} is not the loop's plant"
        )


def subsystems_params(diagram, frozen):
    """A diagram's parameters now, by the block ids its compiled tree holds."""
    return ParamTree({sys_id: diagram.subsystems[sys_id].params for sys_id in frozen})


def compiled_tree(plan, ops):
    """
    The compiled tree of a diagram: each block's numbers as compiled (``plan.params``), the blocks of ``ops`` first, in their order, then the others (a sink).

    Every entry is a dict of the plan's one snapshot, so a part two blocks
    hold is one dict.
    """
    ids = dict.fromkeys([op.sys_id for op in ops if op.sys_id] + list(plan.params))

    return ParamTree({sys_id: plan.params[sys_id] for sys_id in ids})


def has_large_leaf(tree) -> bool:
    """Whether a leaf of ``tree`` holds more than :data:`LARGE_LEAF` numbers (network weights)."""
    return any(
        np.size(leaf) > LARGE_LEAF for leaf in flat_leaves(tree) if leaf is not None
    )


def outputs_from_ports(system, x, u, t, params) -> dict:
    """Evaluate every output port on ``system``."""
    return {
        port_id: port.compute(x, u, t, params)
        for port_id, port in system.outputs.items()
    }


def gather_u(gather_sources, u_dim, signals, u, xp=np, dtype=float):
    """
    A block's local input from the compiled gather plan: its sources, concatenated.

    Each source is ``(kind, where, dim)``: an internal signal (``where`` a slice
    of the signal buffer), a nominal value, or the diagram's boundary input
    (``where`` a slice of ``u``).
    """
    if u_dim == 0:
        return xp.zeros(0, dtype=dtype)

    # NumPy: the pieces written into one buffer (the per-step hot path of a host loop)
    if xp is np:
        return gathered_on_host(gather_sources, u_dim, signals, u, dtype)

    pieces = []
    for kind, where, dim in gather_sources:
        if kind == INTERNAL_SIGNAL:
            pieces.append(signals[where])
        elif kind == NOMINAL:
            pieces.append(xp.asarray(where, dtype=dtype))
        elif kind == EXTERNAL_INPUT:
            pieces.append(xp.asarray(u[where], dtype=dtype))
        else:
            raise RuntimeError(f"Unknown source_type={kind}")

    return xp.concatenate(pieces, axis=0)


def gathered_on_host(gather_sources, u_dim, signals, u, dtype):
    """:func:`gather_u` on NumPy: each source written into its rows of one buffer."""
    local_u = np.empty(u_dim, dtype=dtype)
    start = 0
    for kind, where, dim in gather_sources:
        stop = start + dim
        if kind == INTERNAL_SIGNAL:
            local_u[start:stop] = signals[where]
        elif kind == NOMINAL:
            local_u[start:stop] = where
        elif kind == EXTERNAL_INPUT:
            local_u[start:stop] = u[where]
        else:
            raise RuntimeError(f"Unknown source_type={kind}")
        start = stop

    return local_u


def assigned(xp, buffer, where, value):
    """``buffer`` with ``buffer[where] = value``: in place on NumPy, a new array on JAX."""
    if xp is np:
        buffer[where] = value
        return buffer

    return buffer.at[where].set(value)


def added(xp, buffer, where, value):
    """``buffer`` with ``value`` added at ``where``: in place on NumPy, a new array on JAX."""
    if xp is np:
        buffer[where] += value
        return buffer

    return buffer.at[where].add(value)


def batch_axes_of(params, reference):
    """
    ``in_axes`` for ``params``: 0 on family leaves, ``None`` on shared ones.

    A leaf is a family when it has one more dimension than the value at the
    same path of ``reference``, the tree of one run; a ``None`` there (a seed at
    its mean) is a scalar.
    """
    return map_leaves(
        lambda leaf, own: 0 if np.ndim(leaf) == np.ndim(own) + 1 else None,
        params,
        reference,
    )


def member_params(params, reference, index):
    """Member ``index`` of a parameter family: each leaf with the family axis (:func:`batch_axes_of`) indexed, the others shared."""
    if params is None:
        return None
    axes = batch_axes_of(params, reference)

    return map_leaves(lambda leaf, axis: member_leaf(leaf, axis, index), params, axes)


def member_leaf(leaf, axis, index):
    """One leaf of member ``index``: indexed when it carries the family axis, else shared."""
    if axis is None:
        return leaf
    if isinstance(leaf, (list, tuple)):
        return np.asarray(leaf)[index]

    return leaf[index]


def require_family_size(params, reference, batch):
    """Refuse a parameter family whose leading axis is not the batch's size ``B``."""
    if params is None:
        return
    for path, axis in flatten(batch_axes_of(params, reference)):
        size = None if axis is None else np.shape(lookup(params, path))[0]
        if size not in (None, batch):
            raise ValueError(
                f"a parameter family has leading axis {size}; the batch has {batch} starts"
            )


def require_jax_evaluator(evaluator, verb):
    """Refuse a JAX-only verb on a NumPy evaluator."""
    if evaluator.backend != BACKEND_JAX:
        raise TypeError(f"{verb} needs a JAX evaluator: compile(backend='jax')")


class NotTraceableError(RuntimeError):
    """A block function that JAX cannot trace: the verdict on which an automatic backend falls back to NumPy."""


def require_jax_traceable(func, label, dummy_x, dummy_u, dummy_t, params, jax):
    """Refuse a block function that does not trace (``jax.make_jaxpr``), with a :class:`NotTraceableError`."""
    try:
        jax.make_jaxpr(lambda x, u, t: func(x, u, t, params))(dummy_x, dummy_u, dummy_t)
    except Exception as e:
        raise NotTraceableError(
            f"\n\nBlock '{label}' is not JAX-traceable.\n"
            f"Its f()/h() likely performs in-place array mutation "
            f"(e.g., x[0] = ...)\n"
            f"or uses Python control flow on traced values "
            f"(e.g., if t < threshold).\n"
            f"Rewrite in purely functional style or use backend='numpy'.\n"
            f"Original JAX error: {e}"
        ) from e


def check_leaf_traces(evaluator, system, evolution, dummy_t, verbose):
    """Refuse a system whose evolution (``f`` or ``step``) or an output port does not trace."""
    jax, jnp = evaluator.jax, evaluator.jnp
    if verbose:
        t0 = time.perf_counter()
        print(
            f"[compile] Checking JAX compatibility of '{system.name}'...",
            end="",
            flush=True,
        )

    dummy_x = jnp.zeros(system.n)
    dummy_u = jnp.zeros(system.m)
    params = system.params
    if evolution is not None:
        require_jax_traceable(
            evolution, system.name, dummy_x, dummy_u, dummy_t, params, jax
        )
    for port_id, port in system.outputs.items():
        label = f"{system.name}:{port_id}"
        require_jax_traceable(
            port.compute, label, dummy_x, dummy_u, dummy_t, params, jax
        )

    if verbose:
        print(f"  ({time.perf_counter() - t0:.3f}s)")
