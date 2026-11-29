"""
The compiled evaluator's base: one class per system kind, the backend picked at construction.

Every method is one body taking ``params=None`` (``None`` reads the parameters
compiled in), written once on the array module; on JAX each is compiled once
(:func:`~minilink.core.compile.evaluators.compiled.compiled`). The step model
of a continuous evaluator (``step``, ``rollout``, ``rollout_batch``) lives here.
"""

from __future__ import annotations

import copy

import numpy as np

from minilink.core.backends import (
    BACKEND_JAX,
    ensure_jax_x64,
    require_jax,
    require_jax_numpy,
)
from minilink.core.compile.evaluators.compiled import compiled
from minilink.core.compile.evaluators.jacobian import JacobianMixin
from minilink.core.compile.evaluators.stepping import (
    held_inputs,
    iterate,
    require_step_knobs,
    step_body,
)
from minilink.core.compile.plan import (
    EXTERNAL_INPUT,
    INTERNAL_SIGNAL,
    NOMINAL,
)
from minilink.core.params import (
    ParamTree,
    canonical_tree,
    flat_leaves,
    held_twice,
    is_tracer,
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

    def __init__(self, n, m, p, backend, u_nominal):
        self.n = int(n)
        self.m = int(m)
        self.p = int(p)
        self.backend = backend
        self.compiled_forms = {}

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
        self.held_twice_pairs = None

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

    def held_twice(self) -> list:
        """The pairs of paths at which the compiled tree holds one dict (:func:`~minilink.core.params.held_twice`), read once."""
        if self.held_twice_pairs is None:
            self.held_twice_pairs = held_twice(self._frozen_params)

        return self.held_twice_pairs

    def entry_tree(self, params):
        """A tree given to a verb, checked: a part the compiled tree holds once is one dict in it (``None`` as it is)."""
        if params is not None and self.held_twice():
            require_held_once(params, self.held_twice())

        return params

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
        params = ParamTree(self.entry_tree(params))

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
        if not isinstance(params, ParamTree):
            params = ParamTree(params)
        axes = self.params_batch_axes(params, batch)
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

    def params_batch_axes(self, params, batch):
        """``in_axes`` for ``params``: 0 on family leaves, ``None`` on shared ones.

        A leaf is a family when it has one more dimension than the compiled
        value at the same path.
        """
        tree_util = self.jax.tree_util
        reference = {
            tree_util.keystr(path): np.ndim(leaf)
            for path, leaf in tree_util.tree_leaves_with_path(self._frozen_params)
        }

        def axis(path, leaf):
            ref_ndim = reference.get(tree_util.keystr(path))
            if ref_ndim is None:
                return None
            return 0 if np.ndim(leaf) == ref_ndim + 1 else None

        return tree_util.tree_map_with_path(axis, params)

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


class ContinuousEvaluator(Evaluator):
    """A compiled continuous-time system: ``f``, ``outputs`` and the step model on ``f``."""

    def f(self, x, u, t=0.0, params=None):
        """``dx = f(x, u, t; p)``; ``params=None`` reads the compiled parameters."""
        raise NotImplementedError

    @compiled(static=("solver", "substeps"))
    def step(self, x, u, t, params=None, *, dt, solver="rk4", substeps=1):
        """``x_{k+1}``: the plant one sample period ``dt`` later, ``u`` held over it.

        ``params=None`` reads the compiled parameters; ``solver`` (``"rk4"``,
        ``"euler"``) and ``substeps`` are static.
        """
        require_step_knobs(solver, substeps)
        f = self.rhs_of(params)

        x_next = step_body(f, x, u, u, t, dt, solver, substeps)

        return x_next

    @compiled(static=("solver", "substeps", "hold", "n_steps", "record"))
    def rollout(
        self,
        x0,
        u_seq,
        t0,
        dt,
        params=None,
        *,
        solver="rk4",
        substeps=1,
        hold="zoh",
        n_steps=None,
        record=(),
    ):
        """``[x_0, …, x_N]``, shape ``(N + 1, n)``: the step model run over ``u_seq``.

        ``hold="zoh"`` holds each row of ``u_seq`` (shape ``(N, m)``) over its
        period; ``hold="linear"`` reads ``u_seq`` as ``N + 1`` knots, linear between
        them. ``u_seq=None`` holds the nominal input for ``n_steps`` periods.
        ``record`` (a diagram's) names signals kept from each step's own first
        stage, ``"block:port"`` or a block's input ``"block:u"``: the run then
        returns ``(x_samples, records)``, ``records`` ``(N, r)`` at the start of
        each period, the names' values stacked (:meth:`record_layout`); the
        states are the unrecorded run's, bit for bit.
        """
        xp = self.xp
        require_step_knobs(solver, substeps, hold)

        f = self.rhs_of(params)
        x0 = xp.asarray(x0, dtype=float).reshape(self.n)
        u_seq = self.input_sequence_of(u_seq, n_steps, hold)
        u_start, u_end = held_inputs(u_seq, hold)
        ks = self.indices(u_start.shape[0])

        # x_{k+1} = Φ(x_k, u_k, t_k), t_k = t0 + k dt
        if not record:

            def period(x, k, ua, ub):
                return step_body(f, x, ua, ub, t0 + k * dt, dt, solver, substeps)

            x_samples = iterate(self, period, x0, (ks, u_start, u_end))

            return x_samples

        # The same step, its first stage k₁ = f(x_k, u_k, t_k) read off the signal
        # pass that also gives the record
        layout = self.record_layout(record)

        def recorded_period(x, k, ua, ub):
            t_k = t0 + k * dt
            k1, values = self.first_stage(x, ua, t_k, params, layout)
            x_next = step_body(f, x, ua, ub, t_k, dt, solver, substeps, k1)
            return x_next, values

        x_samples, records = iterate(
            self, recorded_period, x0, (ks, u_start, u_end), records=True
        )

        return x_samples, records

    def record_layout(self, record):
        """Refuse a record on a lone block: its signals are its ``x`` and ``u``, already in the run."""
        raise TypeError(
            "a lone block's run holds its x and u: record= names the internal "
            "signals of a diagram"
        )

    def rollout_batch(
        self,
        x0s,
        u_sequences=None,
        *,
        t0=0.0,
        dt,
        n_steps=None,
        params=None,
        solver="rk4",
    ):
        """Roll out a family of held-input trajectories: one ``jax.vmap`` on JAX, a loop on NumPy.

        Parameters
        ----------
        x0s : array, shape ``(B, n)``
            One initial state per family member.
        u_sequences : None, ``(N, m)``, or ``(B, N, m)``
            Held inputs per step: the compiled nominal input (``n_steps``
            required), one sequence shared by the batch, or one per member.
        t0, dt : float
            Start time and step, shared by the batch.
        n_steps : int, optional
            Number of periods: ``n_steps + 1`` samples per member (required
            with the nominal input, else read off ``u_sequences``).
        params : None or pytree
            ``None`` uses the compiled values. Otherwise a params pytree whose
            leaves are either shared by the batch or carry a leading axis of
            size ``B`` — a leaf with one more dimension than the compiled value
            is a family (``{"l": np.linspace(0.5, 2.0, B)}`` sweeps a length).
        solver : {"rk4", "euler"}
            Integration formula of one step.

        Returns
        -------
        array, shape ``(B, N + 1, n)``
            Sampled states, ``x0`` first, for every member of the family.
        """

        def run(x0, u, p, t0, dt):
            return self.rollout(x0, u, t0, dt, p, solver=solver)

        if self.backend != BACKEND_JAX:
            return self.looped_rollout(
                run, x0s, u_sequences, n_steps, params, float(t0), float(dt)
            )

        t0 = self.jnp.asarray(t0, dtype=float)
        dt = self.jnp.asarray(dt, dtype=float)

        return self.batched_rollout(
            run, x0s, u_sequences, n_steps, params, t0, dt, tag=(solver,)
        )

    ###########################################################################
    # Internal machinery
    ###########################################################################

    def rhs_of(self, params):
        """``f(x, u, t)`` on the compiled parameters, or on ``params``."""
        f = self.f

        return lambda x, u, t: f(x, u, t, params)

    def input_sequence_of(self, u_seq, n_steps, hold):
        """The input sequence as a ``(rows, m)`` array; the nominal input repeated when None."""
        xp = self.xp
        if u_seq is None:
            rows = int(n_steps) + (1 if hold == "linear" else 0)
            return xp.tile(xp.asarray(self._u_nominal, dtype=float), (rows, 1))

        u_seq = xp.asarray(u_seq, dtype=float)
        if u_seq.ndim != 2 or u_seq.shape[1] != self.m:
            raise ValueError(f"u_seq must have shape (N, {self.m}), got {u_seq.shape}")

        return u_seq


def subsystems_params(diagram, frozen):
    """A diagram's parameters now, by the block ids its compiled tree holds."""
    return ParamTree({sys_id: diagram.subsystems[sys_id].params for sys_id in frozen})


def every_subsystem(frozen, diagram):
    """
    ``frozen`` naming every block of ``diagram``: one with no operation (a sink) its parameters copied.

    The sinks are copied in one deep copy that knows the compiled copies, so
    a part a sink and a compiled block both hold stays one dict.
    """
    # A diagram's tree is assembled at each read: the originals are held while the
    # memo names them by identity
    originals = subsystems_params(diagram, frozen)
    memo = {}
    for sys_id, tree in frozen.items():
        record_copies(originals[sys_id], tree, memo)
    sinks = {
        sys_id: sub.params
        for sys_id, sub in diagram.subsystems.items()
        if sys_id not in frozen
    }
    frozen.update(copy.deepcopy(sinks, memo))

    return ParamTree(frozen)


def record_copies(original, copied, memo):
    """Record in a deep-copy ``memo`` each dict of ``original`` against its copy in ``copied``, the same shape."""
    if not isinstance(original, dict) or not isinstance(copied, dict):
        return
    memo[id(original)] = copied
    for key, value in original.items():
        if key in copied:
            record_copies(value, copied[key], memo)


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


def member_params(params, reference, index):
    """Member ``index`` of a parameter family: each leaf with one more dimension than ``reference``'s is indexed, the others shared."""
    if params is None:
        return None

    return map_leaves(
        lambda leaf, own: member_leaf(leaf, own, index), params, reference
    )


def member_leaf(leaf, reference, index):
    """One leaf of member ``index``: indexed when it has one more dimension than ``reference``, else shared."""
    if reference is not None and np.ndim(leaf) == np.ndim(reference) + 1:
        return np.asarray(leaf)[index]

    return leaf


def require_family_size(params, reference, batch):
    """Refuse a parameter family whose leading axis is not the batch's size ``B``."""
    if isinstance(params, dict):
        for key, value in params.items():
            require_family_size(value, (reference or {}).get(key), batch)
        return
    if reference is not None and np.ndim(params) == np.ndim(reference) + 1:
        size = np.shape(params)[0]
        if size != batch:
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
