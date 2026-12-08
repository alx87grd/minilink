"""
The evaluators of continuous-time systems, ``dx = f(x, u, t; p)``: one class per kind of system.

:class:`StaticEvaluator` is a static block's (its outputs alone),
:class:`DynamicEvaluator` a leaf's (its own ``f``, and the step model on
``f``: ``step``, ``rollout``, ``rollout_batch``), :class:`DiagramEvaluator` a
flow diagram's: its ``f`` sweeps the frozen plan in order, stateless, one
signal sweep, then every block's ``dx``. :class:`FlowEvaluator` is their base,
what ``compile`` returns for a continuous system.
"""

from __future__ import annotations

import copy
import functools
import time

import numpy as np

from minilink.core.backends import BACKEND_JAX
from minilink.core.compile.evaluators.base import (
    Evaluator,
    Layout,
    added,
    assigned,
    check_leaf_traces,
    compiled_tree,
    gather_u,
    gathered_on_host,
    outputs_from_ports,
    require_jax_traceable,
    subsystems_params,
)
from minilink.core.compile.evaluators.compiled import body_of, compiled
from minilink.core.compile.evaluators.stepping import (
    held_inputs,
    iterate,
    require_step_knobs,
    step_body,
)
from minilink.core.params import ParamTree
from minilink.core.system import DynamicSystem
from minilink.core.wiring import check_diagram_params

# The common buffer dtype, returned without a promotion
FLOAT64 = np.dtype(np.float64)

###############################################################################
# Public API
###############################################################################


class FlowEvaluator(Evaluator):
    """
    A compiled continuous-time system on NumPy or JAX: the base of the three kinds.

    A lone block's faces live here, shared by :class:`StaticEvaluator` and
    :class:`DynamicEvaluator`: its ``outputs`` from its own ports and its
    layout, one state slice. :class:`DiagramEvaluator` reads its plan instead.
    """

    @compiled
    def outputs(self, x, u, t=0.0, params=None):
        """Every boundary output port at ``(x, u, t)``; ``params=None`` reads the compiled ones."""
        params = self._frozen_params if params is None else params
        return outputs_from_ports(self._system, x, u, t, params)

    def signals(self, x, u, t=0.0, params=None):
        """Refused on a lone block: the internal signals are a diagram's."""
        raise TypeError(
            "signals reads the internal signals of a diagram; a lone block's are "
            "its outputs"
        )

    def record_layout(self, record):
        """Refused on a lone block: its run holds its ``x`` and ``u``, it has no record."""
        raise TypeError(
            "a lone block's run holds its x and u: record= names the internal "
            "signals of a diagram"
        )

    @functools.cached_property
    def layout(self) -> Layout:
        """The read-only layout of the compiled system: its state and output slices by path, its plant's path."""
        return Layout(state={(): slice(0, self.n)}, outputs={}, plant=(), divisors={})

    ###########################################################################
    # Internal machinery
    ###########################################################################


class StaticEvaluator(FlowEvaluator):
    """
    A compiled static block, ``y = h(u, t; p)``: its ``outputs`` alone.

    It has no state (``n = 0``) and no evolution: no ``f``, no ``step``, no
    ``rollout``.
    """

    def __init__(self, system, backend="numpy", verbose=False):
        if system.n != 0:
            raise TypeError(f"a static evaluator requires n=0, got n={system.n}")
        Evaluator.__init__(self, 0, system.m, system.p, backend, system.u_nominal)
        self._system = system
        self._frozen_params = ParamTree(copy.deepcopy(system.params))
        self.params_reader = lambda: system.params

        if backend == BACKEND_JAX:
            check_leaf_traces(self, system, None, 0.0, verbose)

        self.init_jacobians(
            system, "static", state_fn=None, outputs_fn=body_of(self, "outputs")
        )


class DynamicEvaluator(FlowEvaluator):
    """
    A compiled continuous-time leaf, ``dx = f(x, u, t; p)``: its ``f``, its ``outputs`` and the step model on ``f``.

    ``step`` is one sample period of ``f`` with the input held, ``rollout`` the
    step model run over an input sequence, ``rollout_batch`` a family of them.
    """

    def __init__(self, system, backend="numpy", verbose=False):
        Evaluator.__init__(
            self, system.n, system.m, system.p, backend, system.u_nominal
        )
        self._system = system
        self._frozen_params = ParamTree(copy.deepcopy(system.params))
        self.params_reader = lambda: system.params

        if backend == BACKEND_JAX:
            check_leaf_traces(self, system, system.f, 0.0, verbose)

        self.init_jacobians(
            system,
            "dynamic",
            state_fn=body_of(self, "f"),
            outputs_fn=body_of(self, "outputs"),
        )

    @compiled
    def f(self, x, u, t=0.0, params=None):
        """``dx = f(x, u, t; p)``; ``params=None`` reads the compiled parameters."""
        params = self._frozen_params if params is None else params
        return self._system.f(x, u, t, params)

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

    @compiled(
        static=("solver", "substeps", "hold", "n_steps", "record"),
        host=("running_cost",),
    )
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
        running_cost=None,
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

        ``running_cost=g``, a function ``g(x_p, u_p, t)`` of the plant's own
        state and input (the block ``plant`` of a diagram, a leaf itself),
        integrates ``C(t) = ∫_{t0}^t g dτ`` beside the state by the same scheme
        and substeps, the input held: the run returns ``(x_samples, C)``,
        ``C`` ``(N + 1,)`` with ``C_0 = 0``.
        """
        xp = self.xp
        require_step_knobs(solver, substeps, hold)
        if running_cost is not None:
            require_held_run(hold, record)
            return self.cost_rollout(
                x0,
                u_seq,
                t0,
                dt,
                params,
                running_cost,
                self.layout.plant,
                solver=solver,
                substeps=substeps,
                n_steps=n_steps,
            )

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
        # (a lone block refuses here: only a diagram has signals to record)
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

    def f_and_subsystem(self, x, u, t, params, sys_id):
        """``(dx, x_b, u_b)``: the system's ``dx`` and the plant's own state and input, a leaf's own."""
        return self.f(x, u, t, params), x, u

    def rhs_with_cost(self, params, sys_id, rate):
        """``ż = [dx; rate(x_b, u_b, t)]`` of the loop augmented with one block's stage cost."""
        xp = self.xp

        def f_aug(z, u, t):
            dx, x_b, u_b = self.f_and_subsystem(z[:-1], u, t, params, sys_id)
            c_dot = xp.reshape(rate(x_b, u_b, t), (1,))
            z_dot = xp.concatenate([dx, c_dot])
            return z_dot

        return f_aug

    ###########################################################################
    # Internal machinery
    ###########################################################################

    def cost_rollout(
        self, x0, u_seq, t0, dt, params, rate, path, *, solver, substeps, n_steps
    ):
        """
        ``([x_0 … x_N], [C_0 … C_N])``: :meth:`rollout` with the running stage cost of the block at ``path`` integrated beside the state.

        ``C(t) = ∫_{t0}^t rate(x_b, u_b, τ) dτ``, ``x_b`` and ``u_b`` the
        block's own state and input at every stage of the same scheme and
        substeps (one signal pass per stage), the input held; the states are
        :meth:`rollout`'s.
        """
        require_plant_path(path)
        sys_id = path[0] if path else None
        xp = self.xp
        n = self.n
        f_aug = self.rhs_with_cost(params, sys_id, rate)

        x0 = xp.asarray(x0, dtype=float).reshape(n)
        u_seq = self.input_sequence_of(u_seq, n_steps, "zoh")
        u_start, u_end = held_inputs(u_seq, "zoh")
        ks = self.indices(u_start.shape[0])

        # z_{k+1} = Φ(z_k, u_k, t_k) for z = [x; C], t_k = t0 + k dt
        def period(z, k, ua, ub):
            return step_body(f_aug, z, ua, ub, t0 + k * dt, dt, solver, substeps)

        z0 = xp.concatenate([x0, xp.zeros(1)])
        z_samples = iterate(self, period, z0, (ks, u_start, u_end))

        return z_samples[:, :n], z_samples[:, n]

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


class DiagramEvaluator(DynamicEvaluator):
    """
    A compiled flow diagram: ``dx = f(x, u, t; p)`` of every block stacked, on its frozen plan.

    One signal sweep in the plan's order, then every block's ``dx``, stateless.
    The step model on ``f`` is :class:`DynamicEvaluator`'s; ``record=`` names
    its internal signals.
    """

    def __init__(self, diagram, plan, backend="numpy", verbose=False):
        self.plan = plan
        p = sum(diagram.outputs[pid].dim for pid in plan.external_output_slices)
        Evaluator.__init__(
            self, plan.state_dim, diagram.m, p, backend, diagram.u_nominal
        )
        self._frozen_params = compiled_tree(plan, (*plan.port_ops, *plan.state_ops))
        self.params_reader = lambda: subsystems_params(diagram, self._frozen_params)
        self._subsystem_ids = tuple(diagram.subsystems)

        if backend == BACKEND_JAX:
            check_subsystems_trace(self, diagram, verbose)

        self.init_jacobians(
            diagram, "dynamic", state_fn=None, outputs_fn=None, plan=plan
        )

    @compiled
    def f(self, x, u, t=0.0, params=None):
        """``dx = f(x, u, t; p)``, every block stacked; ``params=None`` reads the compiled parameters."""
        self.require_params(params)
        dtype = self.dtype_of(x, u)
        signals = self.port_signals(x, u, t, dtype, params)
        return self.dx_from_signals(x, u, t, dtype, params, signals)

    @compiled
    def outputs(self, x, u, t=0.0, params=None):
        """Every boundary output port at ``(x, u, t)``; ``params=None`` reads the compiled ones."""
        self.require_params(params)
        dtype = self.dtype_of(x, u)
        signals = self.port_signals(x, u, t, dtype, params)
        return {
            port_id: signals[sl]
            for port_id, sl in self.plan.external_output_slices.items()
        }

    @compiled
    def signals(self, x, u, t=0.0, params=None):
        """The internal signal buffer at ``(x, u, t)``: every block output."""
        self.require_params(params)
        dtype = self.dtype_of(x, u)
        return self.port_signals(x, u, t, dtype, params)

    def record_layout(self, record):
        """
        ``((name, slice, op), …)`` of the named signals, in the buffer: an output port's slice, or a block's whole input (its state operation's gather).

        ``"block:port"`` is an output port when the block has one by that name;
        ``"block:u"`` otherwise is the input the diagram feeds the block, every
        port stacked in port order. A block inside a nested diagram has no slice
        here (the run reads it after, one level at a time).
        """
        outputs = self.plan.output_slices
        inputs = {op.sys_id: op for op in self.plan.state_ops}

        layout = []
        for name in record:
            sys_id, _, port_id = name.partition(":")
            if (sys_id, port_id) in outputs:
                layout.append((name, outputs[(sys_id, port_id)], None))
            elif port_id == "u" and sys_id in inputs:
                layout.append((name, None, inputs[sys_id]))
            else:
                known = [f"{b}:{p}" for b, p in outputs] + [f"{b}:u" for b in inputs]
                raise KeyError(f"no signal {name!r} to record; the signals are {known}")

        return tuple(layout)

    def first_stage(self, x, u, t, params, layout):
        """``(k₁, record)``: ``f(x, u, t)`` and the recorded values, from one signal pass."""
        dtype = self.dtype_of(x, u)
        signals = self.port_signals(x, u, t, dtype, params)

        k1 = self.dx_from_signals(x, u, t, dtype, params, signals)
        values = self.recorded_values(layout, signals, u, dtype)

        return k1, values

    def record_at(self, x, u, t, params, layout):
        """The recorded values at one point ``(x, u, t)``, stacked: the signal pass alone."""
        dtype = self.dtype_of(x, u)
        signals = self.port_signals(x, u, t, dtype, params)

        values = self.recorded_values(layout, signals, u, dtype)

        return values

    def f_and_subsystem(self, x, u, t, params, sys_id):
        """``(dx, x_b, u_b)``: the loop's ``dx`` and one block's own state and input, from one signal pass."""
        self.require_params(params)
        xp = self.xp
        dtype = self.dtype_of(x, u)
        signals = self.port_signals(x, u, t, dtype, params)
        dx = self.dx_from_signals(x, u, t, dtype, params, signals)

        # The block's state slice and its gathered input, read off the same buffer
        op = next(op for op in self.plan.state_ops if op.sys_id == sys_id)
        x_b = x[op.local_x_slice]
        u_b = gather_u(op.gather_sources, op.u_dim, signals, u, xp, dtype)

        return dx, x_b, u_b

    @functools.cached_property
    def layout(self) -> Layout:
        """The read-only layout of the compiled diagram: its state and output slices by path, its plant's path."""
        state = {(op.sys_id,): op.local_x_slice for op in self.plan.state_ops}
        outputs = {
            ((sys_id,), port_id): sl
            for (sys_id, port_id), sl in self.plan.output_slices.items()
        }

        return Layout(
            state=state,
            outputs=outputs,
            plant=("plant",) if ("plant",) in state else None,
            divisors=dict.fromkeys(state, 1),
        )

    ###########################################################################
    # Internal machinery
    ###########################################################################

    def require_params(self, params):
        """Refuse a params tree naming a block the diagram does not hold."""
        if params is not None:
            check_diagram_params(params, self._subsystem_ids)

    def dtype_of(self, x, u):
        """The floating dtype of the buffers: ``x``'s (else ``u``'s), at least float."""
        xp = self.xp
        sample = x if getattr(x, "size", 0) else u
        dtype = getattr(sample, "dtype", None)
        if dtype is None:
            return xp.float32 if self.backend == BACKEND_JAX else float
        if dtype == FLOAT64:
            return FLOAT64
        # An integer x0 still gets float dx; float inputs keep their width.
        return xp.result_type(dtype, float)

    def port_signals(self, x, u, t, dtype, params, inject=None):
        """Fill the signal buffer; ``inject=(wire_slice, delta)`` adds ``delta`` to one wire."""
        xp = self.xp
        signals = xp.zeros(self.plan.signal_dim, dtype=dtype)
        params = self._frozen_params if params is None else params

        # NumPy: the buffer written in place, the hot path of a host integration
        if xp is np and inject is None:
            for op in self.plan.port_ops:
                local_u = gathered_on_host(
                    op.gather_sources, op.u_dim, signals, u, dtype
                )
                signals[op.out_slice] = op.compute_func(
                    x[op.local_x_slice], local_u, t, params[op.sys_id]
                )
            return signals

        for op in self.plan.port_ops:
            local_x = x[op.local_x_slice]
            local_u = gather_u(op.gather_sources, op.u_dim, signals, u, xp, dtype)
            y_out = op.compute_func(local_x, local_u, t, params[op.sys_id])
            signals = assigned(xp, signals, op.out_slice, y_out)
            if inject is not None and op.out_slice == inject[0]:
                signals = added(xp, signals, op.out_slice, inject[1])
        return signals

    def recorded_values(self, layout, signals, u, dtype):
        """The record of one signal pass: each named port's slice or block input, stacked."""
        xp = self.xp

        # NumPy: the pieces gathered in place, as the hot path gathers a block's input
        if xp is np:
            pieces = [
                signals[sl]
                if op is None
                else gathered_on_host(op.gather_sources, op.u_dim, signals, u, dtype)
                for _, sl, op in layout
            ]
            return np.concatenate(pieces)

        pieces = [
            signals[sl]
            if op is None
            else gather_u(op.gather_sources, op.u_dim, signals, u, xp, dtype)
            for _, sl, op in layout
        ]

        return xp.concatenate([xp.reshape(piece, (-1,)) for piece in pieces])

    def dx_from_signals(self, x, u, t, dtype, params, signals):
        """Every block's ``dx`` from the filled signal buffer."""
        xp = self.xp
        dx = xp.zeros(self.plan.state_dim, dtype=dtype)
        params = self._frozen_params if params is None else params

        # NumPy: every block's dx written in place
        if xp is np:
            for op in self.plan.state_ops:
                local_u = gathered_on_host(
                    op.gather_sources, op.u_dim, signals, u, dtype
                )
                dx[op.local_x_slice] = op.f_func(
                    x[op.local_x_slice], local_u, t, params[op.sys_id]
                )
            return dx

        for op in self.plan.state_ops:
            local_x = x[op.local_x_slice]
            local_u = gather_u(op.gather_sources, op.u_dim, signals, u, xp, dtype)
            dx = assigned(
                xp,
                dx,
                op.local_x_slice,
                op.f_func(local_x, local_u, t, params[op.sys_id]),
            )
        return dx

    def probe_of(self, target, wire=None):
        """A diagram's probe ``(x, u, t, params, delta) -> vector``: one signal pass, ``delta`` added on ``wire``."""
        kind, key = target
        dtype_of = self.dtype_of
        signals_of = self.port_signals

        if kind == "state":
            dx_of = self.dx_from_signals

            def probe(x, u, t, params, delta):
                dtype = dtype_of(x, u)
                signals = signals_of(x, u, t, dtype, params, inject=(wire, delta))
                return dx_of(x, u, t, dtype, params, signals)

            return probe

        sl = self.plan.external_output_slices[key] if kind == "port" else key

        def probe(x, u, t, params, delta):
            dtype = dtype_of(x, u)
            return signals_of(x, u, t, dtype, params, inject=(wire, delta))[sl]

        return probe


###############################################################################
# Internal machinery
###############################################################################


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


def check_subsystems_trace(evaluator, diagram, verbose):
    """Refuse a diagram holding a block whose ``f`` or an output port does not trace."""
    jax, jnp = evaluator.jax, evaluator.jnp
    if verbose:
        t0 = time.perf_counter()
        n_subsystems = len(diagram.subsystems)
        print(
            f"[compile] Checking JAX compatibility of {n_subsystems} subsystems...",
            end="",
            flush=True,
        )

    for sys_id, sys in diagram.subsystems.items():
        dummy_x = jnp.zeros(sys.n)
        dummy_u = jnp.zeros(sys.m)
        params = sys.params
        if isinstance(sys, DynamicSystem):
            label = f"{sys_id} ({sys.name})"
            require_jax_traceable(sys.f, label, dummy_x, dummy_u, 0.0, params, jax)
        for port_id, port in sys.outputs.items():
            label = f"{sys_id}:{port_id} ({sys.name})"
            require_jax_traceable(
                port.compute, label, dummy_x, dummy_u, 0.0, params, jax
            )

    if verbose:
        print(f"  ({time.perf_counter() - t0:.3f}s)")
