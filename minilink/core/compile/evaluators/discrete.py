"""The evaluators of discrete-time systems, ``x_{k+1} = step(x_k, u_k, k; p)``: :class:`StepEvaluator`, a leaf's, and :class:`StepDiagramEvaluator`, a tick or sampled diagram's."""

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
    outputs_from_ports,
    require_jax_evaluator,
    require_jax_traceable,
    subsystems_params,
)
from minilink.core.compile.evaluators.compiled import body_of, compiled
from minilink.core.compile.evaluators.stepping import iterate, iterate_dense
from minilink.core.compile.plan import (
    INTERNAL_SIGNAL,
    PLANT_INPUT,
    StepPortOperation,
)
from minilink.core.discrete.sampled_system import SampledSystem
from minilink.core.discrete.step_system import StepSystem
from minilink.core.params import ParamTree, lookup
from minilink.core.wiring import check_diagram_params

###############################################################################
# Public API
###############################################################################


class StepEvaluator(Evaluator):
    """
    A compiled discrete-time leaf on NumPy or JAX, and the base of a step diagram's evaluator.

    ``x_{k+1} = step(x_k, u_k, k; p)``, its ``outputs`` and the ``rollout`` of
    the steps. A system on a clock steps its seconds face at ``t0 + k·Δ``; a
    tick law reads ``k``.
    """

    def __init__(self, system, backend="numpy", verbose=False):
        if not isinstance(system, StepSystem):
            raise TypeError("a step evaluator of one block requires a StepSystem")
        Evaluator.__init__(
            self, system.n, system.m, system.p, backend, system.u_nominal
        )
        self._system = system
        self._frozen_params = ParamTree(copy.deepcopy(system.params))
        self.params_reader = lambda: system.params

        # A system on a clock steps its seconds face at t0 + k Δ
        self.seconds = isinstance(system, SampledSystem) and not system.is_tick_law

        if backend == BACKEND_JAX:
            check_leaf_traces(self, system, system.step, 0, verbose)

        self.init_jacobians(
            system,
            "step",
            state_fn=body_of(self, "step"),
            outputs_fn=body_of(self, "outputs"),
        )

    @compiled
    def step(self, x, u, k=0, params=None, *, t0=0.0):
        """``x_{k+1} = step(x, u, k; p)``; ``params=None`` reads the compiled parameters.

        ``t0`` is the clock's origin of a system on a clock (its tick ``k``
        at ``t0 + k·Δ``); a tick law has no clock and ignores it.
        """
        xp = self.xp
        params = self._frozen_params if params is None else params
        x, u = xp.asarray(x), xp.asarray(u)
        system = self._system
        if self.seconds:
            return system.update(x, u, t0 + k * system.sample_period, params)
        return system.step(x, u, k, params)

    @compiled
    def outputs(self, x, u, k=0, params=None, *, t0=0.0):
        """Every boundary output port at tick ``k``; ``params=None`` reads the compiled ones."""
        xp = self.xp
        params = self._frozen_params if params is None else params
        system = self._system

        # The ports of a system on a clock read seconds, t_k = t0 + k Δ
        t = t0 + k * system.sample_period if self.seconds else k

        return outputs_from_ports(system, xp.asarray(x), xp.asarray(u), t, params)

    @compiled(static=("n_steps", "record"), host=("running_cost",))
    def rollout(
        self,
        x0,
        u_seq=None,
        params=None,
        *,
        n_steps=None,
        t0=0.0,
        running_cost=None,
        record=(),
    ):
        """``[x_0, …, x_N]``, shape ``(N + 1, n)``: the steps run over the rows of ``u_seq``.

        ``u_seq`` is ``(N, m)``, one input per step; ``None`` holds the nominal
        input for ``n_steps`` steps. Native arrays in and out: on JAX it is one
        ``lax.scan``, traced and differentiable end to end.

        ``running_cost=g`` (a sampled loop's), a function ``g(x_p, u_p, t)``
        of the plant's own state and input, integrates the cost beside the
        plant's state over each period by its solver and substeps, the input
        held: the run returns ``(x_samples, C)``, ``C_k`` the running sum of the
        periods' costs, ``C_0 = 0``. ``record`` names signals kept from the
        cost's own signal pass, ``"path/block:port"`` or ``"plant:u"``: the run
        then returns ``(x_samples, C, records)``, ``records`` ``(N + 1, r)``,
        each tick's values stacked in the order named, the end sample holding
        the last tick's.
        """
        if running_cost is not None:
            return self.cost_rollout(
                x0, u_seq, params, running_cost, record, n_steps=n_steps, t0=t0
            )
        require_no_record(record)
        xp = self.xp
        step = self.step
        n = self.n

        x0 = xp.asarray(x0, dtype=float).reshape(n)
        u_seq = self.input_sequence_of(u_seq, n_steps)
        ks = self.indices(u_seq.shape[0])

        # x_{k+1} = step(x_k, u_k, k), a bare number for n = 1 read as its one entry
        def transition(x, k, u_k):
            x_next = xp.reshape(step(x, u_k, k, params, t0=t0), (n,))
            return x_next

        x_samples = iterate(self, transition, x0, (ks, u_seq))

        return x_samples

    def rollout_batch(
        self, x0s, u_sequences=None, *, n_steps=None, params=None, t0=0.0
    ):
        """Roll out a family of step runs in one ``jax.vmap`` call (JAX).

        ``x0s`` ``(B, n)``; ``u_sequences`` ``None`` (the nominal input for
        ``n_steps``), ``(N, m)`` shared or ``(B, N, m)``; a ``params`` leaf with one
        more dimension than the compiled value is a family. Returns
        ``(B, N + 1, n)``.
        """
        require_jax_evaluator(self, "rollout_batch")
        t0 = self.jnp.asarray(t0, dtype=float)

        return self.batched_rollout(
            lambda x0, u, p, t0: self.rollout(x0, u, p, t0=t0),
            x0s,
            u_sequences,
            n_steps,
            params,
            t0,
        )

    @compiled(static=("n_steps", "record"))
    def rollout_dense(
        self, x0, u_seq=None, params=None, *, n_steps=None, t0=0.0, record=()
    ):
        """
        The run with the plant's substeps kept: ``(N·S + 1, n)`` at ``t0 + (k + j/S)·Δ``, the ticks bit for bit.

        A leaf on a clock keeps its own substeps ``S``: each period is the
        tick of :meth:`rollout`, its state at the period's end the same, bit
        for bit; a system that is not integrated shows its state at the tick.
        """
        if record:
            raise TypeError(
                "a lone block's run holds its x and u: record= names the internal "
                "signals of a diagram"
            )
        xp = self.xp
        n = self.n
        system = self._system
        params = self._frozen_params if params is None else params

        x0 = xp.asarray(x0, dtype=float).reshape(n)
        u_seq = self.input_sequence_of(u_seq, n_steps)
        ks = self.indices(u_seq.shape[0])

        def period(x, k, u_k):
            if not system.is_integrated:
                x_next = xp.reshape(self.step(x, u_k, k, params, t0=t0), (n,))
                return x_next, x_next[None, :]
            # The plant integrated once over the period: the path's last row is the tick
            t_k = t0 + k * system.sample_period
            path = system.update_path(x, u_k, t_k, params)
            x_next = xp.reshape(path[-1], (n,))
            return x_next, path

        x_samples = iterate_dense(self, period, x0, (ks, u_seq))

        return x_samples

    @functools.cached_property
    def layout(self) -> Layout:
        """The read-only layout of the compiled system: its state and output slices by path, its plant's path, each block's divisor."""
        return Layout(state={(): slice(0, self.n)}, outputs={}, plant=None, divisors={})

    ###########################################################################
    # Internal machinery
    ###########################################################################

    def input_sequence_of(self, u_seq, n_steps):
        """The step inputs as a ``(N, m)`` array; the nominal input repeated when None."""
        xp = self.xp
        if u_seq is None:
            return xp.tile(xp.asarray(self._u_nominal, dtype=float), (int(n_steps), 1))

        u_seq = xp.asarray(u_seq, dtype=float)
        if u_seq.ndim != 2 or u_seq.shape[1] != self.m:
            raise ValueError(f"u_seq must have shape (N, {self.m}), got {u_seq.shape}")

        return u_seq

    def rollout_inputs_of(self, n_steps, u):
        """The rollout's inputs ``(m, n_steps + 1)``: the nominal one, a constant (a scalar on one input), an ``(m, n_steps)`` sequence or ``u(k)``."""
        if n_steps < 0:
            raise ValueError("n_steps must be nonnegative")

        u_nominal = np.asarray(self._u_nominal, dtype=float).reshape(self.m)

        if u is None:
            u_steps = np.tile(u_nominal, (n_steps, 1))
        elif callable(u):
            u_steps = np.asarray(
                [np.asarray(u(k), dtype=float).reshape(self.m) for k in range(n_steps)]
            )
        else:
            u_arr = np.asarray(u, dtype=float)

            # A scalar is the constant input of a one-input system
            if u_arr.ndim == 0 and self.m == 1:
                u_arr = u_arr.reshape(1)

            if u_arr.ndim == 1:
                if u_arr.shape != (self.m,):
                    raise ValueError(f"Constant u must have shape ({self.m},)")
                u_steps = np.tile(u_arr, (n_steps, 1))
            elif u_arr.ndim == 2:
                if u_arr.shape != (self.m, n_steps):
                    raise ValueError(
                        f"u sequence must have shape ({self.m}, {n_steps}), a column per step"
                    )
                u_steps = u_arr.T
            else:
                raise ValueError(
                    "u must be None, a constant vector, a sequence, or callable(k)"
                )

        # The last sample holds the last step's input (the nominal one with no step)
        u_samples = np.zeros((self.m, n_steps + 1), dtype=float)
        if n_steps:
            u_samples[:, :n_steps] = u_steps.T
            u_samples[:, -1] = u_samples[:, n_steps - 1]
        else:
            u_samples[:, 0] = u_nominal

        return u_samples

    @property
    def dense_points(self) -> int:
        """The points per period the dense run keeps: the block's substeps when it integrates, else 1."""
        system = self._system
        return system.substeps if system.is_integrated else 1

    def cost_rollout(self, x0, u_seq, params, rate, record, *, n_steps, t0):
        """Refused on a lone block: the running cost is integrated beside a sampled loop's plant."""
        raise TypeError(
            "running_cost= integrates the cost beside the plant of a sampled loop: "
            "a lone step system has no loop"
        )


class StepDiagramEvaluator(StepEvaluator):
    """
    A compiled tick or sampled diagram on NumPy or JAX: its frozen plan swept in order, stateless.

    At tick ``k`` the plan forms ``t_k = t0 + k·Δ`` once (a sampled diagram)
    and hands each block its time (seconds, its own count ``k // d``, or the
    base count); a block of divisor ``d > 1`` fires on ``k mod d = 0`` (a
    ``lax.cond`` on JAX, its predicate on the tick alone) and its held outputs
    are read from the state in between. A sampled diagram's ``params`` is its
    nested tree. The ``rollout`` of the steps is :class:`StepEvaluator`'s.
    """

    def __init__(self, diagram, plan, backend="numpy", verbose=False):
        self.plan = plan
        p = sum(diagram.outputs[pid].dim for pid in plan.external_output_slices)
        Evaluator.__init__(
            self, plan.state_dim, diagram.m, p, backend, diagram.u_nominal
        )
        self.dtype = self.xp.float64
        if plan.base_period is None:
            self._frozen_params = compiled_tree(plan, (*plan.port_ops, *plan.step_ops))
            self.params_reader = lambda: subsystems_params(diagram, self._frozen_params)
        else:
            self._frozen_params = ParamTree(copy.deepcopy(diagram.params))
            self.params_reader = lambda: diagram.params
        self._subsystem_ids = tuple(diagram.subsystems)
        self.sample_period = plan.base_period

        if backend == BACKEND_JAX:
            check_plan_traces(self, plan, verbose)

        self.init_jacobians(diagram, "step", state_fn=None, outputs_fn=None, plan=plan)

    @compiled(host=("plant",))
    def step(self, x, u, k=0, params=None, *, t0=0.0, plant=None):
        """``x_{k+1} = step(x, u, k; p)``; ``params=None`` reads the compiled parameters.

        ``t0`` is the clock's origin of a sampled diagram (its tick ``k`` at
        ``t0 + k·Δ``). ``plant``, a function
        ``plant(system, x_p, u_p, t, p) -> x_p⁺``, takes the loop's plant over
        the period in place of its own step: the host runner's integrator.
        """
        self.require_params(params)
        x, u = self.float_arrays(x, u)
        signals = self.port_signals(x, u, k, params, t0=t0)
        return self.next_from_signals(x, u, k, params, signals, t0=t0, advance=plant)

    @compiled
    def tick(self, x, u, k=0, params=None, *, t0=0.0):
        """``(x_{k+1}, outputs_k)``: the next state and the boundary outputs from one signal pass."""
        self.require_params(params)
        x, u = self.float_arrays(x, u)
        signals = self.port_signals(x, u, k, params, t0=t0)
        x_next = self.next_from_signals(x, u, k, params, signals, t0=t0)
        return x_next, self.boundary_outputs(signals)

    @compiled
    def outputs(self, x, u, k=0, params=None, *, t0=0.0):
        """Every boundary output port at tick ``k``; ``params=None`` reads the compiled ones."""
        self.require_params(params)
        x, u = self.float_arrays(x, u)
        signals = self.port_signals(x, u, k, params, t0=t0)
        return self.boundary_outputs(signals)

    @compiled(static=("n_steps", "record"))
    def rollout_dense(
        self, x0, u_seq=None, params=None, *, n_steps=None, t0=0.0, record=()
    ):
        """
        The run with the plant's substeps kept: ``(N·S + 1, n)`` at ``t0 + (k + j/S)·Δ``, the ticks bit for bit.

        ``S`` is :attr:`~minilink.core.compile.plan.StepExecutionPlan.dense_points`.
        Each period is the tick of :meth:`rollout`, its state at the period's end
        the same, bit for bit; inside the period the loop's plant (a continuous
        plant integrated by its substeps) shows its substep ends, every other
        block its state at the tick, the input held.

        ``record`` names signals to keep from the same signal
        pass, so nothing is computed again after the run: ``"path/block:port"``
        (a block's output, by its nested path) or ``"plant:u"`` (the plant's
        gathered input). With a record the run returns ``(x_samples, {name:
        (N·S + 1, dim)})``: each tick's value held over its period, the end
        sample holding the last tick's.
        """
        self.require_params(params)
        xp = self.xp
        n = self.n
        S = self.plan.dense_points
        layout = record_layout(self.plan, record)

        x0 = xp.asarray(x0, dtype=float).reshape(n)
        u_seq = self.input_sequence_of(u_seq, n_steps)
        ks = self.indices(u_seq.shape[0])

        # One signal pass per period: the step, the substep points and the record share
        # it; the plant is integrated once, its substep path giving the tick's state
        def period(x, k, u_k):
            x_f, u_f = self.float_arrays(x, u_k)
            signals = self.port_signals(x_f, u_f, k, params, t0=t0)
            paths = []

            def advance(system, local_x, local_u, time, p_op):
                path = system.update_path(local_x, local_u, time, p_op)
                paths.append(path)
                return path[-1]

            x_next = self.next_from_signals(
                x_f,
                u_f,
                k,
                params,
                signals,
                t0=t0,
                advance=advance if S > 1 else None,
            )
            x_next = xp.reshape(x_next, (n,))
            points = self.points_of(x, x_next, paths[0] if paths else None)
            if not layout:
                return x_next, points
            return x_next, points, self.recorded(layout, signals, u_f)

        if not layout:
            return iterate_dense(self, period, x0, (ks, u_seq))
        require_one_period(ks)
        x_samples, records = iterate_dense(self, period, x0, (ks, u_seq))

        # Each tick's value over the S samples of its period, the end holding the last
        dense = xp.concatenate([xp.repeat(records, S, axis=0), records[-1:]], axis=0)
        recorded = {}
        start = 0
        for name, _, dim in layout:
            recorded[name] = dense[:, start : start + dim]
            start += dim

        return x_samples, recorded

    def signals(self, x, u, k=0, params=None, *, t0=0.0):
        """The signal buffer at tick ``k``: every block output, flat (:attr:`layout`'s ``outputs``)."""
        x, u = self.float_arrays(x, u)
        return self.port_signals(x, u, k, params, t0=t0)

    @functools.cached_property
    def layout(self) -> Layout:
        """The read-only layout of the compiled diagram: its state and output slices by path, its plant's path, each block's divisor."""
        plan = self.plan
        plant = plan.plant_op

        return Layout(
            state={op.params_path: op.local_x_slice for op in plan.step_ops},
            outputs={
                (plan.paths[sys_id], port_id): sl
                for (sys_id, port_id), sl in plan.output_slices.items()
            },
            plant=None if plant is None else plant.params_path,
            divisors={
                op.params_path: op.divisor for op in (*plan.step_ops, *plan.port_ops)
            },
        )

    def block_input(self, path, x, u, k=0, params=None, *, t0=0.0):
        """
        The input the loop feeds the block at ``path`` at tick ``k``: its gathered ``u``.

        Only the block's ancestors are evaluated, the port operations whose
        outputs it reads, then theirs: a block downstream of it (a solve fed by
        the measurement it reads) is not run.
        """
        x, u = self.float_arrays(x, u)
        op = self.operation_of(path)

        signals = self.port_signals(x, u, k, params, t0=t0, ops=self.ancestors_of(op))

        return gather_u(op.gather_sources, op.u_dim, signals, u, self.xp, self.dtype)

    def plant_input(self, x, u, k=0, params=None, *, t0=0.0):
        """The input the loop feeds its plant at tick ``k``: the plant's gathered ``u``, held over the period."""
        x, u = self.float_arrays(x, u)
        signals = self.port_signals(x, u, k, params, t0=t0)

        return self.plant_input_from(signals, u)

    ###########################################################################
    # Internal machinery
    ###########################################################################

    @property
    def dense_points(self) -> int:
        """The points per period the dense run keeps: the plan's."""
        return self.plan.dense_points

    def require_params(self, params):
        """Refuse a params tree naming a block the diagram does not hold."""
        if params is not None:
            check_diagram_params(params, self._subsystem_ids)

    def cost_rollout(self, x0, u_seq, params, rate, record, *, n_steps, t0):
        """
        ``([x_0 … x_N], [C_0 … C_N])``: :meth:`rollout` with the loop's plant carrying its stage cost.

        The plant's period is :meth:`SampledSystem.update_with_cost`, the
        cost's integrand ``rate(x_plant, u_plant, τ)`` integrated beside the
        plant's state by its solver and substeps, the input held; ``C_k`` is
        the running sum of the periods' costs, ``C_0 = 0``. The states are
        :meth:`rollout`'s. With a ``record`` the run also returns each tick's
        recorded signals from its own pass, ``(N + 1, r)``, the end sample
        holding the last tick's: nothing is computed again to record it.
        """
        xp = self.xp
        n = self.n
        plant = self.plan.plant_op
        layout = record_layout(self.plan, record)

        x0 = xp.asarray(x0, dtype=float).reshape(n)
        u_seq = self.input_sequence_of(u_seq, n_steps)
        ks = self.indices(u_seq.shape[0])

        # z_{k+1} = [x_{k+1}; C_k + c_k]: the loop's tick, its plant advanced with its cost
        def transition(z, k, u_k):
            x, u_f = self.float_arrays(z[:n], u_k)
            buffer = self.port_signals(x, u_f, k, params, t0=t0)
            costs = []

            def advance(system, local_x, local_u, time, p_op):
                x_i, c = system.update_with_cost(local_x, local_u, time, p_op, rate)
                costs.append(c)
                return x_i

            x_next = self.next_from_signals(
                x, u_f, k, params, buffer, t0=t0, advance=advance
            )
            require_one_plant_period(costs, plant)
            z_next = xp.concatenate(
                [xp.reshape(x_next, (n,)), xp.reshape(z[n] + costs[0], (1,))]
            )
            if layout:
                return z_next, self.recorded(layout, buffer, u_f)
            return z_next

        z0 = xp.concatenate([x0, xp.zeros(1)])
        if not layout:
            z_samples = iterate(self, transition, z0, (ks, u_seq))
            return z_samples[:, :n], z_samples[:, n]
        z_samples, records = iterate(self, transition, z0, (ks, u_seq), records=True)
        records = xp.concatenate([records, records[-1:]], axis=0)

        return z_samples[:, :n], z_samples[:, n], records

    def recorded(self, layout, signals, u):
        """The recorded signals of one tick, stacked: each named port's slice, the plant's input."""
        xp = self.xp

        pieces = [
            self.plant_input_from(signals, u) if sl is None else signals[sl]
            for _, sl, _ in layout
        ]

        return xp.concatenate([xp.reshape(piece, (-1,)) for piece in pieces])

    def boundary_outputs(self, signals):
        """The diagram's output ports read off the filled signal buffer."""
        return {
            port_id: signals[sl]
            for port_id, sl in self.plan.external_output_slices.items()
        }

    def float_arrays(self, x, u):
        """``x`` and ``u`` as float arrays of the diagram's dtype."""
        xp = self.xp
        return xp.asarray(x, dtype=self.dtype), xp.asarray(u, dtype=self.dtype)

    def port_signals(self, x, u, k, params, inject=None, *, t0=0.0, ops=None):
        """Fill the signal buffer at tick ``k``; ``inject=(wire_slice, delta)`` adds ``delta`` to one wire; ``ops`` the port operations to run (default all)."""
        xp = self.xp
        dtype = self.dtype
        signals = xp.zeros(self.plan.signal_dim, dtype=dtype)
        x_arr = xp.asarray(x, dtype=dtype).reshape(self.plan.state_dim)
        params = self._frozen_params if params is None else params
        t_k = self.time_at(k, t0)
        for op in self.plan.port_ops if ops is None else ops:
            local_x = x_arr[op.local_x_slice]
            local_u = gather_u(op.gather_sources, op.u_dim, signals, u, xp, dtype)
            time = time_of(op, k, t_k)
            p_op = lookup(params, op.params_path)
            dim = op.out_slice.stop - op.out_slice.start

            def fire(op=op, local_x=local_x, local_u=local_u, time=time, p_op=p_op):
                y = op.compute_func(local_x, local_u, time, p_op)
                return xp.reshape(xp.asarray(y, dtype=dtype), (dim,))

            if op.divisor == 1:
                y_out = fire()
            else:
                held = x_arr[op.hold_slice]
                y_out = self.fired(k, op.divisor, fire, lambda held=held: held)
            signals = assigned(xp, signals, op.out_slice, y_out)
            if inject is not None and op.out_slice == inject[0]:
                signals = added(xp, signals, op.out_slice, inject[1])
        return signals

    def next_from_signals(self, x, u, k, params, signals, *, t0=0.0, advance=None):
        """Every block's ``x_{k+1}`` and every held output from the filled signal buffer.

        ``advance(system, x, u, t, params)``, when given, takes the loop's plant
        (a continuous plant on the base clock) over the period in place of its
        own step: the host clock runner's adaptive integrator.
        """
        xp = self.xp
        dtype = self.dtype
        x_old = xp.asarray(x, dtype=dtype).reshape(self.plan.state_dim)
        x_new = xp.array(x_old, dtype=dtype)
        params = self._frozen_params if params is None else params
        t_k = self.time_at(k, t0)
        for op in self.plan.step_ops:
            local_x = x_old[op.local_x_slice]
            local_u = gather_u(op.gather_sources, op.u_dim, signals, u, xp, dtype)
            time = time_of(op, k, t_k)
            p_op = lookup(params, op.params_path)
            n_i = op.local_x_slice.stop - op.local_x_slice.start

            def fire(op=op, local_x=local_x, local_u=local_u, time=time, p_op=p_op):
                x_i = op.step_func(local_x, local_u, time, p_op)
                return xp.reshape(xp.asarray(x_i, dtype=dtype), (n_i,))

            if advance is not None and op is self.plan.plant_op:
                x_i = advance(op.system, local_x, local_u, time, p_op)
            elif op.divisor == 1:
                x_i = fire()
            else:
                x_i = self.fired(k, op.divisor, fire, lambda local_x=local_x: local_x)
            x_new = assigned(xp, x_new, op.local_x_slice, x_i)

        # The held outputs: every slow block's output this tick, fired or held
        for op in self.plan.port_ops:
            if op.hold_slice is not None:
                x_new = assigned(xp, x_new, op.hold_slice, signals[op.out_slice])
        return x_new

    def time_at(self, k, t0):
        """``t_k = t0 + k·Δ`` on a sampled diagram's clock; ``None`` on a tick diagram, whose blocks read ``k``."""
        if self.sample_period is None:
            return None

        return t0 + k * self.sample_period

    def operation_of(self, path):
        """The operation that gathers the input of the block at ``path``: its state advance, else its first output port."""
        path = tuple(path)
        for op in (*self.plan.step_ops, *self.plan.port_ops):
            if tuple(op.params_path) == path:
                return op

        raise KeyError(f"no block {'/'.join(path)!r} in the loop")

    def ancestors_of(self, op):
        """The port operations ``op`` reads, and those they read, in the plan's order."""
        by_slice = {
            (port.out_slice.start, port.out_slice.stop): port
            for port in self.plan.port_ops
        }
        needed = set()
        frontier = [op]
        while frontier:
            for kind, where, _ in frontier.pop().gather_sources:
                if kind != INTERNAL_SIGNAL:
                    continue
                source = by_slice[(where.start, where.stop)]
                if id(source) not in needed:
                    needed.add(id(source))
                    frontier.append(source)

        return tuple(port for port in self.plan.port_ops if id(port) in needed)

    def plant_input_from(self, signals, u):
        """The plant's gathered ``u`` read off a tick's filled signal buffer."""
        op = self.plan.plant_op

        return gather_u(op.gather_sources, op.u_dim, signals, u, self.xp, self.dtype)

    def points_of(self, x, x_next, path):
        """``(S, n)``: the plant at its substep ends ``path``, every other block at the tick, the last row ``x_{k+1}``."""
        xp = self.xp
        dtype = self.dtype
        S = self.plan.dense_points
        if S == 1:
            return xp.reshape(x_next, (1, -1))

        op = self.plan.plant_op
        x_old = xp.asarray(x, dtype=dtype).reshape(self.plan.state_dim)
        points = xp.tile(x_old, (S, 1))

        # The plant at its substep ends, every other block at the tick
        points = assigned(xp, points, (slice(0, S), op.local_x_slice), path)
        points = assigned(xp, points, S - 1, x_next)

        return points

    def fired(self, k, d, fire, hold):
        """``fire()`` on the ticks ``k mod d = 0``, ``hold()`` otherwise: a branch, never a ``where``.

        One branch runs per tick; under ``vmap`` the ``lax.cond`` is lowered to
        a select, which evaluates both (the result is the same).
        """
        if self.xp is np:
            return fire() if k % d == 0 else hold()

        return self.jax.lax.cond(k % d == 0, fire, hold)

    def probe_of(self, target, wire=None):
        """A diagram's probe ``(x, u, k, params, delta) -> vector``: one signal pass, ``delta`` added on ``wire``."""
        kind, key = target
        signals_of = self.port_signals

        if kind == "state":
            next_of = self.next_from_signals

            def probe(x, u, k, params, delta):
                signals = signals_of(x, u, k, params, inject=(wire, delta))
                return next_of(x, u, k, params, signals)

            return probe

        sl = self.plan.external_output_slices[key] if kind == "port" else key

        def probe(x, u, k, params, delta):
            return signals_of(x, u, k, params, inject=(wire, delta))[sl]

        return probe


###############################################################################
# Internal machinery
###############################################################################


def check_plan_traces(evaluator, plan, verbose):
    """Refuse a step diagram holding a block whose step, update or an output port does not trace."""
    jax, jnp = evaluator.jax, evaluator.jnp
    if verbose:
        t0 = time.perf_counter()
        print(
            "[compile] Checking JAX compatibility of step diagram...",
            end="",
            flush=True,
        )

    dummy_x = jnp.zeros(plan.state_dim)
    for op in (*plan.port_ops, *plan.step_ops):
        func = op.compute_func if isinstance(op, StepPortOperation) else op.step_func
        require_jax_traceable(
            func,
            op.label,
            dummy_x[op.local_x_slice],
            jnp.zeros(op.u_dim),
            0.0 if op.face == "seconds" else 0,
            op.bound_params,
            jax,
        )

    if verbose:
        print(f"  ({time.perf_counter() - t0:.3f}s)")


def record_layout(plan, record) -> tuple:
    """``((name, slice, dim), …)`` of the recorded signals: a port's buffer slice, ``None`` for the plant's input."""
    paths = plan.paths
    by_name = {
        f"{'/'.join(paths[sys_id])}:{port_id}": sl
        for (sys_id, port_id), sl in plan.output_slices.items()
    }
    layout = []
    for name in record:
        if name in by_name:
            sl = by_name[name]
            layout.append((name, sl, sl.stop - sl.start))
        elif name == PLANT_INPUT and plan.plant_op is not None:
            layout.append((name, None, int(plan.plant_op.u_dim)))
        else:
            raise KeyError(
                f"no signal {name!r} to record; the loop's signals are "
                f"{sorted(by_name)}{' and ' + repr(PLANT_INPUT) if plan.plant_op else ''}"
            )

    return tuple(layout)


def require_no_record(record):
    """Refuse a record on a run without a running cost: the dense run records a plain run."""
    if record:
        raise ValueError(
            "record= on the per-tick rollout rides the running cost's signal pass: "
            "give running_cost=, or record a plain run with rollout_dense(record=)"
        )


def time_of(op, k, t_k):
    """What a block reads as time at tick ``k``: ``t_k`` in seconds, its own count, or the base count."""
    if op.face == "seconds":
        return t_k
    if op.face == "count":
        return k // op.divisor

    return k


def require_one_period(ks):
    """Refuse a recorded dense run of no period: a record needs one tick to hold at the end sample."""
    if len(ks) < 1:
        raise ValueError(
            "a run that records signals needs at least one period: give tf > t0"
        )


def require_one_plant_period(costs, plant):
    """Refuse a sampled loop whose plant did not take its one period: its stage cost has no owner."""
    if not costs:
        raise ValueError(
            "the loop has no plant integrated inside its period to carry the stage cost "
            "(a plant held exactly, discretize(..., solver='exact'), or on a slower "
            "clock): discretize the plant with solver='rk4' or 'euler' to score the loop"
        )
    if len(costs) != 1:
        raise ValueError(
            f"the loop's plant {getattr(plant, 'sys_id', plant)!r} took {len(costs)} periods "
            "in one tick; the stage cost needs exactly one"
        )
