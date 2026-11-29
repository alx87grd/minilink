"""The problem evaluator: a controller on a problem, compiled once, run to the horizon and scored."""

from __future__ import annotations

import copy
import warnings

import numpy as np

from minilink.core.assembly import is_box
from minilink.core.backends import (
    BACKEND_JAX,
    BACKEND_NUMPY,
    array_module,
    ensure_jax_x64,
)
from minilink.core.compile.evaluators.stepping import require_step_knobs
from minilink.core.compile.plan import PLANT_INPUT
from minilink.core.distributions import child_seed
from minilink.core.options import caller_stacklevel, require_one_of
from minilink.core.params import (
    Batched,
    canonical_tree,
    first_path,
    flat_leaves,
    flatten,
    float_leaves,
    lookup,
    merge_tree,
    prune,
    require_complete,
    require_first,
    set_leaf,
    shared_paths,
    split_path,
    tied,
    with_leaf,
)
from minilink.core.sets import has_finite_face
from minilink.core.trajectory import Trajectory
from minilink.planning.evaluation import (
    RUNNING_COST,
    Evaluation,
    criterion_of,
    diverged_cost_of,
    failure_cost_of,
    problem_leaves,
    register_evaluation_pytree,
    score_run,
)
from minilink.planning.problems import seeds_of, source_id, stack_leaves

BACKENDS = ("auto", BACKEND_JAX, BACKEND_NUMPY)
EPISODE_LENGTH = (
    10.0  # s, the run of a problem with no finite horizon when none is named
)


###############################################################################
# Public API
###############################################################################


class ProblemEvaluator:
    """
    A planning problem and a controller, compiled into one parametric run and its score.

    The loop is the controller closed on the problem's plant (``controller @ plant``,
    every free input held at its port's nominal value), or a built loop whose block
    ``plant`` is the problem's system. One run integrates the loop to the horizon on
    the fixed-step model (``solver``, ``dt``, ``substeps``), records every block
    output, and scores the plant's run by the problem's formula. A held plan (a
    :class:`~minilink.blocks.sources.TrajectorySource` holding each sample, the
    controller of RRT, RRT* and MPPI) enters by the simulator's held-input rule:
    its sample is the plant's input, constant over each step, as
    ``plant.compute_trajectory(u=plan.u, dt=…)`` holds it::

        J = problem.compile(pid, dt=0.01)   # J(p), the closed loop's performance index
        J(J.params)                          # the objective at p, a number
        dJ = jax.grad(J)(J.params)           # its gradient, every leaf of the tree
        report = J.evaluate()                # the Evaluation: rates, spread, the runs
        program = J.program(wrt=["controller.Kp", "controller.Kd"])

    Parameters
    ----------
    problem : PlanningProblem
        The task: plant, cost, sets, horizon, failure switch (and, for a stochastic
        problem, the draws and the criterion).
    controller : System or PlanningSolution
        A controller block (or a solution's controller) closed on the plant, a source
        block (no input) driving the plant's command, or a built loop with a
        ``plant`` block.
    dt : float, optional
        Sample period of the run: the free inputs are held over it and the run is
        recorded on its grid. A sampled controller (``pid % 0.01``, a loop on a
        clock) runs on its own base period: ``dt`` omitted reads it, and a ``dt``
        that differs is refused. A continuous loop with ``dt`` omitted runs on
        its automatic step, the continuous simulator's ``Δt = 0.1 τ_min``
        shortened to divide the run.
    solver : {"rk4", "euler"}
        Integration formula of one step (a sampled loop: its plant's).
    substeps : int, optional
        Integration steps per sample period: 1 by default on a continuous loop;
        on a sampled loop, the plant's steps per base period (``None`` is the
        automatic step, ``⌈Δ / Δt⌉``, the continuous simulator's ``Δt``).
    backend : {"auto", "jax", "numpy"}
        ``"auto"`` is JAX when it is installed and the loop traces on it.
    episode_length : float, optional
        Length of the run of an infinite-horizon problem (by default 10 s,
        announced, rounded up to whole periods of ``dt``).
    n_trials : int, optional
        The draws of a stochastic problem that :meth:`evaluate`, ``J(p)`` and
        :meth:`program` read when a call names none.
    key : int
        The seed of those draws when a call names none.
    """

    def __init__(
        self,
        problem,
        controller,
        dt=None,
        *,
        solver="rk4",
        substeps=None,
        backend="auto",
        episode_length=None,
        n_trials=None,
        key=0,
    ):
        require_one_of("backend", backend, BACKENDS)
        self.adaptive = adaptive_options(solver)
        if self.adaptive is None:
            require_step_knobs(solver, 1 if substeps is None else substeps)
        else:
            backend = require_numpy_for_adaptive(backend)

        # The draws a call reads when it names none
        self.n_trials = n_trials
        self.key = key

        # The task and the loop that runs it: a continuous diagram, or a sampled
        # loop on its own clock, its plant integrated at the step asked; a held
        # plan on a fixed step feeds the plant its samples, held over each step
        self.problem = problem
        self.held_plan = self.adaptive is None and is_held_plan(
            controller_of(controller)
        )
        self.loop = closed_loop_of(problem, controller, held_plan=self.held_plan)
        self.sampled = is_sampled(self.loop)
        if self.sampled:
            dt = sampled_dt_of(self.loop, dt)
            require_loop_knobs(self.adaptive)
            self.loop = plant_stepped(self.loop, solver, substeps)
        self.solver = solver
        self.substeps = 1 if substeps is None else int(substeps)

        # The grid: N periods of dt to the horizon, a continuous loop that names
        # no dt on its automatic step; the default run, announced, ends on a period
        horizon = horizon_of(problem, episode_length)
        if dt is None:
            dt = automatic_dt_of(
                self.loop, EPISODE_LENGTH if horizon is None else horizon
            )
        self.dt = float(dt)
        self.horizon = default_horizon_of(self.dt) if horizon is None else horizon
        self.n_steps = steps_of(self.horizon, self.dt)

        # The loop, compiled once on its backend
        self.backend, self.evaluator = compile_loop(self.loop, backend)

        # The static layout of the run: the plant's state slice, the sources of its
        # input, the recorded signals and the free inputs
        self.plant_slice = self.loop.state_index["plant"]
        self.plant_input = plant_input_sources(self.loop, self.evaluator, self.sampled)
        self.subsystem_ids = tuple(self.loop.subsystems)
        self.start_ids = stateful_subsystems_of(self.loop)
        self.draws = problem.is_stochastic or self.loop.is_random
        self.free_inputs = () if self.held_plan else tuple(self.loop.inputs)
        require_free_names(self.free_inputs, self.subsystem_ids)
        require_no_x0_key(self.loop, self.start_ids)

        # The forms generated once: the run and the batched trial, jitted on JAX
        # at their first call, by batch layout
        self.trials_fn = {}
        self.run_fn = None

        # The run's numbers, taken now: each shared part once at its first path,
        # empty at the others (a later edit of the problem is a new compile's)
        live = self.tree_of_objects()
        self.shared_params = shared_paths(live)
        self.defaults = float_leaves(prune(live, self.shared_params))

        # The failure cost and the cost bound at the compile's numbers (a call at
        # other numbers computes its own)
        self.failure_cost = failure_cost_of(
            problem, self.horizon, None, problem.discount_rate
        )
        self.cost_bound = diverged_cost_of(
            problem, self.horizon, self.failure_cost, None, problem.discount_rate
        )

        # "auto" keeps JAX only when the whole score traces (the cost and the sets too)
        if backend == "auto" and self.backend == BACKEND_JAX and not self.traces():
            self.backend, self.evaluator = compile_loop(self.loop, BACKEND_NUMPY)

    @property
    def params(self) -> dict:
        """The run's numbers as one nested tree, taken at the compile: a copy, the tree a call edits (:meth:`tree_of_objects`)."""
        return copy.deepcopy(self.defaults)

    def tree_of_objects(self) -> dict:
        """
        The run's parameters as one nested tree, read from the objects.

        ``{block_id: block params}`` for every block of the loop, a stateful block
        other than the plant with its start as the leaf ``"x0"`` (``controller.x0``,
        ``observer.x0``; the plant's start is the problem's ``x0``); the
        problem's own leaves (``"cost"``, the parameters of the sets that hold any by
        role, ``"x0"``, ``"discount_rate"``); a sampled loop's held outputs'
        start ``"hold_x0"`` when a block fires slower than the base tick; and each
        free input of the loop at its nominal value. Every leaf a float array, so ``jax.grad`` differentiates
        the whole tree.
        """
        loop = self.loop
        problem = self.problem

        tree = {sys_id: loop.subsystems[sys_id].params for sys_id in self.subsystem_ids}
        for sys_id in self.start_ids:
            block = loop.subsystems[sys_id]
            tree[sys_id] = {**(block.params or {}), "x0": block.x0}
        tree.update(problem_leaves(problem))
        if getattr(loop, "hold_dim", 0):
            tree["hold_x0"] = loop.hold_x0
        for port in self.free_inputs:
            tree[port] = loop.inputs[port].nominal_value

        return tree

    def trajectory(self, params=None, key=None) -> Trajectory:
        """
        One run of the loop, every block output recorded: the loop's trajectory.

        ``params`` is ``None`` (the numbers taken at the compile) or the complete tree of :attr:`params`, edited;
        ``key=None`` is the nominal run (a stochastic problem at its mean start).
        The plant's run is ``traj.of("plant")``.
        """
        params = self.merged(params)

        # The nominal run, or the draw of one trial
        if key is None:
            x0, params = params["x0"], params
        else:
            x0, params = self.realize(params, key, 1)
            x0 = x0[0]
            params = take_trial(params, 0)

        # One jitted run on JAX (its scan and its recorded signals one dispatch)
        if self.backend == BACKEND_JAX and self.adaptive is None:
            return self.run_compiled(params, x0)

        return self.run(tied(params, self.shared_params), x0)

    def __call__(self, params=None, key=None, n_trials=None):
        """``J(p)``: the objective of :meth:`evaluate` at ``params``, so ``jax.grad(J)(J.params)`` is its gradient."""
        return self.evaluate(params, key, n_trials).objective

    def evaluate(self, params=None, key=None, n_trials=None, *, trajectories=False):
        """
        The :class:`Evaluation` of the loop on the problem: one run, or ``n_trials`` draws.

        A deterministic problem is one run (``n_trials`` 1 or unset); a stochastic
        problem draws ``n_trials`` starts and parameter overrides from ``key``
        (unset: the compile's). On JAX the whole evaluation traces, so
        ``jax.grad`` of ``.objective`` gives the gradient with respect to every
        leaf of ``params``. ``trajectories=True`` keeps the runs' trajectories in
        :attr:`Evaluation.trajectories` (outside a trace).
        """
        params = self.merged(params)
        key, n_trials = self.draws_of(key, n_trials)

        # The draws, the cost of a failure and the cost bound of a run not finite,
        # then the runs and their scores, batched on JAX
        x0s, trial_params = self.realize(params, key, n_trials)
        failure_cost, bound = self.failure_cost_and_bound(params)
        rows, runs = self.run_trials(
            trial_params, x0s, trajectories, failure_cost, bound
        )

        return Evaluation(
            **rows,
            x0=x0s,
            trajectories=runs,
            criterion=criterion_of(self.problem),
        )

    def program(self, wrt, bounds=None, key=None, n_trials=None, *, params=None):
        """
        The tuning program over the leaves ``wrt``: ``min_z J(z)`` with the declared sets as rows.

        ``J(z)`` is the objective of :meth:`evaluate` with the leaves named by
        ``wrt`` (dotted paths into :attr:`params`, as ``"controller.Kp"``) read
        from ``z`` and every other leaf at its current value; the draws are
        realized once, from ``key`` (unset: the compile's). The constraint rows ``g(z) ≥ 0`` are the
        per-trial feasibility margin when ``X`` or ``U`` is bounded and the
        reachability margin when ``Xf`` is set. ``bounds`` maps a path to
        ``(lower, upper)`` (``None`` for an open side). ``params`` is the base
        point, ``None`` or the complete tree of :attr:`params` edited (the leaves
        not tuned keep its values; the start ``z0`` reads the tuned ones).

        Three caveats of the failure switch: the failure cost is a step, with no
        gradient; with sets declared it counts beside their rows; with the switch
        off, one diverging trial makes ``J`` infinite and a line search fails, so a
        search that may cross into unstable gains sets ``penalize_failure=True``. A smooth
        alternative for gradient tuning is a penalty term in the cost,
        ``cost + w * X.as_cost()``, with ``X`` left undeclared.
        """
        # Lazy import: the optimization package loads with its first program
        from minilink.optimization.mathematical_program import MathematicalProgram

        wrt = self.tuned_paths(wrt)
        require_no_seed(wrt)
        for path in bounds or {}:
            require_first(path, self.shared_params)
        if tunes(wrt, "x0") and self.problem.is_stochastic:
            raise ValueError(
                "cannot put 'x0' in wrt on a stochastic problem: the starts are drawn"
            )

        base = self.merged(params)
        z0 = self.pack(base, wrt)
        key, n_trials = self.draws_of(key, n_trials)
        rows = declared_rows(self.problem)

        # The draws, the failure cost and the cost bound stay fixed when no tuned leaf
        # moves the start or the cost
        freeze = not tunes(wrt, "x0") and not tunes(wrt, "cost", self.shared_params)
        if freeze:
            x0s, trial_params = self.realize(base, key, n_trials)
            failure_cost, bound = self.failure_cost_and_bound(base)
            batched = isinstance(trial_params, Batched)
            frozen_tree = trial_params.tree if batched else trial_params
            frozen_axes = trial_params.axes if batched else None

            def overlay(z):
                tree = self.unpack(z, wrt, frozen_tree)
                return Batched(tree, frozen_axes) if batched else tree

            def report_of(z):
                trial_rows, _ = self.run_trials(
                    overlay(z), x0s, False, failure_cost, bound
                )
                return Evaluation(
                    **trial_rows,
                    x0=x0s,
                    trajectories=None,
                    criterion=criterion_of(self.problem),
                )

        else:

            def report_of(z):
                return self.evaluate(self.unpack(z, wrt, base), key, n_trials)

        def J(z):
            return report_of(z).objective

        def g(z):
            report = report_of(z)
            xp = array_module(report.J)
            return xp.concatenate([getattr(report, row) for row in rows])

        # The objective's gradient, by reverse mode on JAX
        grad_J = None
        if self.backend == BACKEND_JAX:
            jax = ensure_jax_x64()
            grad_J = jax.grad(J)

        lower, upper = box_of(bounds, wrt, base)
        warn_if_infinite(J(z0), self.problem)

        return MathematicalProgram(
            n_z=z0.size,
            J=J,
            g=g if rows else None,
            lower=lower,
            upper=upper,
            grad_J=grad_J,
            backend=self.backend,
            metadata={"wrt": wrt, "rows": rows},
            z0=z0,
        )

    def pack(self, params, wrt) -> np.ndarray:
        """The leaves of ``params`` named by ``wrt``, flattened into one vector ``z``."""
        wrt = self.tuned_paths(wrt)
        xp = array_module(*(lookup(params, path) for path in wrt))

        leaves = [xp.reshape(lookup(params, path), (-1,)) for path in wrt]

        return xp.concatenate(leaves)

    def unpack(self, z, wrt, params=None) -> dict:
        """``params`` (default :attr:`params`) with the leaves named by ``wrt`` read from ``z``."""
        wrt = self.tuned_paths(wrt)
        tree = self.params if params is None else params

        # Each leaf takes the next size(leaf) entries of z, in the leaf's shape
        start = 0
        for path in wrt:
            shape = np.shape(lookup(tree, path))
            size = int(np.prod(shape))
            tree = with_leaf(tree, path, z[start : start + size].reshape(shape))
            start += size

        return tree

    def live_plot(
        self,
        wrt,
        *,
        params=None,
        signals=("x", "u"),
        every=1,
        pause=0.01,
        renderer="matplotlib",
    ):
        """
        A progress callback ``callback(z, J, t)`` for :meth:`Optimizer.solve` that redraws the closed-loop trajectory every ``every``-th iterate.

        At each drawn step it unpacks ``z`` into ``wrt`` on ``params``, runs
        :meth:`trajectory`, and updates the live figure of ``self.problem.sys``.
        """
        # Lazy import: the graphics load on first use, not with the core
        from minilink.planning.trajectory_optimization.live_plot import (
            LiveTrajectoryPlotCallback,
        )

        wrt = self.tuned_paths(wrt)
        base = self.merged(params)
        plotter = LiveTrajectoryPlotCallback(
            self.problem.sys,
            signals=signals,
            every=every,
            pause=pause,
            renderer=renderer,
        )
        step = 0

        def callback(z, J, _t):
            nonlocal step
            if step % plotter.every == 0:
                tree = self.unpack(z, wrt, base)
                traj = self.trajectory(tree).of("plant")
                gains = ", ".join(
                    f"{path.split('.')[-1]}={float(val):.3f}"
                    for path, val in zip(wrt, np.asarray(z).reshape(-1))
                )
                title = f"iteration {step}  cost {float(J):.4g}  ({gains})"
                plotter.draw(traj, title)
            step += 1

        callback.plotter = plotter
        return callback

    ###########################################################################
    # Internal machinery
    ###########################################################################

    def tuned_paths(self, wrt):
        """``wrt`` as a tuple of paths, each refused when it runs through another path of a shared part (:func:`require_first`)."""
        wrt = paths_of(wrt)
        for path in wrt:
            require_first(path, self.shared_params)

        return wrt

    def draws_of(self, key, n_trials):
        """The ``(key, n_trials)`` a call runs on: its own, else the compile's."""
        key = self.key if key is None else key
        n_trials = self.n_trials if n_trials is None else n_trials

        return key, trials_of(self.draws, n_trials)

    def merged(self, params):
        """The tree a call runs on: the compile's numbers for ``None``, else ``params`` checked complete against them, each leaf in its default's dtype and shape (one trace for every value)."""
        defaults = self.defaults
        if params is None:
            return defaults
        require_complete(params, defaults, shared=self.shared_params)

        return canonical_tree(params, defaults)

    def run_compiled(self, params, x0):
        """:meth:`run` jitted once, at its first call: the recorded run in one dispatch."""
        jax = ensure_jax_x64()

        if self.run_fn is None:
            self.run_fn = jax.jit(
                lambda p, start: self.run(tied(p, self.shared_params), start)
            )

        return self.run_fn(params, np.asarray(x0, dtype=float))

    def failure_cost_and_bound(self, params):
        """
        The cost of a failure and the cost bound of a run not finite, at the cost's numbers of ``params``.

        The compile's numbers give the bound taken at the build; a tree with other
        cost weights or another discount rate computes its own for this call
        (each bound samples ``g`` over the boxes). Under a trace the weights have
        no value, and the bound is the compile's (a failure cost is a step: it
        carries no gradient).
        """
        if params is self.defaults:
            return self.failure_cost, self.cost_bound
        problem = self.problem
        params = tied(params, self.shared_params)
        cost_params = params.get("cost")
        rate = params.get("discount_rate", problem.discount_rate)
        if numbers_key(cost_params) is None or not is_concrete_number(rate):
            return self.failure_cost, self.cost_bound

        failure_cost = failure_cost_of(problem, self.horizon, cost_params, float(rate))
        bound = diverged_cost_of(
            problem, self.horizon, failure_cost, cost_params, float(rate)
        )

        return failure_cost, bound

    def realize(self, params, key, n_trials):
        """
        The trials' starts ``(n_trials, n)`` and parameters (one tree, a leading trial axis where drawn).

        A stochastic problem draws the starts and its laws from ``key``, and each
        trial ``i`` realizes the loop's random blocks under
        ``child_seed(key, "trial i")``, whether they are the problem's sources or
        blocks of the loop itself (a block's own seed is only its default
        realization, never an evaluation's): an integer key gives the
        same draws on NumPy and JAX. A run with nothing random is the one run.
        """
        problem = self.problem
        loop = self.loop
        xp = array_module(params["x0"])

        # Nothing random: the one start, the parameters as they are
        if not self.draws:
            return xp.reshape(params["x0"], (1, -1)), params

        # x0 ~ p(x0), each law and each source's seed, n_trials times: one tree,
        # drawn on the host from an integer key whatever the backend; a point
        # start, the same for every trial
        overrides = {}
        x0s = xp.tile(xp.asarray(params["x0"], dtype=float), (n_trials, 1))
        if problem.is_stochastic:
            tree = problem.realize(key, n_trials)
            if problem.start_law is not None:
                x0s = tree["x0"]
            for path in problem.drawn_paths()[1:]:
                set_leaf(overrides, path, lookup(tree, path))

        # Each trial's seeds of the loop's random blocks override theirs
        if loop.is_random:
            seeds = trial_seeds(loop, key, n_trials)
            if self.shared_params:
                for path, leaf in flatten(seeds):
                    set_leaf(overrides, first_path(path, self.shared_params), leaf)
            else:
                overrides = merge_tree(overrides, seeds)

        axes = merge_tree(axes_like(params, None), axes_like(overrides, 0))

        return x0s, Batched(merge_tree(params, overrides), axes)

    def loop_start(self, params, x0, xp):
        """The loop's start ``x(0)``: the plant at ``x0``, every other stateful block at its ``x0`` leaf, the held outputs at the ``hold_x0`` leaf."""
        pieces = []
        for sys_id in self.subsystem_ids:
            if sys_id == "plant":
                pieces.append(xp.reshape(xp.asarray(x0, dtype=float), (-1,)))
            elif sys_id in self.start_ids:
                pieces.append(xp.reshape(params[sys_id]["x0"], (-1,)))
        if "hold_x0" in params:
            pieces.append(xp.reshape(params["hold_x0"], (-1,)))

        x0_loop = xp.concatenate(pieces)

        return x0_loop

    def run(self, params, x0) -> Trajectory:
        """One run of the loop from the plant state ``x0``: the loop's trajectory, signals recorded."""
        ev = self.evaluator
        loop = self.loop
        xp = array_module(x0, *flat_leaves(params))
        dt = self.dt
        N = self.n_steps

        # The loop's start: each block's x0 leaf, the plant's slice at x0
        x0_loop = self.loop_start(params, x0, xp)

        # The loop's input at every sample: the free inputs held at their
        # parameters, or a held plan's samples; row k is held over period k
        t0 = params["t0"]
        ts = t0 + xp.arange(N + 1) * dt
        us = self.boundary_inputs(params, ts, xp)
        u_seq = us[:N]

        # x_{k+1} = Φ(x_k, u, t_k), t_k = t0 + k dt, k = 0 … N − 1, with the
        # plant's stage cost integrated beside the state; or the adaptive
        # integral reported on that grid
        loop_params = {
            sys_id: subsystem_params_of(loop, params, sys_id)
            for sys_id in self.subsystem_ids
        }
        loop_params = integer_seeds(loop, loop_params)
        if ev.shared_params:
            loop_params = prune(loop_params, ev.shared_params)
        rate = self.cost_rate(params)
        if self.sampled:
            xs, running, signals = ev.rollout_with_cost(
                x0_loop, u_seq, loop_params, rate, n_steps=N, t0=t0, signals=True
            )
        elif self.adaptive is None:
            xs, running = ev.rollout_with_cost(
                x0_loop,
                u_seq,
                t0,
                dt,
                loop_params,
                rate,
                solver=self.solver,
                substeps=self.substeps,
                n_steps=N,
            )
        else:
            f_aug = ev.rhs_with_cost(loop_params, "plant", rate)
            z0 = xp.concatenate([xp.asarray(x0_loop, dtype=float), xp.zeros(1)])
            zs = integrate_adaptive(f_aug, z0, us[0], ts, self.adaptive)
            xs, running = zs[:, :-1], zs[:, -1]

        # Every block output at every sample, and the plant's input among them: a
        # sampled loop's from the run's own signal pass
        if not self.sampled:
            signals = signals_along(ev, xs, us, ts, loop_params)
        u_plant = gather_samples(self.plant_input, signals, us, xp)

        recorded = {
            f"{signal_name_of(ev, sys_id, self.sampled)}:{port}": signals[:, sl].T
            for (sys_id, port), sl in ev.plan.output_slices.items()
        }
        recorded[PLANT_INPUT] = u_plant.T
        recorded[RUNNING_COST] = xp.reshape(running, (1, -1))

        return Trajectory(
            t=ts,
            x=xs.T,
            u=us.T,
            signals=recorded,
            roles={"plant": {"x": self.plant_slice, "u": PLANT_INPUT}},
        )

    def cost_rate(self, params):
        """The plant's discounted cost rate ``e^{−ρ(τ − t0)} g(x, u, τ)`` on the run's tree: the integrand the run carries; ``0`` without a cost."""
        cost = self.problem.cost
        cost_params = params["cost"]
        rho = params["discount_rate"]
        t0 = params["t0"]

        # Without a cost the run costs nothing: a feasibility question, judged on X, U and Xf
        if cost is None:
            return lambda x, u, tau: 0.0 * tau

        g = cost.g

        # ċ = e^{−ρ(τ − t0)} g(x_plant, u_plant, τ)
        def rate(x, u, tau):
            xp = array_module(x, u, tau)
            c_dot = xp.exp(-rho * (tau - t0)) * g(x, u, tau, cost_params)
            return c_dot

        return rate

    def traces(self) -> bool:
        """Whether one trial's score traces on JAX (the loop does; the cost, ``X``, ``U`` and ``Xf`` may not)."""
        jax = ensure_jax_x64()
        params = self.params
        x0 = np.asarray(self.problem.x0, dtype=float)

        # An abstract trace of the run and its score: no compile, no numbers
        try:
            failure_cost = failure_cost_of(self.problem, self.horizon)
            bound = diverged_cost_of(self.problem, self.horizon, failure_cost)
            jax.eval_shape(
                lambda p, x0: self.score(p, x0, False, failure_cost, bound)[0],
                params,
                x0,
            )
        except (TypeError, jax.errors.JAXTypeError, jax.errors.ConcretizationTypeError):
            return False

        return True

    def held_inputs(self, params, xp):
        """The loop's boundary input: each free input's parameter, stacked in port order."""
        if not self.free_inputs:
            return xp.zeros(0)

        return xp.concatenate(
            [xp.reshape(params[port], (-1,)) for port in self.free_inputs]
        )

    def boundary_inputs(self, params, ts, xp):
        """
        The loop's input at the samples ``ts``, ``(N + 1, m)``: the free inputs held, or a held plan's samples.

        A held plan's sample over the step ``[t_k, t_k + dt)`` is its value read
        at the step's middle (so a rounding of ``t_k`` never reads the sample
        before), the last at ``t_N``: on the plan's own grid, its ``u_k``.
        """
        if not self.held_plan:
            u = self.held_inputs(params, xp)
            us = xp.broadcast_to(u, (ts.shape[0], u.size))
            return us

        plan = self.loop.subsystems["controller"]
        dt = self.dt
        no_signal = xp.zeros(0)

        # u_k = π(t_k + dt/2), k = 0 … N − 1, and u_N = π(t_N)
        t_read = xp.concatenate([ts[:-1] + 0.5 * dt, ts[-1:]])
        u = plan.h(no_signal, no_signal, t_read, params["controller"])
        us = u.T

        return us

    def score(self, params, x0, trajectories, failure_cost, bound):
        """One trial's row of the record (and its trajectory when ``trajectories``), on its tree tied after every draw and ``z`` are written."""
        params = tied(params, self.shared_params)
        traj = self.run(params, x0)
        plant_run = traj.of("plant")

        row = score_run(
            self.problem,
            plant_run,
            horizon=self.horizon,
            params=params,
            failure_cost=failure_cost,
            cost_bound=bound,
            running_cost=traj.signals[RUNNING_COST][0],
        )

        return row, (traj if trajectories else None)

    def run_trials(self, params, x0s, trajectories, failure_cost, bound):
        """The rows of every trial: a ``vmap`` on JAX, a loop on NumPy."""
        if self.backend == BACKEND_JAX:
            return self.run_trials_jax(params, x0s, trajectories, failure_cost, bound)

        return self.run_trials_numpy(params, x0s, trajectories, failure_cost, bound)

    def run_trials_jax(self, params, x0s, trajectories, failure_cost, bound):
        """The trials as one ``vmap`` of the run, jitted once per batch layout."""
        jax = ensure_jax_x64()
        register_evaluation_pytree()

        # The batched axes: a drawn leaf carries the trial axis, the others are shared;
        # one jitted form per layout, a structure
        tree, axes = batch_axes(params)
        layout = (trajectories, tree_signature(axes))
        if layout not in self.trials_fn:
            batched = jax.vmap(
                lambda p, x0, c, b: self.score(p, x0, trajectories, c, b),
                in_axes=(axes, 0, None, None),
            )
            self.trials_fn[layout] = jax.jit(batched)

        rows, trajs = self.trials_fn[layout](tree, x0s, failure_cost, bound)

        return rows, unbatch(trajs, x0s.shape[0]) if trajectories else None

    def run_trials_numpy(self, params, x0s, trajectories, failure_cost, bound):
        """The trials one at a time, stacked into the record's arrays."""
        rows, trajs = [], []
        for i, x0 in enumerate(x0s):
            row, traj = self.score(
                take_trial(params, i), x0, trajectories, failure_cost, bound
            )
            rows.append(row)
            trajs.append(traj)

        stacked = {name: np.stack([row[name] for row in rows]) for name in rows[0]}

        return stacked, (trajs if trajectories else None)


def controller_of(controller):
    """The block itself, or the controller of a :class:`~minilink.planning.results.PlanningSolution`."""
    # A real cycle: results imports Evaluation from this module
    from minilink.planning.results import PlanningSolution

    if isinstance(controller, PlanningSolution):
        return controller.controller

    return controller


def closed_loop_of(problem, controller, *, held_plan=False):
    """The loop a :class:`ProblemEvaluator` runs: ``controller`` closed on the problem's plant.

    A built loop (a diagram with a block ``plant`` of the plant's state size) is
    taken as it is; a solution gives its controller; a source block (no input) drives
    the plant's command (a ``held_plan`` sits beside the plant, whose command is
    the loop's input ``"plan"``, fed by the run); any other block is closed by
    ``controller @ plant``.
    """
    # Lazy imports: the composition tools and the results load with the first loop
    from minilink.core.closed_loop import closed_loop
    from minilink.core.diagram import DiagramSystem
    from minilink.core.discrete.step_diagram import StepDiagramSystem
    from minilink.core.discrete.step_system import StepSystem

    plant = problem.sys
    controller = controller_of(controller)

    require_continuous_or_clocked(controller)
    is_loop = isinstance(controller, (DiagramSystem, StepDiagramSystem))
    if is_loop and "plant" in controller.subsystems:
        require_plant_subsystem(controller, plant)
        require_no_problem_sources(problem)
        return controller
    if isinstance(plant, StepSystem):
        raise TypeError(
            "the problem's system is a discrete-time StepSystem: the evaluator runs "
            "a continuous loop"
        )
    sources = dict(problem.disturbances)
    if int(controller.m) == 0:
        return with_sources(open_loop_of(controller, plant, held_plan), sources)

    # The loop closed_loop builds with the same sources: d and n under its role names
    loop = closed_loop(
        controller,
        plant,
        disturbance=sources.pop("d", False),
        noise=sources.pop("n", False),
    )

    return with_sources(loop, sources)


###############################################################################
# Internal machinery
###############################################################################


def adaptive_options(solver):
    """The SciPy method and tolerances of an adaptive solver label (``"scipy"`` …), or ``None`` for a step."""
    # Lazy import: the simulator's labels load with the first adaptive run
    from minilink.simulation.simulator import _USER_SOLVER_MODES

    if solver not in _USER_SOLVER_MODES or _USER_SOLVER_MODES[solver][0] != "scipy":
        return None

    options = dict(_USER_SOLVER_MODES[solver][1])
    options.pop("use_jac", None)

    return options


def require_numpy_for_adaptive(backend):
    """An adaptive run integrates on NumPy (SciPy): ``"auto"`` resolves to it, JAX is refused."""
    if backend == BACKEND_JAX:
        raise ValueError(
            "an adaptive solver integrates with SciPy on NumPy: pass backend='numpy' "
            "(or 'auto'), or a step solver ('rk4', 'euler') for a traceable run"
        )

    return BACKEND_NUMPY


def integrate_adaptive(f, x0, u, ts, options):
    """``x(t_k)`` on the grid ``ts`` by SciPy's adaptive integrator, the input ``u`` held: ``(N + 1, n)``."""
    # Lazy import: SciPy's integrators load with the first adaptive run
    from scipy.integrate import solve_ivp

    # ẋ = f(x, u, t) from x(0) = x₀, reported at the samples
    solution = solve_ivp(
        lambda t, x: f(x, u, t),
        (float(ts[0]), float(ts[-1])),
        np.asarray(x0, dtype=float),
        t_eval=np.asarray(ts, dtype=float),
        **options,
    )

    return solution.y.T


def compile_loop(loop, backend):
    """``(backend, evaluator)`` of the loop: JAX when asked, or when ``"auto"`` and it traces."""
    # Lazy import: the compiler loads with the first evaluator
    from minilink.core.compile.compiler import compile_auto

    if backend == "auto":
        backend, evaluator = compile_auto(loop)
    else:
        evaluator = loop.compile(backend=backend)
    if backend == BACKEND_JAX:
        ensure_jax_x64()

    return backend, evaluator


def open_loop_of(source, plant, held_plan=False):
    """A source block driving the plant's command: the loop ``{"controller", "plant"}``; a held plan's command the loop's input ``"plan"``."""
    # Lazy imports: the diagram tools load with the first loop
    from minilink.core.diagram import DiagramSystem
    from minilink.core.roles import command_port

    loop = DiagramSystem()
    loop.add_subsystem(source, "controller")
    loop.add_subsystem(plant, "plant")
    if held_plan:
        loop.expose_input("plan", [("plant", command_port(plant))])
    else:
        loop.connect(
            "controller", next(iter(source.outputs)), "plant", command_port(plant)
        )
    loop.name = f"{source.name} >> {plant.name}"

    return loop


def is_held_plan(controller) -> bool:
    """Whether ``controller`` is a held open-loop plan: a :class:`~minilink.blocks.sources.TrajectorySource` holding each sample."""
    # Lazy import: the blocks load with the first loop
    from minilink.blocks.sources import TrajectorySource

    return isinstance(controller, TrajectorySource) and controller.hold == "zoh"


def with_sources(loop, sources):
    """The loop with each disturbance source wired onto its plant port, under its block id (:func:`~minilink.planning.problems.source_id`)."""
    for port, block in sources.items():
        sys_id = source_id(port)
        loop.add_subsystem(block, sys_id)
        loop.connect(sys_id, next(iter(block.outputs)), "plant", port)

    return loop


def require_no_problem_sources(problem):
    """Refuse the problem's disturbance sources on a loop built by hand: that loop wires its own."""
    if problem.disturbances:
        raise ValueError(
            f"the problem's disturbances {sorted(problem.disturbances)} cannot be wired "
            "into a loop built by hand: wire the source blocks in the loop, or pass "
            "the controller and let the problem close the loop"
        )


def require_continuous_or_clocked(controller):
    """Refuse a tick law with no clock: the loop runs in seconds, continuous or on a clock."""
    # Lazy import: the system module imports the compile chain, which loads after this one
    from minilink.core.discrete.step_system import StepSystem

    if isinstance(controller, StepSystem) and controller.sample_period is None:
        raise TypeError(
            f"{getattr(controller, 'name', controller)!r} is a tick law with no clock: "
            "put it on one (controller % dt) and the loop runs on that clock"
        )


def is_sampled(loop) -> bool:
    """Whether the loop is a sampled diagram, run on its own clock."""
    # Lazy import: the sampled diagram loads with the first sampled loop
    from minilink.core.discrete.sampled_diagram import SampledDiagramSystem

    return isinstance(loop, SampledDiagramSystem)


def sampled_dt_of(loop, dt):
    """A sampled loop's period: its base period, ``dt`` omitted or equal to it; else refused."""
    base = loop.sample_period
    if dt is not None and abs(float(dt) - base) > 1e-12 * base:
        raise ValueError(
            f"the loop runs on its own clock, Δ = {base:g} s: omit dt, or pass dt={base:g}"
        )

    return base


def require_loop_knobs(adaptive):
    """Refuse an adaptive solver on a sampled loop: its plant steps a fixed number of times per period."""
    if adaptive is not None:
        raise ValueError(
            "a sampled loop integrates its plant in fixed steps inside each period: "
            "pass solver='rk4' or 'euler' and substeps="
        )


def plant_stepped(loop, solver, substeps):
    """The sampled loop with its plant at ``substeps`` steps of ``solver`` per period; as is when the knobs are the defaults."""
    # Lazy import: the sampled diagram loads with the first sampled loop
    from minilink.core.discrete.sampled_diagram import with_plant_steps

    solver = None if solver == "rk4" else solver
    if solver is None and substeps is None:
        return loop

    return with_plant_steps(loop, substeps=substeps, solver=solver)


def automatic_dt_of(loop, horizon):
    """
    A continuous loop's period when it names none: its automatic step, shortened to divide the run.

    ``Δt`` is the continuous simulator's automatic step of the loop
    (:func:`~minilink.core.system.automatic_step_of`, ``0.1 τ_min``), and
    ``dt = horizon / ⌈horizon / Δt⌉``, the largest step under it that ends on the horizon.
    """
    # A real cycle: the system module imports the compile chain, which loads after this one
    from minilink.core.system import automatic_step_of

    step = automatic_step_of(loop.solver_info)

    # n = ⌈horizon / Δt⌉ periods, a multiple landing on its round despite the division
    n = max(1, int(np.ceil(horizon / step - 1e-9)))
    dt = horizon / n

    return dt


def require_plant_subsystem(loop, plant):
    """Refuse a built loop whose ``plant`` block is not the problem's plant."""
    block = loop.subsystems["plant"]
    if block is not plant and int(block.n) != int(plant.n):
        raise ValueError(
            "the loop's block 'plant' must be the problem's system (or a box with its "
            f"state): it has n={int(block.n)}, the problem's system n={int(plant.n)}"
        )


def plant_input_sources(loop, evaluator, sampled=False):
    """The sources of the plant's input, port by port: ``(kind, where, dim)``.

    ``kind`` is ``"signal"`` (a block output, ``where`` its slice in the signal
    buffer), ``"input"`` (a free input of the loop, ``where`` its slice in the
    loop's input) or ``"nominal"`` (an unconnected port, ``where`` its value).
    """
    plant = loop.subsystems["plant"]
    wires = loop.connections.get("plant", {})
    output_slices = evaluator.plan.output_slices

    sources = []
    for port_id, port in plant.inputs.items():
        dim = int(port.dim)
        if wires.get(port_id) is None:
            sources.append(("nominal", np.asarray(port.nominal_value, float), dim))
            continue

        src_id, src_port = wires[port_id]
        if src_id == "input":
            sources.append(("input", loop.get_input_port_slice(src_port), dim))
        elif sampled:
            path, leaf_port = leaf_source(loop, src_id, src_port)
            sources.append(
                ("signal", evaluator.plan.output_slice_of(path, leaf_port), dim)
            )
        else:
            sources.append(("signal", output_slices[(src_id, src_port)], dim))

    return tuple(sources)


def leaf_source(diagram, sys_id, port_id, prefix=()):
    """The leaf block's path and port behind a block's output: a box's boundary output followed in."""
    block = diagram.subsystems[sys_id]
    if not is_box(block):
        return (*prefix, sys_id), port_id

    inner_id, inner_port = block.connections["output"][port_id]

    return leaf_source(block, inner_id, inner_port, (*prefix, sys_id))


def signal_name_of(ev, sys_id, sampled):
    """A recorded block's name: its id, or its path through the boxes of a sampled loop."""
    if not sampled:
        return sys_id

    return "/".join(ev.plan.paths[sys_id])


def signals_along(ev, xs, us, ts, params):
    """Every block output at every sample, shape ``(N + 1, n_signals)``: ``vmap`` on JAX."""
    xp = array_module(xs)
    if xp is np:
        return xp.stack([ev.signals(x, u, t, params) for x, u, t in zip(xs, us, ts)])

    jax = ensure_jax_x64()
    return jax.vmap(lambda x, u, t: ev.signals(x, u, t, params))(xs, us, ts)


def gather_samples(sources, signals, us, xp):
    """The plant's input at every sample, ``(N + 1, m)``, from its port sources."""
    n_samples = signals.shape[0]

    pieces = []
    for kind, where, dim in sources:
        if kind == "signal":
            pieces.append(signals[:, where])
        elif kind == "input":
            pieces.append(us[:, where])
        else:
            pieces.append(xp.broadcast_to(xp.asarray(where), (n_samples, dim)))

    return xp.concatenate(pieces, axis=1)


def is_concrete_number(value) -> bool:
    """Whether ``value`` is a number with a value on the host (a traced one has none)."""
    try:
        float(value)
    except TypeError:  # a tracer cannot be concretized
        return False

    return True


def horizon_of(problem, episode_length):
    """The length of a run: the finite horizon, else ``episode_length``; ``None`` when neither is given (the default run)."""
    if problem.horizon_kind() == "finite":
        return float(problem.horizon)
    if episode_length is None:
        return None

    return float(episode_length)


def default_horizon_of(dt):
    """The default run of a problem with no finite horizon, announced: 10 s, rounded up to whole periods of ``dt`` when ``dt`` does not divide it."""
    # N = 10 s / dt periods when dt divides 10 s, else N = ⌈10 s / dt⌉ and T = N dt
    n_steps = int(round(EPISODE_LENGTH / dt))
    if abs(n_steps * dt - EPISODE_LENGTH) <= 1e-9 * EPISODE_LENGTH:
        horizon = EPISODE_LENGTH
        rounded = ""
    else:
        n_steps = int(np.ceil(EPISODE_LENGTH / dt))
        horizon = n_steps * dt
        rounded = f" ({EPISODE_LENGTH:g} s rounded up to whole periods of dt={dt:g} s)"

    # A default that sets what is scored is announced
    warnings.warn(
        f"the problem has no finite horizon, so the evaluation uses a default "
        f"horizon: the run is scored over {horizon:g} s{rounded}. Give the problem "
        "a horizon to choose it (or pass episode_length= where the call takes it)",
        stacklevel=caller_stacklevel(),
    )

    return horizon


def steps_of(horizon, dt):
    """The number of periods of ``dt`` in ``horizon``; refuse a ``dt`` that does not divide it."""
    if not dt > 0.0:
        raise ValueError(f"dt must be positive, got {dt!r}")

    n_steps = int(round(horizon / dt))
    if n_steps < 1 or abs(n_steps * dt - horizon) > 1e-9 * max(1.0, horizon):
        raise ValueError(
            f"dt={dt!r} must divide the horizon {horizon!r} into a whole number of periods"
        )

    return n_steps


def trials_of(draws, n_trials):
    """The number of runs: one when nothing is random, ``n_trials`` (required) when the problem or the loop draws."""
    if not draws:
        if n_trials not in (None, 1):
            raise ValueError(
                "a deterministic problem is one run: n_trials must be 1 or unset, "
                f"got {n_trials!r}"
            )
        return 1

    if n_trials is None:
        raise ValueError(
            "a stochastic problem (or a loop with a random block) needs n_trials, "
            "the number of draws"
        )

    return int(n_trials)


def require_no_seed(wrt):
    """Refuse a seed among the tuned leaves: an integer leaf, never a decision."""
    seeds = [path for path in wrt if split_path(path)[-1] == "seed"]
    if seeds:
        raise ValueError(
            f"cannot put {seeds} in wrt: a seed is an integer leaf, a parameter of the "
            "program, never a decision; fix it, or average over seeds with n_trials"
        )


def numbers_key(tree):
    """A hashable key of the values of a tree's leaves, ``None`` when one has no value (a tracer)."""
    entries = []
    for path, leaf in flatten(tree or {}):
        try:
            value = np.asarray(leaf, dtype=float)
        except TypeError:  # a tracer has no value
            return None
        entries.append((path, value.shape, value.tobytes()))

    return tuple(entries)


def stateful_subsystems_of(loop):
    """The ids of the loop's blocks other than the plant that hold a state: each has an ``x0`` leaf."""
    return tuple(
        sys_id
        for sys_id, block in loop.subsystems.items()
        if sys_id != "plant" and block.n > 0
    )


def require_no_x0_key(loop, start_ids):
    """Refuse a stateful block whose own params name ``"x0"``: the tree's ``x0`` leaf is its start."""
    for sys_id in start_ids:
        if "x0" in (loop.subsystems[sys_id].params or {}):
            raise ValueError(
                f"the block {sys_id!r} has a parameter named 'x0', the name of its "
                "start in the evaluator's tree: rename the parameter"
            )


def subsystem_params_of(loop, params, sys_id):
    """A block's entry of the run's tree as the block reads it: its ``x0`` leaf taken out."""
    entry = params[sys_id]
    if not isinstance(entry, dict) or "x0" not in entry:
        return entry

    rest = {key: value for key, value in entry.items() if key != "x0"}
    if not rest and loop.subsystems[sys_id].params is None:
        return None

    return rest


def require_free_names(free_inputs, subsystem_ids):
    """Refuse a free input or a block named like another key of the tree (or a problem leaf)."""
    reserved = {
        "cost",
        "X",
        "U",
        "Xf",
        "x0",
        "t0",
        "discount_rate",
        "hold_x0",
    }
    clash = sorted(
        (set(free_inputs) & set(subsystem_ids))
        | ((set(free_inputs) | set(subsystem_ids)) & reserved)
    )
    if clash:
        raise ValueError(
            f"the loop's name(s) {clash} clash in the run's parameter tree (a block, a "
            "free input, or the problem's cost, sets, x0, discount_rate): rename "
            "the port or the block"
        )


def declared_rows(problem):
    """The program's constraint rows: the feasibility margin for a bounded ``X`` or ``U``, the reachability margin for ``Xf``."""
    rows = []
    if has_finite_face(problem.X.bounding_box()) or has_finite_face(
        problem.U.bounding_box()
    ):
        rows.append("feasibility_margin")
    if problem.Xf is not None:
        rows.append("reachability_margin")

    return rows


def box_of(bounds, wrt, base):
    """The program's box on ``z`` from ``{path: (lower, upper)}``; ``None`` sides open."""
    if not bounds:
        return None, None

    unknown = sorted(set(bounds) - set(wrt))
    if unknown:
        raise ValueError(f"bounds name {unknown}, which are not in wrt={list(wrt)}")

    lower, upper = [], []
    for path in wrt:
        size = int(np.size(lookup(base, path)))
        lo, hi = bounds.get(path, (None, None))
        lower.append(
            np.full(size, -np.inf) if lo is None else np.broadcast_to(lo, size)
        )
        upper.append(np.full(size, np.inf) if hi is None else np.broadcast_to(hi, size))

    return np.concatenate(lower).astype(float), np.concatenate(upper).astype(float)


def warn_if_infinite(J0, problem):
    """Warn once when the program's objective is infinite at its start (the failure switch off)."""
    if np.isfinite(float(J0)):
        return

    warnings.warn(
        "the program's objective is infinite at its start: a run diverged or left "
        "the horizon unfinished. Set penalize_failure=True on the problem to charge it, "
        "or start from a stabilizing point",
        stacklevel=3,
    )


def paths_of(wrt):
    """``wrt`` as a tuple of paths (one path given as a string)."""
    return (wrt,) if isinstance(wrt, str) else tuple(wrt)


def tunes(wrt, name, shared=None):
    """
    Whether ``wrt`` names ``name`` or a leaf under it (``"cost"``, ``"cost.Q"``), or a leaf of a part ``name`` also holds.

    ``shared`` is the tree's table of shared parts (``shared_paths``): a part
    ``name`` holds at another path is read at its first path, so a leaf named
    there (``"plant.k"`` for a cost on the plant's output) moves ``name`` too.
    """
    roots = [name] + [
        ".".join(first_path(first, shared))
        for other, first in (shared or {}).items()
        if other[0] == name
    ]
    paths = [".".join(split_path(path)) for path in wrt]

    return any(
        path == root or path.startswith(root + ".") or root.startswith(path + ".")
        for path in paths
        for root in roots
    )


def trial_seeds(loop, key, n_trials):
    """The seeds of the loop's random blocks for each trial, stacked on a leading trial axis.

    Trial ``i`` is the loop's realization under ``child_seed(key, "trial i")``,
    the library's cipher on the host, so the seeds do not depend on the backend.
    """
    require_integer_key(key)

    seeds = []
    for i in range(n_trials):
        realized = loop.realize(child_seed(int(key), f"trial {i}"))
        seeds.append(seeds_of(loop, realized))

    return stack_leaves(seeds)


def require_integer_key(key):
    """Refuse a key that is not an integer: the loop's random blocks are realized from one."""
    if isinstance(key, bool) or not isinstance(key, (int, np.integer)):
        raise TypeError(
            "the loop holds random blocks, whose seeds are realized from an integer "
            f"key: pass key as an int, got {type(key).__name__}"
        )


def integer_seeds(system, params):
    """``params`` with the seed of every random block of ``system`` an integer (the tree holds floats)."""
    # Lazy import: the diagram tools load with the first loop
    from minilink.core.wiring import WiredDiagramMixin

    if not system.is_random:
        return params
    if isinstance(system, WiredDiagramMixin):
        return {
            sys_id: integer_seeds(system.subsystems[sys_id], value)
            for sys_id, value in params.items()
        }

    seed = params["seed"]
    if seed is None:
        return params
    xp = array_module(seed)

    return dict(params, seed=xp.asarray(seed).astype(int))


def batch_axes(params):
    """``(tree, axes)``: ``0`` on the drawn leaves (a leading trial axis), ``None`` on the shared ones."""
    if isinstance(params, Batched):
        return params.tree, params.axes

    return params, axes_like(params, None)


def axes_like(tree, value):
    """A tree of the same shape as ``tree``, every leaf ``value``."""
    if isinstance(tree, dict):
        return {key: axes_like(sub, value) for key, sub in tree.items()}

    return value


def tree_signature(axes):
    """A hashable form of an axes tree, a key of the jitted forms."""
    if isinstance(axes, dict):
        return tuple(
            sorted((key, tree_signature(value)) for key, value in axes.items())
        )

    return axes


def take_trial(params, i):
    """The parameters of trial ``i``: each drawn leaf indexed, the shared ones as they are."""
    tree, axes = batch_axes(params)

    return index_tree(tree, axes, i)


def index_tree(tree, axes, i):
    """``tree`` with every leaf whose axis is ``0`` indexed at ``i``."""
    if isinstance(tree, dict):
        return {key: index_tree(tree[key], axes[key], i) for key in tree}

    return tree if axes is None else tree[i]


def unbatch(trajs, n):
    """The batched trajectory of the runs as a list of NumPy trajectories."""
    return [
        Trajectory(
            t=np.asarray(trajs.t[i]),
            x=np.asarray(trajs.x[i]),
            u=np.asarray(trajs.u[i]),
            signals={k: np.asarray(v[i]) for k, v in trajs.signals.items()},
            roles=dict(trajs.roles),
        )
        for i in range(n)
    ]
