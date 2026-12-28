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
    is_concrete,
)
from minilink.core.compile.evaluators.base import batch_axes_of, member_params
from minilink.core.compile.evaluators.stepping import require_step_knobs
from minilink.core.compile.plan import PLANT_INPUT
from minilink.core.distributions import child_seed
from minilink.core.options import caller_stacklevel, require_one_of
from minilink.core.params import (
    canonical_tree,
    first_path,
    flat_leaves,
    flatten,
    float_leaves,
    lookup,
    map_leaves,
    merge_tree,
    number_of,
    path_in,
    require_complete,
    require_named_once,
    set_leaf,
)
from minilink.core.sets import has_finite_face
from minilink.core.system import fastest_time_constant
from minilink.core.trajectory import Trajectory
from minilink.optimization import decision
from minilink.planning.evaluation import (
    RUNNING_COST,
    Evaluation,
    criterion_of,
    evaluation_row,
    failure_charge,
    problem_leaves,
    register_evaluation_pytree,
)
from minilink.planning.problems import seeds_of, source_id, stack_leaves

BACKENDS = ("auto", BACKEND_JAX, BACKEND_NUMPY)
EPISODE_LENGTH = 10.0  # [s], the length of a simulation with no finite horizon named


###############################################################################
# Public API
###############################################################################


class ProblemEvaluator:
    """
    A planning problem and a controller, compiled into one parametric simulation and its score.

    The loop is the controller closed on the problem's plant (``controller @ plant``,
    every free input held at its port's nominal value), or a built loop whose block
    ``plant`` is the problem's system. One simulation integrates the loop to the horizon on
    the fixed-step model (``solver``, ``dt``, ``substeps``), records every block
    output, and scores the plant's trajectory by the problem's formula. A held plan (a
    :class:`~minilink.blocks.sources.TrajectorySource` holding each sample, the
    controller of RRT, RRT* and MPPI) enters by the simulator's held-input rule:
    its sample is the plant's input, constant over each step, as
    ``plant.compute_trajectory(u=plan.u, dt=…)`` holds it::

        J = problem.compile(pid, dt=0.01)   # J(p), the closed loop's performance index
        p = J.params                         # the simulation's numbers, one tree, a copy
        J(p)                                 # the cost of the one trajectory at p, a number
        dJ = jax.grad(J)(p)                  # its gradient, every leaf of the tree
        trials = J.realize(key=0, n_trials=20)  # the same tree, the drawn leaves 20 deep
        J(trials)                            # the criterion over the 20 trajectories
        report = J.evaluate(trials)          # the Evaluation: rates, spread, the rows
        program = J.program(["controller.Kp", "controller.Kd"], params=trials)
        tuned = program.unpack(Optimizer(program).solve().z)

    Every verb is a pure function of the tree it is given. A tree is the numbers
    of one trajectory, each leaf in its shape at the compile; a leaf with one more
    leading dimension holds one value per trial. There is one trial axis: every
    such leaf has the same length and the trajectories read them member by member, the
    other leaves shared. :meth:`realize` writes the draws of the problem's laws
    and of the loop's random subsystems as such a tree, and a sweep is one
    written by hand (``p["plant"]["m"] = np.linspace(0.5, 2.0, 50)``).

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
        Sample period of the trajectory: the free inputs are held over it and the trajectory is
        recorded on its grid. A sampled controller (``pid % 0.01``, a loop on a
        clock) runs on its own base period: ``dt`` omitted reads it, and a ``dt``
        that differs is refused. A continuous loop with ``dt`` omitted runs on
        its automatic step, the continuous simulator's, shortened to divide
        the trajectory, a block and a planner's solution alike. A step longer than
        the fastest time constant of the loop linearized at its start is announced.
    solver : {"rk4", "euler"}
        Integration formula of one step (a sampled loop: its plant's).
    substeps : int, optional
        Integration steps per sample period: 1 by default on a continuous loop;
        on a sampled loop, the plant's steps per base period (``None`` is the
        automatic step, ``⌈Δ / Δt⌉``, the continuous simulator's ``Δt``).
    backend : {"auto", "jax", "numpy"}
        ``"auto"`` is JAX when it is installed and the loop traces on it.
    episode_length : float, optional
        Length of the trajectory of an infinite-horizon problem (by default 10 s,
        announced, rounded up to whole periods of ``dt``).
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
    ):
        require_one_of("backend", backend, BACKENDS)
        self.adaptive = adaptive_options(solver)
        if self.adaptive is None:
            require_step_knobs(solver, 1 if substeps is None else substeps)
        else:
            backend = require_numpy_for_adaptive(backend)

        # The task and the loop that runs it: a continuous diagram, or a sampled
        # loop on its own clock, its plant integrated at the step asked; a held
        # plan on a fixed step feeds the plant its samples, held over each step
        self.problem = problem
        self.held_plan = self.adaptive is None and is_held_plan(
            controller_of(controller)
        )
        self.loop = closed_loop_of(problem, controller, held_plan=self.held_plan)
        self.sampled = is_sampled(self.loop)
        self.plant_steps = {}
        if self.sampled:
            dt = sampled_dt_of(self.loop, dt)
            require_loop_knobs(self.adaptive)
            self.plant_steps = plant_knobs_of(solver, substeps)
        self.solver = solver
        self.substeps = 1 if substeps is None else int(substeps)

        # The grid: N periods of dt to the horizon, a continuous loop that names
        # no dt on its automatic step; the default simulation, announced, ends on a period
        horizon = horizon_of(problem, episode_length)
        if dt is None:
            dt = automatic_dt_of(
                self.loop, EPISODE_LENGTH if horizon is None else horizon
            )
        self.dt = float(dt)
        self.horizon = default_horizon_of(self.dt) if horizon is None else horizon
        self.n_steps = steps_of(self.horizon, self.dt)

        # The loop, compiled once on its backend
        self.backend, self.evaluator = compile_loop(
            self.loop, backend, self.plant_steps
        )

        # The static layout of the trajectory: the plant's state slice, the sources of its
        # input, the recorded signals and the free inputs
        self.plant_slice = self.loop.state_index["plant"]
        self.plant_input = plant_input_sources(self.loop, self.evaluator, self.sampled)
        self.signal_names = signal_names_of(self.evaluator) if self.sampled else ()
        self.subsystem_ids = tuple(self.loop.subsystems)
        self.start_ids = stateful_subsystems_of(self.loop)
        self.draws = problem.is_stochastic or self.loop.is_random
        self.free_inputs = () if self.held_plan else tuple(self.loop.inputs)
        require_free_names(self.free_inputs, self.subsystem_ids)

        # The forms generated once: one simulation and the batch of trials, jitted on JAX
        # at their first call, by the layout of the trial axis
        self.trials_fn = {}
        self.simulate_fn = None

        # The simulation's numbers, taken now: a held evaluator runs on them unless a call
        # gives a tree (a later edit of the problem is a new compile's)
        self.defaults = self.tree_of_objects()

        # The failure cost and the cost bound at the compile's numbers (a call at
        # other numbers computes its own)
        self.failure_cost, self.cost_bound = failure_charge(
            problem, self.horizon, None, problem.discount_rate
        )

        # "auto" keeps JAX only when the whole score traces (the cost and the sets too)
        if backend == "auto" and self.backend == BACKEND_JAX and not self.traces():
            self.backend, self.evaluator = compile_loop(
                self.loop, BACKEND_NUMPY, self.plant_steps
            )

        # A fixed step the closed loop is too fast for is announced
        if not self.sampled and self.adaptive is None:
            warn_if_coarse(self)

    @property
    def params(self) -> dict:
        """The simulation's numbers as one nested tree, taken at the compile: a copy, the tree a call edits (:meth:`tree_of_objects`)."""
        return copy.deepcopy(self.defaults)

    def tree_of_objects(self) -> dict:
        """
        The trajectory's parameters as one nested tree, read from the objects.

        ``{subsystem_id: its own params}`` for every subsystem of the loop; the
        starts of the stateful subsystems other than the plant by id under
        ``"subsystem_x0"`` (``subsystem_x0.controller``, ``subsystem_x0.observer``;
        the plant's start is the problem's ``x0``); the
        problem's own leaves (``"cost"``, the parameters of the sets that hold any by
        role, ``"x0"``, ``"discount_rate"``); a sampled loop's held outputs'
        start ``"hold_x0"`` when a block fires slower than the base tick; and each
        free input of the loop at its nominal value. Every leaf a float array, so ``jax.grad`` differentiates
        the whole tree.
        """
        loop = self.loop
        problem = self.problem

        tree = {sys_id: loop.subsystems[sys_id].params for sys_id in self.subsystem_ids}
        if self.start_ids:
            tree["subsystem_x0"] = {
                sys_id: loop.subsystems[sys_id].x0 for sys_id in self.start_ids
            }
        tree.update(problem_leaves(problem))
        if getattr(loop, "hold_dim", 0):
            tree["hold_x0"] = loop.hold_x0
        for port in self.free_inputs:
            tree[port] = loop.inputs[port].nominal_value

        return float_leaves(tree)

    def realize(self, key, n_trials) -> dict:
        """
        The simulation's tree over ``n_trials`` draws from one ``key``: the tree :meth:`evaluate`, ``J(p)`` and :meth:`program` take.

        :attr:`params` with each drawn leaf one value per trial: a start drawn
        from a law ``(n_trials, n)``, each law's leaf ``(n_trials, *shape)`` and
        each random subsystem's seed ``(n_trials,)``; every other leaf, a point
        start among them, is shared. The laws are the problem's, drawn by its
        ``realize(key, n_trials)``; trial ``i`` realizes the loop's random
        subsystems under ``child_seed(key, "trial i")``, whether they are the
        problem's sources or subsystems of the loop itself (a subsystem's own
        seed is only its default realization, never a draw's): an integer key
        gives the same draws on NumPy and JAX, and ``key=None`` draws nothing,
        every law at its mean and every seed ``None``, its mean signal. A trajectory
        with nothing random is the one trajectory (``n_trials`` ``None`` or 1),
        :attr:`params` itself; a problem with laws, or a loop with a random
        subsystem, needs ``n_trials``.
        """
        problem = self.problem
        loop = self.loop
        n_trials = require_trials(self.draws, n_trials)
        tree = self.params

        # Nothing random: the numbers as they are
        if not self.draws:
            return tree

        # x0 ~ p(x0), each law and each source's seed, n_trials times: one tree,
        # drawn on the host from an integer key whatever the backend; a point
        # start stays the one start every trajectory shares
        draws = {}
        if problem.is_stochastic:
            drawn = problem.realize(key, n_trials)
            if problem.start_law is not None:
                draws["x0"] = drawn["x0"]
            # Each draw at its number's first path: two laws on one part write one
            # dict; a number the simulation does not read (the start's own box) stays out
            for path in problem.drawn_paths()[1:]:
                at = first_path(tree, path)
                if at is not None:
                    set_leaf(draws, at, lookup(drawn, path))

        # Each trajectory's seeds of the loop's random subsystems replace theirs: floats, as
        # every leaf of the tree (the trajectory reads them as integers); without a key,
        # every seed None, the mean signal
        if loop.is_random and key is None:
            draws = merge_tree(draws, seeds_of(loop, loop.realize(None)))
        elif loop.is_random:
            draws = merge_tree(draws, float_leaves(trial_seeds(loop, key, n_trials)))

        trials = merge_tree(tree, draws)

        return trials

    def trajectory(self, params=None) -> Trajectory:
        """
        One trajectory of the loop, every subsystem output recorded: the loop's trajectory.

        ``params`` is ``None`` (the numbers taken at the compile) or the complete
        tree of :attr:`params`, edited: the tree of one trial, read as it is (a
        stochastic problem's at its mean start unless the tree holds a draw). A
        tree of several trajectories is refused: their trajectories are
        ``J.evaluate(p, trajectories=True).trajectories``. The plant's trajectory is
        ``traj.of("plant")``.
        """
        params = self.one_trial_tree(self.merged(params))

        # One jitted simulation on JAX (its scan and its recorded signals one dispatch)
        if self.backend == BACKEND_JAX and self.adaptive is None:
            return self.simulate_compiled(params)

        return self.simulate(params)

    def __call__(self, params=None):
        """``J(p)``: the objective of :meth:`evaluate` at ``params``, one trajectory's cost or the criterion over a tree of trials, so ``jax.grad(J)(p)`` is its gradient."""
        return self.evaluate(params).objective

    def evaluate(self, params=None, *, trajectories=False):
        """
        The :class:`Evaluation` of the loop on the problem at ``params``: one row per trial of the tree.

        ``params`` is ``None`` (the numbers taken at the compile), the complete
        tree of :attr:`params` edited, one trajectory, or a tree of several trials: the
        draws of :meth:`realize`, or a sweep written by hand (a leaf with one
        more leading dimension, one value per trial). The tree is answered as it
        is given: a one-trial tree on a problem with laws is the trajectory at those
        numbers. On JAX the whole evaluation traces, so ``jax.grad`` of
        ``.objective`` gives the gradient with respect to every leaf of
        ``params``. ``trajectories=True`` keeps the trajectories' trajectories in
        :attr:`Evaluation.trajectories` (outside a trace).
        """
        return self.report(self.merged(params), trajectories)

    def program(self, wrt, bounds=None, *, params=None):
        """
        The tuning program over the leaves ``wrt``: ``min_z J(z)`` with the declared sets as rows.

        ``J(z)`` is the objective of :meth:`evaluate` with the leaves named by
        ``wrt`` (dotted paths into :attr:`params`, as ``"controller.Kp"``) read
        from ``z`` and every other leaf at its value in ``params``: ``None``, the
        complete tree of :attr:`params` edited, or a tree of several trials
        (``params=J.realize(key, n_trials)``), whose draws stay fixed in the
        program. A leaf with a trial axis is not tuned: each trial holds its own
        value. The constraint rows ``g(z) ≥ 0`` are the per-trial feasibility
        margin when ``X`` or ``U`` is bounded and the reachability margin when
        ``Xf`` is set. ``bounds`` maps a path to ``(lower, upper)`` (``None``
        for an open side). The start ``z0`` reads the tuned leaves of ``params``,
        and ``program.unpack(z)`` is the simulation's whole tree at ``z``, the tree of
        one trajectory (a leaf with a trial axis at its value in :attr:`params`): an
        entry assigns to its object (``pid.params = tuned["controller"]``) and
        the tree runs in :meth:`trajectory`.

        Three caveats of the failure switch: the failure cost is a step, with no
        gradient; with sets declared it counts beside their rows; with the switch
        off, one diverging trajectory makes ``J`` infinite and a line search fails, so a
        search that may cross into unstable gains sets ``penalize_failure=True``. A smooth
        alternative for gradient tuning is a penalty term in the cost,
        ``cost + w * X.as_cost()``, with ``X`` left undeclared.
        """
        # Lazy import: the optimization package loads with its first program
        from minilink.optimization.mathematical_program import MathematicalProgram

        wrt = decision.paths_of(wrt)
        decision.require_no_seed(wrt)

        base = self.merged(params)
        require_named_once(base, wrt)
        axes = batch_axes_of(base, self.defaults)
        require_one_value(axes, wrt)
        z0 = decision.packed(base, wrt)
        rows = declared_rows(self.problem)
        one_trial = one_trial_of(base, axes, self.defaults)

        # The failure cost and the cost bound stay those of the base tree when no
        # tuned leaf is a number the cost holds
        charge = None
        if all(path_in(base, "cost", path) is None for path in wrt):
            charge = self.failure_cost_and_bound(base)

        def report_of(z):
            return self.report(decision.unpacked(z, wrt, base), False, charge)

        def unpack(z):
            return decision.unpacked(z, wrt, copy.deepcopy(one_trial))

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

        lower, upper = decision.box_of(bounds, wrt, base)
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
            unpack=unpack,
        )

    ###########################################################################
    # Internal machinery
    ###########################################################################

    def merged(self, params):
        """The tree a call runs on: the compile's numbers for ``None``, else ``params`` checked complete against them (a part held at two paths one dict; a leaf may carry the trial axis), each leaf in its default's dtype and, one trajectory's, its shape (one trace for every value)."""
        defaults = self.defaults
        if params is None:
            return defaults

        require_complete(params, defaults, trial_axis=True)

        return canonical_tree(params, defaults)

    def one_trial_tree(self, params):
        """Refuse a tree of several trials; return the tree of the one trial ``params`` holds, as it is or the member of a trial axis of length one."""
        axes = batch_axes_of(params, self.defaults)
        n_trials = require_one_trial_axis(params, axes)
        if n_trials is None:
            return params
        if n_trials > 1:
            raise ValueError(
                f"the tree holds {n_trials} trials and a trajectory is that of one trial: their "
                "trajectories are J.evaluate(p, trajectories=True).trajectories"
            )

        return member_params(params, self.defaults, 0)

    def report(self, params, trajectories, charge=None):
        """
        The :class:`Evaluation` at a tree already checked (:meth:`merged`): the trials it holds, scored.

        ``charge`` is the failure cost and the cost bound when the caller holds
        them (a program whose cost is not tuned); ``None`` reads them at the
        tree's cost numbers.
        """
        xp = array_module(*flat_leaves(params))

        # The trajectories: one per member of the trial axis, the start among its leaves; a
        # tree of one trial is one member
        axes = batch_axes_of(params, self.defaults)
        n_trials = require_one_trial_axis(params, axes)
        n = int(self.problem.sys.n)
        x0s = xp.broadcast_to(
            xp.reshape(params["x0"], (-1, n)), (1 if n_trials is None else n_trials, n)
        )
        trials = copy.copy(params)
        trials["x0"] = x0s
        axes["x0"] = 0

        # The cost of a failure and the cost bound of a trajectory not finite, then the
        # trajectories and their scores, batched on JAX
        failure_cost, bound = (
            self.failure_cost_and_bound(params) if charge is None else charge
        )
        rows, trajs = self.evaluate_trials(
            trials, axes, trajectories, failure_cost, bound
        )

        return Evaluation(
            **rows,
            x0=x0s,
            trajectories=trajs,
            criterion=criterion_of(self.problem),
        )

    def simulate_compiled(self, params):
        """:meth:`simulate` jitted once, at its first call: the recorded trajectory in one dispatch."""
        jax = ensure_jax_x64()

        if self.simulate_fn is None:
            self.simulate_fn = jax.jit(self.simulate)

        return self.simulate_fn(params)

    def failure_cost_and_bound(self, params):
        """
        The cost of a failure and the cost bound of a trajectory not finite, at the cost's numbers of ``params``.

        The compile's numbers give the bound taken at the build; a tree with other
        cost weights or another discount rate computes its own for this call
        (each bound samples ``g`` over the boxes). Under a trace the weights have
        no value, and the bound is the compile's (a failure cost is a step: it
        carries no gradient). A cost number with a trial axis has one bound per
        trial: with the failure charged it is refused, a sweep being the trials one
        at a time.
        """
        problem = self.problem
        if params is self.defaults:
            return self.failure_cost, self.cost_bound
        if self.cost_varies(params):
            require_no_failure_charge(problem)
            return None, None

        cost_params = params["cost"]
        rate = params["discount_rate"]
        leaves = [leaf for _, leaf in flatten(cost_params or {})]
        traced = not all(is_concrete(value) for value in (*leaves, rate))
        if traced:
            return self.failure_cost, self.cost_bound

        failure_cost, bound = failure_charge(
            problem, self.horizon, cost_params, float(rate)
        )

        return failure_cost, bound

    def cost_varies(self, params) -> bool:
        """Whether a number the cost bound reads (the cost's, the discount rate) carries a trial axis in ``params``."""
        defaults = self.defaults
        axes = batch_axes_of(
            {"cost": params["cost"] or {}, "rate": params["discount_rate"]},
            {"cost": defaults["cost"] or {}, "rate": defaults["discount_rate"]},
        )

        return any(axis is not None for axis in flat_leaves(axes))

    def loop_start(self, params, x0, xp):
        """The loop's start ``x(0)``: the plant at ``x0``, every other stateful subsystem at its ``subsystem_x0`` leaf, the held outputs at the ``hold_x0`` leaf."""
        pieces = []
        for sys_id in self.subsystem_ids:
            if sys_id == "plant":
                pieces.append(xp.reshape(xp.asarray(x0, dtype=float), (-1,)))
            elif sys_id in self.start_ids:
                pieces.append(xp.reshape(params["subsystem_x0"][sys_id], (-1,)))
        if "hold_x0" in params:
            pieces.append(xp.reshape(params["hold_x0"], (-1,)))

        x0_loop = xp.concatenate(pieces)

        return x0_loop

    def simulate(self, params) -> Trajectory:
        """One simulation of the loop at the tree of one trial, from its start ``x0``: the loop's trajectory, signals recorded."""
        ev = self.evaluator
        loop = self.loop
        xp = array_module(*flat_leaves(params))
        x0 = params["x0"]
        dt = self.dt
        N = self.n_steps

        # The loop's start: each subsystem's start leaf, the plant's slice at x0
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
        loop_params = {sys_id: params[sys_id] for sys_id in self.subsystem_ids}
        loop_params = integer_seeds(loop, loop_params)
        rate = self.cost_rate(params)
        if self.sampled:
            # Every block output, in the buffer's order: the record is the signal buffer
            xs, running, signals = ev.rollout(
                x0_loop,
                u_seq,
                loop_params,
                n_steps=N,
                t0=t0,
                running_cost=rate,
                record=self.signal_names,
            )
        elif self.adaptive is None:
            xs, running = ev.rollout(
                x0_loop,
                u_seq,
                t0,
                dt,
                loop_params,
                solver=self.solver,
                substeps=self.substeps,
                n_steps=N,
                running_cost=rate,
            )
        else:
            f_aug = ev.rhs_with_cost(loop_params, "plant", rate)
            z0 = xp.concatenate([xp.asarray(x0_loop, dtype=float), xp.zeros(1)])
            zs = integrate_adaptive(f_aug, z0, us[0], ts, self.adaptive)
            xs, running = zs[:, :-1], zs[:, -1]

        # Every block output at every sample, and the plant's input among them: a
        # sampled loop's from the simulation's own signal pass
        if not self.sampled:
            signals = signals_along(ev, xs, us, ts, loop_params)
        u_plant = gather_samples(self.plant_input, signals, us, xp)

        recorded = {
            f"{'/'.join(path)}:{port}": signals[:, sl].T
            for (path, port), sl in ev.layout.outputs.items()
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
        """The plant's discounted cost rate ``e^{−ρ(τ − t0)} g(x, u, τ)`` on the simulation's tree: the integrand the simulation carries; ``0`` without a cost."""
        cost = self.problem.cost
        cost_params = params["cost"]
        rho = params["discount_rate"]
        t0 = params["t0"]

        # Without a cost the trajectory costs nothing: a feasibility question, judged on X, U and Xf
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
        """Whether one simulation and its score trace on JAX (the loop does; the cost, ``X``, ``U`` and ``Xf`` may not)."""
        jax = ensure_jax_x64()
        params = self.params

        # An abstract trace of the simulation and its score: no compile, no numbers
        try:
            failure_cost, bound = failure_charge(self.problem, self.horizon)
            jax.eval_shape(
                lambda p: self.evaluate_trial(p, False, failure_cost, bound)[0], params
            )
        except (TypeError, jax.errors.JAXTypeError, jax.errors.ConcretizationTypeError):
            return False

        return True

    def boundary_input(self, params, xp):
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
            u = self.boundary_input(params, xp)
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

    def evaluate_trial(self, params, trajectories, failure_cost, bound):
        """One trial's row of the record (and its trajectory when ``trajectories``)."""
        traj = self.simulate(params)
        plant_traj = traj.of("plant")

        row = evaluation_row(
            self.problem,
            plant_traj,
            horizon=self.horizon,
            params=params,
            failure_cost=failure_cost,
            cost_bound=bound,
            running_cost=traj.signals[RUNNING_COST][0],
        )

        return row, (traj if trajectories else None)

    def evaluate_trials(self, params, axes, trajectories, failure_cost, bound):
        """The rows of every trajectory of the tree (``axes``: its trial axis, leaf by leaf): a ``vmap`` on JAX, a loop on NumPy."""
        if self.backend == BACKEND_JAX:
            return self.evaluate_trials_jax(
                params, axes, trajectories, failure_cost, bound
            )

        return self.evaluate_trials_numpy(
            params, axes, trajectories, failure_cost, bound
        )

    def evaluate_trials_jax(self, params, axes, trajectories, failure_cost, bound):
        """The trials as one ``vmap`` of the simulation, jitted once per layout of the trial axis."""
        jax = ensure_jax_x64()
        register_evaluation_pytree()

        # A leaf with the trial axis is mapped, the others are shared; one jitted
        # form per layout, a structure
        layout = (trajectories, tuple(flat_leaves(axes)))
        if layout not in self.trials_fn:
            batched = jax.vmap(
                lambda p, c, b: self.evaluate_trial(p, trajectories, c, b),
                in_axes=(axes, None, None),
            )
            self.trials_fn[layout] = jax.jit(batched)

        rows, trajs = self.trials_fn[layout](params, failure_cost, bound)
        n_trials = params["x0"].shape[0]

        return rows, unbatch(trajs, n_trials) if trajectories else None

    def evaluate_trials_numpy(self, params, axes, trajectories, failure_cost, bound):
        """The trials one at a time, stacked into the record's arrays."""
        rows, trajs = [], []
        for i in range(params["x0"].shape[0]):
            row, traj = self.evaluate_trial(
                member_params(params, self.defaults, i),
                trajectories,
                failure_cost,
                bound,
            )
            rows.append(row)
            trajs.append(traj)

        stacked = {name: np.stack([row[name] for row in rows]) for name in rows[0]}

        return stacked, (trajs if trajectories else None)


def controller_of(controller):
    """The block itself, or the controller of a :class:`~minilink.planning.results.PlanningSolution`."""
    # A real cycle: results imports the step model, which imports this module
    from minilink.planning.results import PlanningSolution

    if isinstance(controller, PlanningSolution):
        return controller.controller

    return controller


def closed_loop_of(problem, controller, *, held_plan=False):
    """The loop a :class:`ProblemEvaluator` runs: ``controller`` closed on the problem's plant.

    A built loop (a diagram with a block ``plant`` of the plant's state size) is
    taken as it is; a solution gives its controller; a source block (no input) drives
    the plant's command (a ``held_plan`` sits beside the plant, whose command is
    the loop's input ``"plan"``, fed by the simulation); any other block is closed by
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
    # Lazy import: the simulator's labels load with the first adaptive simulation
    from minilink.simulation.simulator import SOLVER_PRESETS

    if solver not in SOLVER_PRESETS or SOLVER_PRESETS[solver][0] != "scipy":
        return None

    options = dict(SOLVER_PRESETS[solver][1])
    options.pop("use_jac", None)

    return options


def require_numpy_for_adaptive(backend):
    """An adaptive simulation integrates on NumPy (SciPy): ``"auto"`` resolves to it, JAX is refused."""
    if backend == BACKEND_JAX:
        raise ValueError(
            "an adaptive solver integrates with SciPy on NumPy: pass backend='numpy' "
            "(or 'auto'), or a step solver ('rk4', 'euler') for a traceable simulation"
        )

    return BACKEND_NUMPY


def integrate_adaptive(f, x0, u, ts, options):
    """``x(t_k)`` on the grid ``ts`` by SciPy's adaptive integrator, the input ``u`` held: ``(N + 1, n)``."""
    # Lazy import: SciPy's integrators load with the first adaptive simulation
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


def compile_loop(loop, backend, plant_steps=None):
    """``(backend, evaluator)`` of the loop: JAX when asked, or when ``"auto"`` and it traces; ``plant_steps`` a sampled loop's plant knobs."""
    # Lazy import: the compiler loads with the first evaluator
    from minilink.core.compile.compiler import build_on_auto, compile

    plant_steps = {} if plant_steps is None else plant_steps
    if backend == "auto":
        backend, evaluator = build_on_auto(
            lambda key: compile(loop, backend=key, **plant_steps)
        )
    else:
        evaluator = loop.compile(backend=backend, **plant_steps)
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


def plant_knobs_of(solver, substeps) -> dict:
    """A sampled loop's compile knobs: its plant at ``substeps`` steps of ``solver`` per period; none when they are the defaults."""
    solver = None if solver == "rk4" else solver
    if solver is None and substeps is None:
        return {}

    return {"substeps": substeps, "solver": solver}


def automatic_dt_of(loop, horizon):
    """
    A continuous loop's period when it names none: its automatic step, shortened to divide the trajectory.

    ``Δt`` is the continuous simulator's automatic step of the loop
    (:func:`~minilink.core.system.automatic_step_of`), and
    ``dt = horizon / ⌈horizon / Δt⌉``, the largest step under it that ends on the horizon.
    """
    # A real cycle: the system module imports the compile chain, which loads after this one
    from minilink.core.system import automatic_step_of, steps_per_period

    step = automatic_step_of(loop.solver_info)

    # dt = horizon / n, n = ⌈horizon / Δt⌉
    dt = horizon / steps_per_period(horizon, step)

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
    output_slices = evaluator.layout.outputs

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
            sources.append(("signal", output_slices[(path, leaf_port)], dim))
        else:
            sources.append(("signal", output_slices[((src_id,), src_port)], dim))

    return tuple(sources)


def leaf_source(diagram, sys_id, port_id, prefix=()):
    """The leaf block's path and port behind a block's output: a box's boundary output followed in."""
    block = diagram.subsystems[sys_id]
    if not is_box(block):
        return (*prefix, sys_id), port_id

    inner_id, inner_port = block.connections["output"][port_id]

    return leaf_source(block, inner_id, inner_port, (*prefix, sys_id))


def signals_along(ev, xs, us, ts, params):
    """Every block output at every sample, shape ``(N + 1, n_signals)``: ``vmap`` on JAX."""
    xp = array_module(xs)
    if xp is np:
        return xp.stack([ev.signals(x, u, t, params) for x, u, t in zip(xs, us, ts)])

    jax = ensure_jax_x64()
    return jax.vmap(lambda x, u, t: ev.signals(x, u, t, params))(xs, us, ts)


def signal_names_of(evaluator) -> tuple:
    """Every block output of a compiled loop as a record name, ``"path/block:port"``, in the signal buffer's order: the record of them all is the buffer."""
    outputs = evaluator.layout.outputs
    in_buffer_order = sorted(outputs, key=lambda key: outputs[key].start)

    # The outputs tile the buffer, so the record of them all is the buffer itself
    width = sum(sl.stop - sl.start for sl in outputs.values())
    if width != evaluator.plan.signal_dim:
        raise RuntimeError(
            f"the loop's outputs span {width} signals of a buffer of "
            f"{evaluator.plan.signal_dim}: its record is not its signal buffer"
        )

    return tuple(f"{'/'.join(path)}:{port}" for path, port in in_buffer_order)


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


def horizon_of(problem, episode_length):
    """The length of a simulation: the finite horizon, else ``episode_length``; ``None`` when neither is given (the default simulation)."""
    if problem.horizon_kind() == "finite":
        return float(problem.horizon)
    if episode_length is None:
        return None

    return float(episode_length)


def default_horizon_of(dt):
    """The default simulation of a problem with no finite horizon, announced: 10 s, rounded up to whole periods of ``dt`` when ``dt`` does not divide it."""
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
        f"horizon: the trajectory is scored over {horizon:g} s{rounded}. Give the problem "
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


def require_trials(draws, n_trials):
    """Refuse a count of draws that does not fit: one trial when nothing is random, ``n_trials`` (required) when the problem or the loop draws; return the number of trials."""
    if not draws:
        if n_trials not in (None, 1):
            raise ValueError(
                "a deterministic problem is one trial: n_trials must be 1 or unset, "
                f"got {n_trials!r}"
            )
        return 1

    if n_trials is None:
        raise ValueError(
            "a stochastic problem (or a loop with a random block) needs n_trials, "
            "the number of draws"
        )

    return int(n_trials)


def require_no_failure_charge(problem):
    """Refuse a cost number swept over the trials on a problem that charges a failure: the charge is the cost's bound, one per trial."""
    if problem.penalize_failure:
        raise ValueError(
            "a number of the cost (or the discount rate) holds one value per trial on "
            "a problem with penalize_failure on: the failure cost is the cost's bound "
            "at each value. Evaluate each value in its own call, or sweep with "
            "penalize_failure off"
        )


def require_one_trial_axis(params, axes):
    """Refuse leaves whose trial axes differ in length; return the one length, or ``None`` for a tree of one trial."""
    sizes = {
        ".".join(path): int(np.shape(lookup(params, path))[0])
        for path, axis in flatten(axes)
        if axis is not None
    }
    if len(set(sizes.values())) > 1:
        raise ValueError(
            f"the tree's leaves hold different numbers of trials, {sizes}: there is "
            "one trial axis, every leaf with one more leading dimension of the same "
            "length (all combinations are a grid the caller builds and flattens)"
        )

    return next(iter(sizes.values()), None)


def require_one_value(axes, wrt):
    """Refuse a ``wrt`` path whose leaf carries a trial axis (``axes``, the tree's): each trial holds its own value, which would stand for the tuned one."""
    for path in wrt:
        if lookup(axes, path) is not None:
            raise ValueError(
                f"{path!r} holds one value per trial (a draw, or a sweep): it cannot "
                "be tuned; tune it on a tree where it has one value"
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


def one_trial_of(params, axes, reference):
    """The tree of one trial under ``params``: a leaf with a trial axis (``axes``) at its value in ``reference``, the others as they are."""
    return map_leaves(
        lambda leaf, axis, own: leaf if axis is None else own, params, axes, reference
    )


def warn_if_infinite(J0, problem):
    """Warn once when the program's objective is infinite at its start (the failure switch off)."""
    if np.isfinite(float(J0)):
        return

    warnings.warn(
        "the program's objective is infinite at its start: a trajectory diverged or left "
        "the horizon unfinished. Set penalize_failure=True on the problem to charge it, "
        "or start from a stabilizing point",
        stacklevel=3,
    )


def warn_if_coarse(evaluator):
    """Warn when the integration step is longer than the fastest time constant of the loop linearized at its start."""
    params = evaluator.defaults
    x0 = evaluator.loop_start(params, params["x0"], np)
    u0 = evaluator.loop.u_nominal
    step = evaluator.dt / evaluator.substeps

    # A = ∂f/∂x at the start; a law with no derivative there has no poles to read
    A = evaluator.evaluator.jacobian("f", "x", x0, u0, float(params["t0"]))
    if not np.all(np.isfinite(A)):
        return

    # τ = 1 / max |λᵢ(A)|
    tau = fastest_time_constant(np.linalg.eigvals(A))
    if step > tau:
        warnings.warn(
            f"the integration step ({step:.2g} s) is longer than the fastest time "
            f"constant of the closed loop linearized at its start ({tau:.2g} s): the "
            "simulated trajectory and its cost may not represent the real behavior. "
            "Pass a smaller dt",
            stacklevel=caller_stacklevel(),
        )


def require_undrawn(base, wrt, laws):
    """Refuse a ``wrt`` path whose number a law draws, at any path: each trial's draw would stand for the tuned value (a law on a number the tree does not hold, the start's box, cannot meet ``wrt``)."""
    drawn = {
        number_of(base, path): ".".join(path)
        for path, _ in flatten(laws)
        if first_path(base, path) is not None
    }
    for path in wrt:
        law = drawn.get(number_of(base, path))
        if law is not None:
            raise ValueError(
                f"{path!r} is drawn by the law at {law!r}: each trial draws it, so "
                "it cannot be tuned; tune it on the problem without that law"
            )


def stateful_subsystems_of(loop):
    """The ids of the loop's subsystems other than the plant that hold a state: the keys of the tree's ``subsystem_x0`` entry."""
    return tuple(
        sys_id
        for sys_id, block in loop.subsystems.items()
        if sys_id != "plant" and block.n > 0
    )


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
        "subsystem_x0",
    }
    clash = sorted(
        (set(free_inputs) & set(subsystem_ids))
        | ((set(free_inputs) | set(subsystem_ids)) & reserved)
    )
    if clash:
        raise ValueError(
            f"the loop's name(s) {clash} clash in the simulation's parameter tree (a block, a "
            "free input, the starts' subsystem_x0, or the problem's cost, sets, x0, "
            "discount_rate): rename the port or the block"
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


def unbatch(trajs, n):
    """The batched trajectories as a list of NumPy trajectories."""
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
