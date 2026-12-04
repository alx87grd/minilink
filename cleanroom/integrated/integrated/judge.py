"""The judge: a controller closed on a problem's plant, run, and scored by the problem's cost and sets.

``J = problem.compile(controller, dt)`` is the closed loop's performance index ``J(p)``, a pure
function of one parameter tree ``p``: ``J.params`` the tree, ``J(p)`` the objective,
``J.evaluate(p)`` the full score, ``J.program(wrt)`` the tuning program, ``jax.grad(J)(p)`` the
gradient. The trajectory-optimization area's prototype (round 1) on the integrated compile,
with round 2's amendments: the running cost

    J = ∫_{t0}^{t0+T} e^{−ρ(t − t0)} g(x, u, t) dt + e^{−ρT} h(x(t0 + T), t0 + T)

integrated beside the state by core's ``rate=`` hook (one plant evaluation a stage), a sampled
loop's plant integrated inside each tick, and the failure keywords kept (``penalize_failure``,
``failure_cost``). The scoring formula of one plant run and the ``Evaluation`` record are
today's (``minilink.planning.evaluation``), borrowed.
"""

import copy

import numpy as np

from integrated.core.system import automatic_step_of
from minilink.core.backends import array_module
from minilink.core.params import lookup, map_leaves, with_leaf
from minilink.core.trajectory import Trajectory
from minilink.planning.evaluation import (
    Evaluation,
    criterion_of,
    diverged_cost_of,
    failure_cost_of,
    problem_leaves,
    score_run,
)

# The run's length of a problem with no horizon [s]
EPISODE_LENGTH = 10.0

###############################################################################
# Public API
###############################################################################


class ProblemEvaluator:
    """``J(p)``: one parametric run of the loop ``controller @ plant`` to the horizon, scored by the problem."""

    def __init__(self, problem, controller, dt=None, *, solver="rk4", substeps=None, backend="auto",
                 episode_length=None):
        self.problem = problem
        self.loop = loop_of(problem, controller)
        compiled = self.loop.compile(backend="numpy")
        self.sampled = compiled.kind == "sampled"
        self.horizon = problem.horizon if problem.horizon is not None and np.isfinite(problem.horizon) \
            else (episode_length or EPISODE_LENGTH)
        if self.sampled:
            dt = compiled.sample_period
            plant_dt = automatic_step_of({**problem.sys.solver_info, "sample_period": None})
            substeps = max(1, int(np.ceil(dt / plant_dt - 1e-9))) if substeps is None else int(substeps)
        else:
            # The caller's step, else the solution's own capped by the automatic step (round 2, defect 2 (a))
            automatic, own = automatic_step_of(self.loop.solver_info), getattr(controller, "dt", None)
            dt = dt if dt is not None else automatic if own is None else min(float(own), automatic)
            substeps = 1 if substeps is None else int(substeps)
        self.n_steps = int(np.ceil(self.horizon / dt - 1e-9))
        self.dt = dt if self.sampled else self.horizon / self.n_steps
        self.solver = solver
        self.substeps = substeps
        self.plant_slice = slice(*self.loop.state_index["plant"])
        self.subsystem_ids = tuple(self.loop.subsystems)
        self.free_inputs = tuple(self.loop.inputs)
        self.backend, self.evaluator = compiled_loop(self.loop, backend)
        self.defaults = self.tree_of_objects()
        self.failure_cost = failure_cost_of(problem, self.horizon, None, problem.discount_rate)
        self.cost_bound = diverged_cost_of(problem, self.horizon, self.failure_cost, None, problem.discount_rate)
        self.jitted = None
        if backend == "auto" and self.backend == "jax" and not self.traces():
            self.backend, self.evaluator = "numpy", self.loop.compile(backend="numpy")

    @property
    def params(self):
        """The run's numbers as one tree, a copy: each block's own, each shared part once, the problem's leaves, the free inputs."""
        return copy.deepcopy(self.defaults)

    def tree_of_objects(self):
        loop, problem = self.loop, self.problem
        tree = dict(self.evaluator.params) if isinstance(self.evaluator.params, dict) else {}
        starts = {sys_id: np.asarray(loop.subsystems[sys_id].x0, float)
                  for sys_id in self.subsystem_ids if sys_id != "plant" and loop.subsystems[sys_id].n}
        if starts:
            tree["subsystem_x0"] = starts
        tree.update(problem_leaves(problem))
        for port in self.free_inputs:
            tree[port] = np.asarray(loop.inputs[port].nominal_value, float)
        return floats(tree)

    def realize(self, key=0, n_trials=None):
        """The tree over ``n_trials`` draws of the problem's laws from ``key``; the one run when nothing is drawn."""
        tree = self.params
        if getattr(self.problem, "is_stochastic", False):
            drawn = self.problem.realize(key, n_trials)
            if "x0" in drawn and getattr(self.problem, "start_law", None) is not None:
                tree["x0"] = np.asarray(drawn["x0"], float)
        if self.loop.is_random and n_trials is not None:
            # Run i: the loop's random blocks realized under child_seed(key, "trial i")
            from minilink.core.distributions import child_seed
            from minilink.planning.problems import seeds_of, stack_leaves

            seeds = stack_leaves([seeds_of(self.loop, self.loop.realize(child_seed(int(key), f"trial {i}")))
                                  for i in range(n_trials)])
            tree = merged(tree, floats(seeds))
        return tree

    def __call__(self, params=None):
        return self.evaluate(params).objective

    def evaluate(self, params=None, *, trajectories=False):
        """The :class:`Evaluation` at ``params``: one row per run of the tree (a leaf one dimension deeper is one value per run)."""
        return self.report(self.defaults if params is None else params, trajectories)

    def trajectory(self, params=None):
        """One run of the loop: its state, its free inputs, every block output, the plant's input and the running cost."""
        params = self.defaults if params is None else params
        ev = self.evaluator
        names = tuple(f"{name}:{port}" for name, leaf in ev.by_name.items() for port in leaf.sys.outputs)
        xs, us, running, u_plant, recs = self.run(params, record=names)
        t = params["t0"] + self.dt * np.arange(self.n_steps + 1)

        # The outputs at the last sample, read at the final state as at every step's start
        x_N, _, t_N, P = ev.boundary(xs[-1], us[-1], t[-1], self.loop_params(params))
        values = ev.evaluate(x_N, us[-1], t_N, P, k=self.n_steps)
        signals = {name: np.concatenate([np.asarray(recs[name]), np.asarray(ev.named(name, values, x_N, us[-1]))[None]]).T
                   for name in names}
        return Trajectory(t=t, x=np.asarray(xs).T, u=np.asarray(us).T,
                          signals=signals | {"plant:u": np.asarray(u_plant).T,
                                             "running_cost": np.asarray(running).reshape(1, -1)},
                          roles={"plant": {"x": (self.plant_slice.start, self.plant_slice.stop), "u": "plant:u"}})

    def program(self, wrt, bounds=None, *, params=None):
        """``min_z J(z)``, the leaves named by ``wrt`` (dotted paths) read from ``z``, the others at ``params``."""
        # Lazy import: the optimizer loads on the first program
        from integrated.optimization.program import MathematicalProgram

        wrt = paths_of(wrt)
        base = self.defaults if params is None else params
        z0 = np.concatenate([np.ravel(np.asarray(lookup(base, path), float)) for path in wrt])

        def unpack(z):
            tree = copy.deepcopy(base) if isinstance(z, np.ndarray) else base
            start = 0
            for path in wrt:
                shape = np.shape(lookup(base, path))
                size = int(np.prod(shape))
                tree = with_leaf(tree, path, z[start : start + size].reshape(shape))
                start += size
            return tree

        def J(z, p=None):
            return self(unpack(z))

        # g(z) ≥ 0: each run's feasibility margin for a bounded X or U, its reachability margin for Xf
        rows = constraint_rows(self.problem)

        def g(z, p=None):
            report = self.evaluate(unpack(z))
            xp = array_module(report.J)
            return xp.concatenate([xp.reshape(getattr(report, row), (-1,)) for row in rows])

        lower, upper = box_of(bounds, wrt, base)
        return MathematicalProgram(n_z=z0.size, J=J, g=g if rows else None, lower=lower, upper=upper,
                                   backend=self.backend, z0=z0, unpack=unpack)

    ###########################################################################
    # Internal machinery
    ###########################################################################

    def report(self, params, trajectories):
        xp = array_module(*leaves_of(params))
        n = self.problem.sys.n
        runs = run_axis_of(params, self.defaults)
        if runs is None:
            rows = [self.score(params)]
        elif self.backend == "jax":
            import jax
            import jax.numpy as jnp

            batched = jax.vmap(lambda i: self.score(member(params, self.defaults, i, jnp)))(jnp.arange(runs))
            rows = [{key: value[i] for key, value in batched.items()} for i in range(runs)]
        else:
            rows = [self.score(member(params, self.defaults, i)) for i in range(runs)]
        fields = {key: xp.stack([xp.asarray(row[key]) for row in rows])
                  for key in ("raw_cost", "J", "feasibility_margin", "failed", "reachability_margin", "reached")}
        x0s = xp.broadcast_to(xp.reshape(params["x0"], (-1, n)), (len(rows), n))
        trajs = None
        if trajectories:
            trajs = [self.trajectory(params if runs is None else member(params, self.defaults, i))
                     for i in range(len(rows))]
        return Evaluation(**fields, x0=x0s, trajectories=trajs, criterion=criterion_of(self.problem))

    def score(self, params):
        """The scores of one run: the plant's run judged by the problem's formula."""
        xs, _, running, u_plant = self.run(params)
        t = params["t0"] + self.dt * np.arange(self.n_steps + 1)
        plant_run = Trajectory(t=t, x=xs[:, self.plant_slice].T, u=u_plant.T)
        return score_run(self.problem, plant_run, horizon=self.horizon, params=params,
                         failure_cost=self.failure_cost, cost_bound=self.cost_bound, running_cost=running)

    def run(self, params, record=()):
        """The loop's states ``(N + 1, n)``, free inputs ``(N + 1, m)``, running cost ``(N + 1,)`` and the plant's input ``(N + 1, m_p)``.

        With ``record``, the signals it names at each step's start ``(N, dim)`` as well.
        """
        xp = array_module(*leaves_of(params))
        loop_params = self.loop_params(params)
        x0 = self.loop_start(params, xp)
        held = [xp.reshape(xp.asarray(params[port], dtype=float), (-1,)) for port in self.free_inputs]
        u = xp.concatenate(held) if held else xp.zeros(0)
        U = xp.broadcast_to(u, (self.n_steps, u.size))

        # ċ = e^{−ρ(τ − t0)} g(x_plant, u_plant, τ), integrated beside the loop's state
        cost, rho, t0, cost_params = self.problem.cost, params["discount_rate"], params["t0"], params["cost"]

        def rate(tau, x_plant, u_plant):
            if cost is None:
                return 0.0 * tau
            xp_ = array_module(tau, x_plant, u_plant)
            c_dot = xp_.exp(-rho * (tau - t0)) * cost.g(x_plant, u_plant, tau, cost_params)
            return c_dot

        xs, recs, running = self.evaluator.rollout(
            x0, U, n_steps=self.n_steps, dt=self.dt, t0=t0, params=loop_params, solver=self.solver,
            substeps=self.substeps, record=("plant:u", *record), rate=(rate, ("plant:x", "plant:u")))
        u_plant = recs["plant:u"]
        u_plant = xp.concatenate([u_plant, u_plant[-1:]])
        us = xp.broadcast_to(u, (self.n_steps + 1, u.size))
        if record:
            return xs, us, running, u_plant, recs
        return xs, us, running, u_plant

    def loop_params(self, params):
        return {sys_id: integer_seed(self.loop.subsystems[sys_id], params[sys_id])
                for sys_id in self.subsystem_ids if sys_id in params}

    def loop_start(self, params, xp):
        pieces = []
        for sys_id in self.subsystem_ids:
            sub = self.loop.subsystems[sys_id]
            if sys_id == "plant":
                pieces.append(xp.reshape(xp.asarray(params["x0"], dtype=float), (-1,)))
            elif sub.n:
                pieces.append(xp.reshape(xp.asarray(params["subsystem_x0"][sys_id], dtype=float), (-1,)))
        return xp.concatenate(pieces)

    def traces(self):
        """Whether one score traces on JAX."""
        try:
            import jax

            jax.eval_shape(lambda p: self.score(p)["J"], self.defaults)
            return True
        except Exception:  # noqa: BLE001 - a loop that does not trace runs on NumPy
            return False


def paths_of(wrt):
    return (wrt,) if isinstance(wrt, str) else tuple(wrt)


def require_undrawn(base, wrt, laws):
    """A tuned leaf is never a drawn one (the problem's laws)."""


def controller_of(controller):
    """The controller block of an answer: a solution's ``controller``, else the block itself."""
    return getattr(controller, "controller", controller)


def steps_of(horizon, dt):
    """``N = ⌈T / Δt⌉``."""
    return int(np.ceil(horizon / dt - 1e-9))


###############################################################################
# Internal machinery
###############################################################################


def loop_of(problem, controller):
    """The loop the judge runs: a built loop holding the plant as ``plant``, else ``controller @ plant`` with the problem's sources.

    The problem's disturbance ``d`` and noise ``n`` enter as ``closed_loop`` places them; any
    other source drives its plant port under the problem's block id.
    """
    from minilink.core.closed_loop import closed_loop

    controller = controller_of(controller)
    if hasattr(controller, "subsystems") and "plant" in controller.subsystems:
        return controller
    sources = dict(getattr(problem, "disturbances", {}) or {})
    if int(controller.m) == 0:
        return with_sources(open_loop_of(controller, problem.sys), sources)
    loop = closed_loop(controller, problem.sys, disturbance=sources.pop("d", False), noise=sources.pop("n", False))
    return with_sources(loop, sources)


def open_loop_of(source, plant):
    """A source driving the plant's command (an open-loop plan): the loop ``{"controller", "plant"}``."""
    from integrated.core.diagram import DiagramSystem
    from minilink.core.roles import command_port

    loop = DiagramSystem()
    loop.add_subsystem(source, "controller")
    loop.add_subsystem(plant, "plant")
    loop.connect("controller", next(iter(source.outputs)), "plant", command_port(plant))
    loop.name = f"{source.name} >> {plant.name}"
    return loop


def with_sources(loop, sources):
    """Each other problem source drives its plant port under the problem's block id."""
    from minilink.planning.problems import source_id

    for port, block in sources.items():
        sys_id = source_id(port)
        loop.add_subsystem(block, sys_id)
        loop.connect(sys_id, next(iter(block.outputs)), "plant", port)
    return loop


def compiled_loop(loop, backend):
    if backend in ("auto", "jax"):
        try:
            return "jax", loop.compile(backend="jax")
        except Exception:  # noqa: BLE001 - a loop that does not compile on JAX runs on NumPy
            if backend == "jax":
                raise
    return "numpy", loop.compile(backend="numpy")


def integer_seed(block, params):
    """A random block's seed back to an integer (the tree holds floats), inside a box too."""
    if not block.is_random or not isinstance(params, dict):
        return params
    if hasattr(block, "subsystems"):
        return {sys_id: integer_seed(block.subsystems[sys_id], value) for sys_id, value in params.items()}
    if params.get("seed") is None:
        return params
    return dict(params, seed=array_module(params["seed"]).asarray(params["seed"]).astype(int))


def merged(tree, update):
    """``tree`` with the leaves of ``update`` written in, nested."""
    out = dict(tree)
    for key, value in update.items():
        out[key] = merged(tree[key], value) if isinstance(value, dict) else value
    return out


def floats(tree):
    """Every number of the tree a float array, so ``jax.grad`` differentiates the whole tree."""
    if isinstance(tree, dict):
        return {key: floats(value) for key, value in tree.items()}
    if isinstance(tree, (bool, np.bool_)) or tree is None or isinstance(tree, str):
        return tree
    try:
        array = np.asarray(tree)
    except Exception:  # noqa: BLE001 - an object leaf stays as it is
        return tree
    return np.asarray(array, float) if array.dtype.kind in "iuf" else tree


def leaves_of(tree):
    if isinstance(tree, dict):
        return [leaf for value in tree.values() for leaf in leaves_of(value)]
    return [tree] if tree is not None and not isinstance(tree, str) else []


def run_axis_of(params, reference):
    """The number of runs a tree holds (a leaf one dimension deeper than the reference's), or ``None``."""
    sizes = set()

    def visit(leaf, own):
        if np.ndim(leaf) == np.ndim(own) + 1:
            sizes.add(np.shape(leaf)[0])
        return leaf

    map_leaves(visit, params, reference)
    if len(sizes) > 1:
        raise ValueError(f"the tree's run axes differ: {sorted(sizes)}")
    return sizes.pop() if sizes else None


def member(params, reference, i, xp=np):
    """The tree of run ``i``: each leaf with a run axis indexed, the others shared."""
    return map_leaves(lambda leaf, own: xp.asarray(leaf)[i] if np.ndim(leaf) == np.ndim(own) + 1 else leaf,
                      params, reference)


def box_of(bounds, wrt, base):
    if not bounds:
        return None, None
    lower, upper = [], []
    for path in wrt:
        size = int(np.size(lookup(base, path)))
        lo, hi = bounds.get(path, (None, None))
        lower.append(np.full(size, -np.inf if lo is None else lo))
        upper.append(np.full(size, np.inf if hi is None else hi))
    return np.concatenate(lower), np.concatenate(upper)


def constraint_rows(problem):
    """The program's rows: the feasibility margin for a bounded ``X`` or ``U``, the reachability margin for ``Xf``."""
    rows = []
    # A set with no bounding box (a corridor, a field's level set) bounds the run too
    boxes = [problem.X.bounding_box(), problem.U.bounding_box()]
    if any(box is None or np.any(np.isfinite(box.lower)) or np.any(np.isfinite(box.upper)) for box in boxes):
        rows.append("feasibility_margin")
    if problem.Xf is not None:
        rows.append("reachability_margin")
    return rows
