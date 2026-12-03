"""The one judge: a controller closed on a problem's plant, run, and scored by the problem's cost and sets."""

from __future__ import annotations

import copy
from dataclasses import dataclass

import numpy as np
from program import MathematicalProgram

from minilink.core.backends import array_module
from minilink.core.discrete.sampled_diagram import SampledDiagramSystem
from minilink.core.system import System
from minilink.core.trajectory import Trajectory


class ProblemEvaluator:
    """
    ``J(p)``: the closed loop's score as a pure function of one parameter tree.

    ``p`` holds the loop's blocks by id, the loop's free inputs at their nominal
    values, the start ``"x0"`` and the cost's numbers ``"cost"``. A tree whose
    ``"x0"`` has one more leading axis is a batch of runs.
    """

    def __init__(
        self, problem, controller, dt=None, *, solver="rk4", substeps=1, backend="auto", episode_length=None, quadrature="integrated"
    ):
        self.problem = problem
        self.quadrature = quadrature
        self.loop, own_dt = loop_of(problem, controller)
        self.dt = sample_period_of(self.loop, dt, own_dt, quadrature)
        self.horizon = problem.horizon if problem.horizon is not None else (episode_length or 10.0)
        self.n_steps = int(np.ceil(self.horizon / self.dt - 1e-9))
        if not isinstance(self.loop, SampledDiagramSystem):
            # The largest step under the period that ends on the horizon: Δt = T / ⌈T / Δt⌉
            self.dt = self.horizon / self.n_steps
        self.solver = solver
        self.substeps = substeps
        self.backend, self.evaluator = compiled_loop_of(self.loop, backend)
        self.plant_id = plant_id_of(self.loop, problem.sys)
        self.plant_slice = slice(*self.loop.state_index[self.plant_id])
        if backend == "auto" and self.backend == "jax" and not self.runs():
            self.backend, self.evaluator = "numpy", self.loop.compile(backend="numpy")

    @property
    def params(self):
        params = copy.deepcopy(self.loop.params)
        for name, port in self.loop.inputs.items():
            params[name] = np.array(port.nominal_value, dtype=float)
        params["x0"] = np.array(self.problem.x0)
        params["cost"] = copy.deepcopy(self.problem.cost.params)
        return params

    def realize(self, key=0, n_trials=None):
        """The tree over ``n_trials`` draws of the start law (the other leaves shared)."""
        params = self.params
        if n_trials is not None:
            params["x0"] = np.asarray(self.problem.sample_x0(key, n_trials))
        return params

    def __call__(self, params=None):
        return self.evaluate(params).objective

    def evaluate(self, params=None, *, trajectories=False):
        params = self.params if params is None else params

        if np.ndim(params["x0"]) == 1:
            rows = [self.score(params)]
        elif self.backend == "jax":
            import jax

            batched = jax.vmap(lambda x0: self.score(dict(params, x0=x0)))(params["x0"])
            rows = [tuple(col[i] for col in batched) for i in range(params["x0"].shape[0])]
        else:
            rows = [self.score(dict(params, x0=x0)) for x0 in params["x0"]]

        xp = array_module(rows[0][0])
        raw_cost, J, feas, reach, x0 = (xp.stack([r[i] for r in rows]) for i in range(5))
        runs = [self.trajectory(dict(params, x0=x)) for x in x0] if trajectories else None

        return Evaluation(raw_cost=raw_cost, J=J, feasibility_margin=feas, reachability_margin=reach, x0=x0, trajectories=runs)

    def trajectory(self, params=None):
        """One run of the loop, its state and the plant's input, at the tree of one run."""
        params = self.params if params is None else params
        xs, us = self.run(params)
        t = self.problem.t0 + self.dt * np.arange(self.n_steps + 1)
        u_full = np.concatenate([np.asarray(us), np.asarray(us)[-1:]], axis=0)
        return Trajectory(t=t, x=np.asarray(xs).T, u=u_full.T)

    def program(self, wrt, bounds=None, *, params=None):
        """The tuning program over the leaves named by dotted paths in ``wrt``."""
        start = self.params if params is None else params
        sizes = [np.size(read_leaf(start, path)) for path in wrt]
        z0 = np.concatenate([np.ravel(read_leaf(start, path)) for path in wrt])

        def unpack(z):
            p = copy.deepcopy(start) if isinstance(z, np.ndarray) else tree_copy(start)
            offset = 0
            for path, size in zip(wrt, sizes):
                shape = np.shape(read_leaf(start, path))
                write_leaf(p, path, z[offset : offset + size].reshape(shape))
                offset += size
            return p

        def J(z, program_params=None):
            return self(unpack(z))

        lower, upper = box_of(wrt, sizes, bounds)
        program = MathematicalProgram(n_z=z0.size, J=J, lower=lower, upper=upper, backend=self.backend, z0=z0, unpack=unpack)

        return program

    ###########################################################################
    # Internal machinery
    ###########################################################################

    def runs(self):
        """Whether one run goes through on the compiled backend."""
        try:
            self.run(self.params)
            return True
        except Exception:
            return False

    def run(self, params):
        """The loop's states ``(N + 1, n)`` and the plant's inputs ``(N, m)``."""
        xp = np if self.backend == "numpy" else jax_numpy()
        loop_params = {key: params[key] for key in self.loop.params}
        x0 = self.loop_start(params, xp)
        u_seq = free_inputs_of(self.loop, params, self.n_steps, xp)
        t0 = self.problem.t0

        if isinstance(self.loop, SampledDiagramSystem):
            xs, record = self.evaluator.rollout_dense(x0, u_seq, loop_params, n_steps=self.n_steps, t0=t0, record=(f"{self.plant_id}:u",))
            S = self.evaluator.plan.dense_points
            xs = xs[::S]
            us = record[f"{self.plant_id}:u"][::S][:-1]
        else:
            xs, us = self.evaluator.rollout(x0, u_seq, t0, self.dt, loop_params, solver=self.solver, substeps=self.substeps, n_steps=self.n_steps, record=(f"{self.plant_id}:u",))

        return xs, us

    def integrated_cost(self, params):
        """``∫_{t0}^{t0+T} e^{−ρ(τ − t0)} g(x, u, τ) dτ``, integrated beside the plant's state by the core's rollout."""
        xp = np if self.backend == "numpy" else jax_numpy()
        loop_params = {key: params[key] for key in self.loop.params}
        x0 = self.loop_start(params, xp)
        u_seq = free_inputs_of(self.loop, params, self.n_steps, xp)
        t0 = self.problem.t0
        rho = self.problem.discount_rate
        g = self.problem.cost.g

        # ċ = e^{−ρ(τ − t0)} g(x_plant, u_plant, τ)
        def rate(x, u, tau):
            c_dot = xp.exp(-rho * (tau - t0)) * g(x, u, tau, params["cost"])
            return c_dot

        if isinstance(self.loop, SampledDiagramSystem):
            _, running = self.evaluator.rollout_with_cost(x0, u_seq, loop_params, rate, n_steps=self.n_steps, t0=t0)
        else:
            _, running = self.evaluator.rollout_with_cost(
                x0, u_seq, t0, self.dt, loop_params, rate, sys_id=self.plant_id, solver=self.solver, substeps=self.substeps, n_steps=self.n_steps
            )
        return running[-1]

    def loop_start(self, params, xp):
        x0 = xp.asarray(self.loop.x0, dtype=float)
        if xp is np:
            return set_slice(x0, self.plant_slice, params["x0"])
        return x0.at[self.plant_slice].set(params["x0"])

    def score(self, params):
        """``(raw_cost, J, feasibility margin, reachability margin, x0)`` of one run."""
        problem = self.problem
        xs, us = self.run(params)
        xp = array_module(xs)

        cost = problem.cost
        rho = problem.discount_rate
        dt = self.dt
        N = self.n_steps
        t0 = problem.t0
        failure_cost = problem.failure_cost
        x = xs[:, self.plant_slice]
        t = t0 + dt * xp.arange(N + 1)

        # J = ∫ e^{−ρ(t − t0)} g dt + e^{−ρT} h(x_N, t_N): the integral carried beside the state by
        # the plant's own solver, or the rectangle rule of the held input on the samples
        terminal = cost.h(x[-1], t[-1], params=params["cost"]) if problem.horizon is not None else 0.0
        if self.quadrature == "integrated":
            running = self.integrated_cost(params)
        else:
            g_k = per_sample(lambda x_k, u_k, t_k: cost.g(x_k, u_k, t_k, params=params["cost"]), x[:-1], us, t[:-1])
            running = xp.sum(xp.exp(-rho * (t[:-1] - t0)) * g_k) * dt
        raw_cost = running + xp.exp(-rho * (t[-1] - t0)) * terminal

        # The least margin to X and U along the run, the margin of x_N to Xf
        feasibility_margin = least_margin(problem, x, us, t, xp)
        reachability_margin = xp.min(problem.Xf.margin(x[-1], t[-1])) if problem.Xf is not None else xp.inf

        # A run that is not finite, leaves the sets or misses Xf is charged the failure cost
        failed = ~xp.isfinite(raw_cost) | (feasibility_margin < 0) | (reachability_margin < 0)
        J = raw_cost if failure_cost is None else xp.where(failed, raw_cost + failure_cost, raw_cost)

        return raw_cost, J, feasibility_margin, reachability_margin, params["x0"]


@dataclass(frozen=True)
class Evaluation:
    """One row per run: the raw cost, the score, the margins, the starts."""

    raw_cost: object
    J: object
    feasibility_margin: object
    reachability_margin: object
    x0: object
    trajectories: list | None = None

    @property
    def n_trials(self):
        return int(np.size(self.J))

    @property
    def objective(self):
        return self.J.mean()

    @property
    def mean(self):
        return float(np.mean(self.J))

    @property
    def std(self):
        return float(np.std(self.J))

    @property
    def worst(self):
        return float(np.max(self.J))

    @property
    def failed(self):
        return ~np.isfinite(np.asarray(self.raw_cost)) | (np.asarray(self.feasibility_margin) < 0)

    @property
    def reached(self):
        return np.asarray(self.reachability_margin) >= 0

    @property
    def success_rate(self):
        return float(np.mean(~self.failed & self.reached))

    def cvar(self, alpha):
        J = np.sort(np.asarray(self.J))[::-1]
        return float(J[: int(np.ceil(alpha * J.size))].mean())

    def __str__(self):
        if self.n_trials == 1:
            return f"J = {float(np.asarray(self.J)[0]):.4f}, success {self.success_rate:.0%}"
        return f"E[J] = {self.mean:.4f}, σ(J) = {self.std:.4f}, max J = {self.worst:.4f}, success {self.success_rate:.0%} over {self.n_trials}"


@dataclass(frozen=True)
class Comparison:
    """The entries by name, each scored by the same judge on the same draws."""

    problem: object
    solutions: dict
    evaluations: dict

    def __getitem__(self, name):
        return self.solutions[name]

    def __str__(self):
        lines = [f"{name:>18}: {evaluation}" for name, evaluation in self.evaluations.items()]
        return "\n".join(lines)


def compare(problem, dt, n_trials, key, **entries_and_options):
    """Score every entry by ``problem.evaluate`` on the same draws (one ``key``)."""
    option_names = ("solver", "substeps", "backend", "episode_length", "quadrature")
    options = {k: entries_and_options.pop(k) for k in option_names if k in entries_and_options}
    evaluations = {
        name: problem.evaluate(entry, dt, n_trials=n_trials, key=key, **options) for name, entry in entries_and_options.items()
    }
    return Comparison(problem, entries_and_options, evaluations)


###############################################################################
# Internal machinery
###############################################################################


def loop_of(problem, controller):
    """The closed loop and the controller's own step: ``@`` a feedback block, ``>>`` a source, a built loop as it is."""
    own_dt = getattr(controller, "dt", None)
    if not isinstance(controller, System):
        controller = controller.controller
    plant = problem.sys
    if "plant" in getattr(controller, "subsystems", {}):
        return controller, own_dt
    if controller.m == 0:
        return controller >> plant, own_dt
    return controller @ plant, own_dt


def plant_id_of(loop, plant):
    """The plant's id in the loop: ``"plant"`` in a closed loop, its class name after ``>>``."""
    if "plant" in loop.subsystems:
        return "plant"
    return next(sys_id for sys_id, sys in loop.subsystems.items() if sys is plant)


def sample_period_of(loop, dt, own_dt, quadrature):
    """The run's period: the loop's clock, the caller's ``dt``, the solution's own; else the simulator's automatic step."""
    if isinstance(loop, SampledDiagramSystem):
        return float(loop.sample_period)
    if dt is not None:
        return float(dt)
    if own_dt is not None:
        return float(own_dt)
    if quadrature != "integrated":
        return 0.01
    from minilink.core.system import automatic_step_of

    return float(automatic_step_of(loop.solver_info))


def compiled_loop_of(loop, backend):
    """``"auto"``: JAX when the loop compiles and runs on it, else NumPy."""
    if backend in ("numpy", "jax"):
        return backend, loop.compile(backend=backend)
    try:
        evaluator = loop.compile(backend="jax")
        return "jax", evaluator
    except Exception:
        return "numpy", loop.compile(backend="numpy")


def jax_numpy():
    import jax.numpy as jnp

    return jnp


def set_slice(x0, sl, values):
    x0 = np.array(x0, dtype=float)
    x0[sl] = values
    return x0


def free_inputs_of(loop, params, n_steps, xp):
    if loop.m == 0:
        return None
    u = xp.concatenate([xp.reshape(xp.asarray(params[name], dtype=float), (-1,)) for name in loop.inputs])
    return xp.tile(u, (n_steps, 1))


def per_sample(g, xs, us, ts):
    xp = array_module(xs)
    if xp is np:
        return np.array([float(g(x, u, t)) for x, u, t in zip(xs, us, ts)])
    import jax

    return jax.vmap(g)(xs, us, ts)


def least_margin(problem, x, us, t, xp):
    margins = [xp.inf]
    if problem.X is not None:
        margins.append(xp.min(per_rows(lambda x_k, t_k: problem.X.margin(x_k, t_k), x, t, xp)))
    if problem.U is not None:
        margins.append(xp.min(per_rows(lambda u_k, x_k: problem.U.margin(u_k, x_k), us, x[:-1], xp)))
    return xp.min(xp.stack([xp.asarray(m, dtype=float) for m in margins]))


def per_rows(fn, a, b, xp):
    if xp is np:
        return np.stack([fn(a_k, b_k) for a_k, b_k in zip(a, b)])
    import jax

    return jax.vmap(fn)(a, b)


def read_leaf(tree, path):
    for key in path.split("."):
        tree = tree[key]
    return tree


def write_leaf(tree, path, value):
    *head, last = path.split(".")
    for key in head:
        tree = tree[key]
    tree[last] = value


def tree_copy(tree):
    return {k: tree_copy(v) if isinstance(v, dict) else v for k, v in tree.items()}


def box_of(wrt, sizes, bounds):
    if not bounds:
        return None, None
    lower, upper = [], []
    for path, size in zip(wrt, sizes):
        lo, hi = bounds.get(path, (None, None))
        lower += [-np.inf if lo is None else lo] * size
        upper += [np.inf if hi is None else hi] * size
    return np.array(lower), np.array(upper)
