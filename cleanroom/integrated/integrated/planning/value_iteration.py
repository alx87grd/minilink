"""Value iteration on a grid of the state space: the Bellman backup on a discretized problem.

The planners prototype (round 1) with round 2's amendments: one backup

    Q(x, u) = g(x, u) dt + γ J(x + f(x, u) dt),   J ← min_u Q,   the failure cost where the step leaves X

read by three engines (planners 1): the stored sparse interpolation ``P`` on NumPy
(``method="table"``), the same backup written per node (``method="loop"``, pyro's reference) and a
matrix-free multilinear read on JAX (``backend="jax"``); and the finite-horizon law (planners 2): on a
problem with a horizon ``T``, ``N = T / dt`` backups from ``J_N = h``, each stage's law kept.
Today's edge defects stay fixed (defect 6): the failure is terminal, the clean-up relative, the
policy evaluation capped.
"""

from __future__ import annotations

import time
from dataclasses import dataclass

import numpy as np

from minilink.core.fields import GridField
from minilink.core.system import System
from minilink.planning.planner import Planner
from minilink.planning.plotting import plot_cost_to_go
from minilink.planning.policies import policy_from_block
from minilink.planning.results import PlanningSolution

#: A node whose cost-to-go reaches the failure cost to this fraction fails
INFEASIBLE_TOL = 2e-3

###############################################################################
# Public API
###############################################################################


class StateSpaceGrid:
    """
    The discretized problem: nodes on the state box, levels on the input box, one Euler step.

    ``states`` holds the ``S`` nodes ``(S, n)``, ``actions`` the ``A`` input
    levels ``(A, m)``; with ``precompute`` the successor table
    ``x_next = x + f(x, u) dt`` ``(S, A, n)``, its validity ``x_next_ok``
    (inside the grid's box and in ``X``), the stage cost ``G = g(x, u) dt``
    ``(S, A)``, the terminal cost ``H = h(x)`` ``(S,)`` and the transition
    matrix ``P``, the successors' multilinear weights on the nodes.
    """

    def __init__(self, problem, x_grid, u_grid, dt, *, precompute=True, transition=True):
        self.problem = problem
        self.dt = float(dt)
        self.shape = tuple(int(k) for k in x_grid)
        self.n = len(self.shape)

        # Levels on the boxes of X and U, X held inside the plant's state box
        x_box = problem.X.bounding_box()
        u_box = problem.U.bounding_box()
        x_lower = np.maximum(x_box.lower, problem.sys.state.lower)
        x_upper = np.minimum(x_box.upper, problem.sys.state.upper)
        u_lower, u_upper = u_box.lower, u_box.upper
        require_finite_box(x_lower, x_upper)
        self.x_levels = [
            np.linspace(a, b, k) for a, b, k in zip(x_lower, x_upper, x_grid)
        ]
        self.u_levels = [
            np.linspace(a, b, k) for a, b, k in zip(u_lower, u_upper, u_grid)
        ]

        # The nodes and the actions, the first axis varying slowest
        self.states = mesh_of(self.x_levels)
        self.actions = mesh_of(self.u_levels)

        # The successor and stage-cost tables
        self.x_next = None
        self.x_next_ok = None
        self.G = None
        self.P = None
        self.H = None
        if precompute:
            self.x_next, self.x_next_ok, self.G = self.tables()
            self.P = self.transition_matrix(self.x_next) if transition else None
            self.H = np.array(
                [problem.cost.h(x, problem.t0) for x in self.states], dtype=float
            )

    @property
    def n_nodes(self) -> int:
        """Number of nodes ``S``."""
        return self.states.shape[0]

    @property
    def n_actions(self) -> int:
        """Number of input levels ``A``."""
        return self.actions.shape[0]

    def tables(self):
        """The successors ``x + f(x, u) dt``, their validity, and the stage costs ``g(x, u) dt``, for every node and action."""
        sys = self.problem.sys
        cost = self.problem.cost
        dt = self.dt
        t0 = self.problem.t0
        x_next = np.empty((self.n_nodes, self.n_actions, self.n))
        G = np.empty((self.n_nodes, self.n_actions))
        for a, u in enumerate(self.actions):
            for i, x in enumerate(self.states):
                # x⁺ = x + f(x, u) dt,  c = g(x, u) dt
                x_next[i, a] = x + sys.f(x, u, t0) * dt
                G[i, a] = cost.g(x, u, t0) * dt

        x_next_ok = admissible(self, x_next)

        return x_next, x_next_ok, G

    def transition_matrix(self, points):
        """``P`` with ``(P J)_i = J(points_i)`` read multilinearly: the successors' weights on the nodes, one sparse row per point."""
        return interpolation_matrix(
            self.x_levels, np.asarray(points, dtype=float).reshape(-1, self.n)
        )

    def field(self, values, outside=None) -> GridField:
        """A table on the nodes as a field ``J(x)``, read multilinearly, ``outside`` past the grid."""
        return GridField(self.x_levels, self.grid_from_array(values), outside=outside)

    def interpolate(self, values, queries):
        """The node table ``values`` read multilinearly at the points ``queries`` ``(M, n)``."""
        return self.field(values).value(np.asarray(queries, dtype=float))

    def grid_from_array(self, values):
        """A node table ``(S,)`` reshaped on the grid's axes."""
        return np.asarray(values).reshape(self.shape)

    def slice_2d(self, grid_nd, x_axis=0, y_axis=1):
        """The plane of two axes of a gridded table, the other axes at their middle node."""
        index = [k // 2 for k in self.shape]
        index[x_axis] = slice(None)
        index[y_axis] = slice(None)
        plane = grid_nd[tuple(index)]
        if x_axis > y_axis:
            plane = plane.T
        return plane

    def plot_cost_to_go(
        self,
        values,
        *,
        x_axis=0,
        y_axis=1,
        vmin=None,
        vmax=None,
        is_3d=False,
        title="",
        cmap="YlOrRd",
        show=True,
    ):
        """A node table drawn on two axes, a heat map or a surface."""
        return plot_table(
            self, values, x_axis, y_axis, vmin, vmax, is_3d, title, cmap, show
        )


@dataclass(frozen=True, kw_only=True)
class ValueIterationRecord:
    """The account of value iteration: the tables by node, the sweeps, the convergence."""

    J: np.ndarray
    pi: np.ndarray
    n_iterations: int
    converged: bool
    delta: float
    solve_time_s: float
    history: tuple = ()
    schedule: tuple | None = None

    @property
    def success(self) -> bool:
        return self.converged

    def __str__(self):
        state = "converged" if self.converged else "not converged"
        return f"Value iteration: {state} after {self.n_iterations} sweeps (max |ΔJ| = {self.delta:.3g}), {self.solve_time_s:.2f} s"


class DynamicProgrammingPlanner(Planner):
    """
    Value iteration: ``J(x) = min_u [ g(x, u) dt + γ J(x + f(x, u) dt) ]`` on a grid of the state space.

    ``gamma`` defaults to the problem's ``e^{−ρ dt}``, ``out_of_bound_cost``
    to its failure cost; a successor off the grid is charged that cost.
    """

    def __init__(
        self,
        problem,
        x_grid=None,
        u_grid=None,
        dt=None,
        *,
        grid=None,
        method="table",
        backend="numpy",
        gamma=None,
        tol=0.1,
        max_iterations=1000,
        out_of_bound_cost=None,
    ):
        super().__init__(problem)
        self.method, self.backend = require_engine(method, backend)

        # The grid, built here or given
        self.grid = (
            StateSpaceGrid(problem, x_grid, u_grid, dt, transition=self.backend == "numpy")
            if grid is None
            else grid
        )
        self.dt = self.grid.dt

        # The method's numbers
        self.gamma = (
            float(np.exp(-problem.discount_rate * self.dt))
            if gamma is None
            else float(gamma)
        )
        self.tol = float(tol)
        self.max_iterations = int(max_iterations)
        self.out_of_bound_cost = (
            failure_cost_of(problem, self.dt)
            if out_of_bound_cost is None
            else float(out_of_bound_cost)
        )

    def solve(self, *, verbose=False, record_history=False) -> PlanningSolution:
        """Sweep the Bellman backup until ``max |ΔJ| < tol``; on a finite horizon, one backup per stage."""
        horizon = self.problem.horizon
        if horizon is not None and np.isfinite(horizon):
            return self.finite_horizon(int(round(horizon / self.dt)), verbose)
        return self.sweep(self.max_iterations, self.tol, verbose, record_history)

    def solve_steps(
        self, n_steps, *, verbose=False, record_history=False
    ) -> PlanningSolution:
        """Exactly ``n_steps`` sweeps from ``J = h``: the law of an ``n_steps dt`` horizon, used at every time."""
        return self.sweep(int(n_steps), 0.0, verbose, record_history)

    def evaluate_policy(self, controller) -> GridField:
        """Policy evaluation: ``J^π(x) = g(x, π(x)) dt + γ J^π(x + f(x, π(x)) dt)`` swept until ``tol``."""
        grid = self.grid
        sys = self.problem.sys
        cost = self.problem.cost
        gamma = self.gamma
        dt = grid.dt
        t0 = self.problem.t0
        oob = self.out_of_bound_cost

        # The law's input at every node, its successor and its stage cost
        policy = policy_from_block(controller)
        u_pi = np.array(
            [np.asarray(policy(x, t0), dtype=float).reshape(-1) for x in grid.states]
        )
        x_next = np.array([x + sys.f(x, u, t0) * dt for x, u in zip(grid.states, u_pi)])
        G = np.array([cost.g(x, u, t0) * dt for x, u in zip(grid.states, u_pi)])
        ok = admissible(grid, x_next)
        P = grid.transition_matrix(x_next)

        J = np.array([cost.h(x, t0) for x in grid.states], dtype=float)
        for _ in range(self.max_iterations):
            # J^π ← g dt + γ J^π(x⁺), the failure cost where the step leaves X
            J_new = np.where(ok, G + gamma * (P @ J), oob)

            delta = np.max(np.abs(J_new - J))
            J = J_new
            if delta < self.tol:
                break

        J = np.where(J >= (1.0 - INFEASIBLE_TOL) * oob, oob, J)

        return grid.field(J, outside=oob)

    def clean_infeasible_set(self, tol=INFEASIBLE_TOL):
        """Pin the latest table to the failure cost where it reaches it to ``tol``: those nodes fail, whatever the cost before."""
        record = self.last_solution.record
        oob = self.out_of_bound_cost
        J = np.where(record.J >= (1.0 - tol) * oob, oob, record.J)
        self.last_solution = self.solution_of(J, record.pi, record)
        return self.last_solution

    def animate_cost_to_go(self, *, interval=50, show=True):
        """The sweeps of ``J`` replayed (``solve(record_history=True)``)."""
        frames = [J for J, _ in self.last_solution.record.history]
        return animate_tables(self.grid, frames, "Cost-to-go J", show, interval)

    def animate_control_law(self, *, interval=50, show=True):
        """The sweeps of the greedy law replayed (``solve(record_history=True)``)."""
        actions = self.grid.actions[:, 0]
        frames = [actions[pi] for _, pi in self.last_solution.record.history]
        return animate_tables(self.grid, frames, "Control law π", show, interval)

    def plot_cost_to_go(
        self,
        *,
        field=None,
        x_axis=0,
        y_axis=1,
        jmax=None,
        is_3d=False,
        title=None,
        show=True,
        **kwargs,
    ):
        """The latest cost-to-go, or another table ``field`` of this grid."""
        if field is None:
            return super().plot_cost_to_go(
                x_axis=x_axis,
                y_axis=y_axis,
                jmax=jmax,
                is_3d=is_3d,
                title=title,
                show=show,
                **kwargs,
            )
        return plot_cost_to_go(
            self.problem,
            field,
            grid=None,
            family="value iteration",
            x_axis=x_axis,
            y_axis=y_axis,
            anchor=kwargs.get("anchor"),
            bounds=kwargs.get("bounds"),
            grid_shape=self.grid.shape[:2],
            t=0.0,
            jmax=jmax,
            is_3d=is_3d,
            trajectory=kwargs.get("trajectory"),
            title=title,
            renderer="matplotlib",
            show=show,
            ax=kwargs.get("ax"),
        )

    ###########################################################################
    # Internal machinery
    ###########################################################################

    def sweep(self, n_max, tol, verbose, record_history):
        """The backup loop: the algorithm itself."""
        backup = self.backup_of()
        oob = self.out_of_bound_cost

        J = self.grid.H.copy()
        history = []
        start = time.perf_counter()
        delta = np.inf
        k = 0
        for k in range(1, n_max + 1):
            # J = min_u Q,  π = argmin_u Q
            J_new, pi = backup(J)

            delta = np.max(np.abs(J_new - J))
            J = J_new
            report_sweep(k, delta, verbose, history, record_history, J, pi)
            if delta < tol:
                break

        J = np.where(J >= (1.0 - INFEASIBLE_TOL) * oob, oob, J)
        record = ValueIterationRecord(
            J=J,
            pi=pi,
            n_iterations=k,
            converged=bool(delta < tol) or tol == 0.0,
            delta=float(delta),
            solve_time_s=time.perf_counter() - start,
            history=tuple(history),
        )
        if verbose:
            print(record)

        self.last_solution = self.solution_of(J, pi, record)
        return self.last_solution

    def finite_horizon(self, N, verbose):
        """``J_k = min_u [ g dt + γ J_{k+1}(x + f dt) ]`` from ``J_N = h``: ``N`` backups, each stage's law kept."""
        backup = self.backup_of()
        start = time.perf_counter()
        J = self.grid.H.copy()
        J_stages, pi_stages = [J], []
        for _ in range(N):
            J, pi = backup(J)
            J_stages.append(J)
            pi_stages.append(pi)
        J_stages, pi_stages = np.array(J_stages[::-1]), np.array(pi_stages[::-1])
        t = self.problem.t0 + self.dt * np.arange(N + 1)
        record = ValueIterationRecord(J=J_stages[0], pi=pi_stages[0], n_iterations=N, converged=True, delta=0.0,
                                      solve_time_s=time.perf_counter() - start, schedule=(t, J_stages, pi_stages))
        if verbose:
            print(record)
        controller = StagedLookupPolicy(self.grid, pi_stages, t)
        self.last_solution = PlanningSolution(problem=self.problem, controller=controller, record=record,
                                              cost_to_go=self.grid.field(J_stages[0], outside=self.out_of_bound_cost),
                                              dt=self.dt)
        return self.last_solution

    def backup_of(self):
        """``J ↦ (min_u Q, argmin_u Q)``, ``Q = g dt + γ J(x⁺)``, the failure cost where the step leaves X."""
        grid, gamma, oob = self.grid, self.gamma, self.out_of_bound_cost
        G, ok = grid.G, grid.x_next_ok
        S, A = G.shape
        if self.backend == "jax":
            return jax_backup(grid, gamma, oob)
        if self.method == "loop":
            def backup(J):
                field = grid.field(J)
                Q = np.full((S, A), oob, dtype=float)
                for i in range(S):
                    for a in range(A):
                        if ok[i, a]:
                            Q[i, a] = G[i, a] + gamma * float(field.value(grid.x_next[i, a]))
                return Q.min(axis=1), Q.argmin(axis=1)

            return backup
        P = grid.P if grid.P is not None else grid.transition_matrix(grid.x_next)

        def backup(J):
            Q = np.where(ok, G + gamma * (P @ J).reshape(S, A), oob)
            return Q.min(axis=1), Q.argmin(axis=1)

        return backup

    def solution_of(self, J, pi, record):
        from dataclasses import replace

        record = replace(record, J=J, pi=pi)
        controller = LookupPolicy(self.grid, pi)
        return PlanningSolution(
            problem=self.problem,
            controller=controller,
            record=record,
            cost_to_go=self.grid.field(J, outside=self.out_of_bound_cost),
            dt=self.dt,
        )


class LookupPolicy(System):
    """``u = π(x)``: the greedy input of a node table, read multilinearly between the nodes."""

    def __init__(self, grid, pi):
        super().__init__()
        self.name = "LookupPolicy"
        self.fields = [
            grid.field(grid.actions[pi, j]) for j in range(grid.actions.shape[1])
        ]
        m = grid.actions.shape[1]
        self.u_lower = grid.actions.min(axis=0)
        self.u_upper = grid.actions.max(axis=0)
        self.add_input_port("x", dim=grid.n)
        self.add_output_port("u", dim=m, function=self.ctl, dependencies="all")

    def ctl(self, x, u, t=0.0, params=None):
        u_pi = np.array(
            [np.asarray(field.value(u)).reshape(()) for field in self.fields]
        )
        # The weights sum to one up to rounding: keep π(x) in the action box
        return np.clip(u_pi, self.u_lower, self.u_upper)


class StagedLookupPolicy(System):
    """``u = π_i(x)`` for ``t`` in ``[t_i, t_{i+1})``: the law of each stage of a finite horizon, stage 0 outside it."""

    def __init__(self, grid, pi_stages, t_stages):
        super().__init__()
        self.name = "StagedLookupPolicy"
        self.laws = [LookupPolicy(grid, pi) for pi in pi_stages]
        self.t = np.asarray(t_stages, dtype=float)
        self.add_input_port("x", dim=grid.n)
        self.add_output_port("u", dim=grid.actions.shape[1], function=self.ctl, dependencies="all")

    def ctl(self, x, u, t=0.0, params=None):
        i = int(np.searchsorted(self.t, t + 1e-9 * (self.t[1] - self.t[0]), side="right")) - 1
        return self.laws[i if 0 <= i < len(self.laws) else 0].ctl(x, u, t)


###############################################################################
# Internal machinery
###############################################################################


def require_engine(method, backend):
    """``(method, backend)``: the table or the per-node loop on NumPy, the table on JAX."""
    if method not in ("table", "loop") or backend not in ("numpy", "jax"):
        raise ValueError(f"Unknown engine method={method!r}, backend={backend!r}: method 'table' or 'loop', "
                         "backend 'numpy' or 'jax'")
    if method == "loop" and backend == "jax":
        raise ValueError("the loop is the per-node NumPy reference: use method='table' on JAX")
    return method, backend


def jax_backup(grid, gamma, oob):
    """The backup on JAX: ``J(x⁺)`` read multilinearly on the node array (``map_coordinates``), no stored ``P``."""
    from jax.scipy.ndimage import map_coordinates

    from minilink.core.backends import ensure_jax_x64

    jax = ensure_jax_x64()
    jnp = jax.numpy

    S, A = grid.G.shape
    lower = np.array([level[0] for level in grid.x_levels])
    spacing = np.array([level[1] - level[0] for level in grid.x_levels])
    coordinates = jnp.asarray(((grid.x_next.reshape(-1, grid.n) - lower) / spacing).T)
    G, ok = jnp.asarray(grid.G), jnp.asarray(grid.x_next_ok)

    @jax.jit
    def backup(J):
        J_next = map_coordinates(J.reshape(grid.shape), list(coordinates), order=1, mode="nearest").reshape(S, A)
        Q = jnp.where(ok, G + gamma * J_next, oob)
        return Q.min(axis=1), Q.argmin(axis=1)

    def numpy_backup(J):
        J_new, pi = backup(jnp.asarray(J))
        return np.asarray(J_new), np.asarray(pi)

    return numpy_backup


def mesh_of(levels):
    """Every combination of the levels, the first axis slowest: ``(Π k_i, d)``."""
    axes = np.meshgrid(*levels, indexing="ij")
    return np.stack([axis.reshape(-1) for axis in axes], axis=-1)


def require_finite_box(lower, upper):
    """Refuse an unbounded box: a grid spans a finite region."""
    if not (np.all(np.isfinite(lower)) and np.all(np.isfinite(upper))):
        raise ValueError(
            "Value iteration needs a finite state box: pass X=BoxSet(lower, upper) or bound the plant's state"
        )


def failure_cost_of(problem, dt):
    """The problem's failure cost, else its cost bound over the sweeps."""
    if problem.failure_cost is not None:
        return float(problem.failure_cost)
    return float(problem.cost_bound(dt=dt))


def interpolation_matrix(levels, points):
    """The multilinear weights of ``points`` on the nodes of ``levels``: a sparse ``(M, Π k_i)`` matrix, rows summing to one."""
    from scipy.sparse import csr_matrix

    M, d = points.shape
    shape = [len(level) for level in levels]
    strides = np.cumprod([1] + shape[::-1][:-1])[::-1]

    # The cell holding each point on each axis, and the point's fraction across it
    lower_index = []
    fraction = []
    for k, level in enumerate(levels):
        z = np.clip(points[:, k], level[0], level[-1])
        i = np.clip(np.searchsorted(level, z, side="right") - 1, 0, len(level) - 2)
        lower_index.append(i)
        fraction.append((z - level[i]) / (level[i + 1] - level[i]))

    # The 2^d corners of the cell, each weighted by the product of its fractions
    rows, cols, weights = [], [], []
    for corner in range(2**d):
        index = np.zeros(M, dtype=int)
        weight = np.ones(M)
        for k in range(d):
            upper = (corner >> k) & 1
            index += (lower_index[k] + upper) * strides[k]
            weight *= fraction[k] if upper else 1.0 - fraction[k]
        rows.append(np.arange(M))
        cols.append(index)
        weights.append(weight)

    return csr_matrix(
        (np.concatenate(weights), (np.concatenate(rows), np.concatenate(cols))),
        shape=(M, int(np.prod(shape))),
    )


def admissible(grid, x_next):
    """A successor inside the grid's box and in ``X``."""
    lower = np.array([level[0] for level in grid.x_levels])
    upper = np.array([level[-1] for level in grid.x_levels])
    X = grid.problem.X
    inside = np.all((x_next >= lower) & (x_next <= upper), axis=-1)
    in_X = np.array([X.contains(x) for x in x_next.reshape(-1, grid.n)]).reshape(
        inside.shape
    )
    return inside & in_X


def report_sweep(k, delta, verbose, history, record_history, J, pi):
    if record_history:
        history.append((J.copy(), pi.copy()))
    if verbose and (k % 50 == 0 or k == 1):
        print(f"sweep {k:5d}   max |ΔJ| = {delta:.4g}")


def plot_table(grid, values, x_axis, y_axis, vmin, vmax, is_3d, title, cmap, show):
    import matplotlib.pyplot as plt

    Z = grid.slice_2d(grid.grid_from_array(values), x_axis, y_axis)
    X, Y = np.meshgrid(grid.x_levels[x_axis], grid.x_levels[y_axis], indexing="ij")
    fig = plt.figure()
    if is_3d:
        ax = fig.add_subplot(projection="3d")
        ax.plot_surface(
            X, Y, np.clip(Z, vmin, vmax) if vmax is not None else Z, cmap=cmap
        )
    else:
        ax = fig.add_subplot()
        mesh = ax.pcolormesh(X, Y, Z, vmin=vmin, vmax=vmax, cmap=cmap, shading="auto")
        fig.colorbar(mesh, ax=ax)
    ax.set_title(title)
    # Lazy import: the graphics load on first use, not with the planner
    from minilink.graphical.common.plot_result import PlotResult

    return PlotResult("matplotlib", figure=fig, axes=ax)


def animate_tables(grid, frames, title, show, interval):
    import matplotlib.pyplot as plt
    from matplotlib.animation import FuncAnimation

    X, Y = np.meshgrid(grid.x_levels[0], grid.x_levels[1], indexing="ij")
    fig, ax = plt.subplots()
    mesh = ax.pcolormesh(
        X, Y, grid.slice_2d(grid.grid_from_array(frames[0])), shading="auto"
    )
    ax.set_title(title)

    def draw(i):
        mesh.set_array(grid.slice_2d(grid.grid_from_array(frames[i])).ravel())
        return (mesh,)

    return FuncAnimation(fig, draw, frames=len(frames), interval=interval)
