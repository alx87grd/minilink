"""State-space grid for value iteration: states, inputs, Euler successors and interpolation."""

from __future__ import annotations

import time
from typing import TYPE_CHECKING

import numpy as np
from scipy.interpolate import RegularGridInterpolator

from minilink.core.backends import BACKEND_JAX, BACKEND_NUMPY, ensure_jax_x64
from minilink.core.compile.evaluators.stepping import require_step_knobs
from minilink.core.fields import GridField, require_grid_method
from minilink.core.sets import BoxInputSet, BoxSet, is_finite_box
from minilink.planning.dynamic_programming.progress import (
    maybe_print_build_progress,
    print_build_complete,
    progress,
)
from minilink.planning.problems import PlanningProblem
from minilink.planning.step_model import is_continuous, step_model_of

if TYPE_CHECKING:
    from minilink.graphical.common.plot_result import PlotResult

#: Node-action pairs evaluated per JAX chunk when building tables on device.
PAIR_CHUNK_SIZE = 50_000


###############################################################################
# Public API
###############################################################################


class StateSpaceGrid:
    """
    Regular grid over the state and input spaces of a planning problem.

    Parameters
    ----------
    problem : PlanningProblem
        Source of the system, the state set ``X`` (grid extent and state
        validity), and the input set ``U`` (grid extent and input validity).
    x_grid : sequence of int
        Number of levels per state axis, length ``n`` (kept as
        :attr:`x_grid_shape`).
    u_grid : sequence of int
        Number of levels per input axis, length ``m`` (kept as
        :attr:`u_grid_shape`).
    dt : float
        Sample period of the successor map, the input held over it.
    solver : {"euler", "rk4"}, optional
        The step model of the successor map: forward Euler (default, the
        textbook value iteration) or RK4.
    precompute : bool, optional
        When ``True`` (default) the successor and validity tables are built once
        at construction (``t = 0``) — fast sweeps, but only valid when neither
        the dynamics ``f`` nor the running cost ``g`` depends on time: the
        value-iteration planner then also builds its running-cost table once.
        When ``False`` both are recomputed at each sweep's time, which costs
        less memory and supports a time-varying ``f`` or ``g``.
    precompute_backend : {"numpy", "jax"}, optional
        Engine for building the successor lookup table. ``"numpy"`` (default) uses
        nested Python loops (pyro's reference). ``"jax"`` vectorizes the forward
        dynamics with ``vmap`` and is much faster on large grids when the plant
        is JAX-traceable and the state/input sets are boxes.
    verbose : bool, optional
        Print mesh size and lookup-table build progress: one in-place line
        about every 2% with elapsed time and ETA until each step completes.

    Attributes
    ----------
    states : np.ndarray
        Grid states, shape ``(n_nodes, n)``.
    inputs : np.ndarray
        Grid inputs, shape ``(n_actions, m)``.
    x_next, action_ok, x_next_ok : np.ndarray or None
        Successor and validity tables, built at construction when ``precompute``
        is set (or by :meth:`ensure_jax_transition` and :meth:`load`); ``None``
        until then.
    """

    def __init__(
        self,
        problem: PlanningProblem,
        *,
        x_grid,
        u_grid,
        dt: float,
        solver: str = "euler",
        precompute: bool = True,
        precompute_backend: str = BACKEND_NUMPY,
        verbose: bool = False,
    ) -> None:
        # The problem, its system's dimensions and its step model: one period
        # of the plant and its stage cost, the one model value iteration reads
        require_step_knobs(solver, 1)
        self.problem = problem
        self.sys = problem.sys
        self.n = int(self.sys.n)
        self.m = int(self.sys.m)
        self.model = step_model_of(problem, dt, solver=solver)
        self.dt = self.model.period
        self.solver = solver

        # Levels per axis, and the box they span
        self.x_grid_shape = self.coerce_shape(x_grid, self.n, "x_grid")
        self.u_grid_shape = self.coerce_shape(u_grid, self.m, "u_grid")

        x_lb, x_ub = self.state_bounds(problem)
        u_lb, u_ub = self.input_bounds(problem)
        self.x_lb = x_lb
        self.x_ub = x_ub
        self.u_lb = u_lb
        self.u_ub = u_ub

        # Evenly spaced levels on every axis, and their spacing
        self.x_levels = [
            np.linspace(x_lb[i], x_ub[i], self.x_grid_shape[i]) for i in range(self.n)
        ]
        self.u_levels = [
            np.linspace(u_lb[i], u_ub[i], self.u_grid_shape[i]) for i in range(self.m)
        ]
        self.x_step = self.step_sizes(x_lb, x_ub, self.x_grid_shape)
        self.u_step = self.step_sizes(u_lb, u_ub, self.u_grid_shape)

        # The nodes and the actions: every combination of levels, one per row
        self.states = self.grid_points(self.x_levels)
        self.inputs = self.grid_points(self.u_levels)
        self.n_nodes = self.states.shape[0]
        self.n_actions = self.inputs.shape[0]

        # Table build options, as given (a rebuilt grid keeps them)
        self.precompute = bool(precompute)
        self.precompute_backend = precompute_backend
        self.verbose = bool(verbose)
        self._jax_transition = False
        self.require_precompute_backend(precompute_backend)

        # Successor and validity tables, built once here when precomputed
        self.x_next = None
        self.action_ok = None
        self.x_next_ok = None
        self.precomputed = bool(precompute)
        if self.precomputed:
            if self.verbose:
                self.print_mesh_summary()
            self.x_next, self.action_ok, self.x_next_ok = self.build_transition(0.0)
            if precompute_backend == BACKEND_JAX:
                self._jax_transition = True

    def rebuilt_on(self, problem) -> StateSpaceGrid:
        """The same grid on ``problem``: its shapes, its period (none for a step problem, on its own clock), its scheme and its table options."""
        dt = self.dt if is_continuous(problem) else None

        return StateSpaceGrid(
            problem,
            x_grid=self.x_grid_shape,
            u_grid=self.u_grid_shape,
            dt=dt,
            solver=self.solver,
            precompute=self.precompute,
            precompute_backend=self.precompute_backend,
            verbose=self.verbose,
        )

    @property
    def X(self) -> BoxSet:
        """The state box the grid spans, ``x_lb ≤ x ≤ x_ub``."""
        return BoxSet(self.x_lb, self.x_ub)

    @property
    def U(self) -> BoxInputSet:
        """The input box the grid's actions span, ``u_lb ≤ u ≤ u_ub``."""
        return BoxInputSet(BoxSet(self.u_lb, self.u_ub))

    # Dynamics and validity

    def transition(self, t: float = 0.0):
        """
        Return ``(x_next, action_ok, x_next_ok)`` at time ``t``.

        Cached tables are returned when ``precompute`` is set; otherwise the
        successor map and validity masks are recomputed for time ``t``.
        """
        if self.precomputed:
            return self.x_next, self.action_ok, self.x_next_ok

        return self.build_transition(t)

    def successors(self, t: float = 0.0) -> np.ndarray:
        """Return the successor states ``x_next`` of shape ``(n_nodes, n_actions, n)``."""
        if self.precomputed:
            return self.x_next

        return self.build_transition(t)[0]

    def on_grid(self, x_next):
        """Mask of successors inside the grid's box, the table's domain (``(N, A)`` for an ``(N, A, n)`` table)."""
        x_lb = self.x_lb
        x_ub = self.x_ub

        # x_lb ≤ x_next ≤ x_ub on every axis
        inside = np.all(x_next >= x_lb, axis=-1) & np.all(x_next <= x_ub, axis=-1)

        return inside

    def ensure_jax_transition(self, t: float = 0.0) -> None:
        """Build or rebuild transition tables with the JAX backend.

        Called by :class:`~minilink.planning.dynamic_programming.dp.DynamicProgrammingPlanner`
        when ``backend="jax"``. Use ``precompute=False`` on the grid in JAX demos
        so the slow NumPy build is skipped at construction time.
        """
        # Already built on device
        if self._jax_transition and self.precomputed:
            return

        if self.verbose and not self.precomputed:
            self.print_mesh_summary()

        # The tables traced on device; a plant JAX cannot trace is refused (JAX missing
        # says so itself)
        try:
            jnp = ensure_jax_x64().numpy
            self.x_next, self.action_ok, self.x_next_ok = self.compute_transition(
                t, jnp
            )
        except ImportError:
            raise
        except Exception as exc:
            raise ValueError(
                "JAX grid precompute requires a JAX-traceable plant f and BoxSet X"
            ) from exc

        self.precomputed = True
        self._jax_transition = True

    # The successor map

    def successor(self, x, u, t, params=None):
        """``x_{k+1}``: the plant one period after ``x``, ``u`` held: the step model's step (``params``: the plant's numbers)."""
        return self.model.step_at(x, u, t, params)

    def stage_cost_law(self, t, params=None):
        """``c(x, u)``: the stage cost of the period starting at ``t`` as a function of the pair, the step model's (``g dt`` under Euler), built once for a table; ``params`` the model's tree."""
        return self.model.stage_cost_law(t, params)

    # The successor tables

    def compute_transition(self, t, xp=np):
        """
        The successors of the step model and the input/state validity masks at time ``t``, ``(x_next, action_ok, x_next_ok)``.

        ``xp`` the array module of the build (:func:`pair_table`): NumPy's
        per-pair loop tests the sets' ``contains``; JAX's ``vmap`` their
        margins, the sets then boxes.
        """
        X = self.problem.X
        U = self.problem.U
        tree = self.model.params
        sys_params = tree["plant"]
        X_params = tree["X"]
        U_params = tree["U"]
        n = self.n
        verbose = self.verbose

        # The grid's box in the build's array module
        grid_box = BoxSet(xp.asarray(self.x_lb), xp.asarray(self.x_ub))

        # On NumPy: an admissible input, and a successor in X and on the grid (the
        # table's domain)
        def numpy_pair(x, u):
            # x_{k+1} = Φ(x_k, u, t): the step model, x + f(x, u, t) dt for Euler
            x_next = self.successor(x, u, t, sys_params)

            action_ok = U.contains(u, x, t, U_params)
            x_next_ok = X.contains(x_next, t, X_params) and bool(self.on_grid(x_next))

            return x_next, action_ok, x_next_ok

        # On JAX: the same from the sets' margins, u ∈ U(x, t), x_next ∈ X(t) and on
        # the grid (off the grid is infeasible)
        def jax_pair(x, u):
            # x_{k+1} = Φ(x_k, u, t): the step model, x + f(x, u, t) dt for Euler
            x_next = self.successor(x, u, t, sys_params)

            action_ok = xp.all(U.margin(u, x, t, U_params) >= 0.0)
            x_next_ok = xp.all(X.margin(x_next, t, X_params) >= 0.0) & xp.all(
                grid_box.margin(x_next) >= 0.0
            )

            return x_next, action_ok, x_next_ok

        # Every (node, action) pair
        pair = numpy_pair if xp is np else jax_pair
        x_next, action_ok, x_next_ok = pair_table(
            pair,
            self,
            xp,
            like=(np.zeros(n), False, False),
            label="Computing x_next array",
            verbose=verbose,
        )

        return x_next, action_ok, x_next_ok

    # Interpolation and reshaping

    def build_interpolator(self, values, method: str = "linear"):
        """
        Return a regular-grid interpolator callable for a node-indexed field.

        ``method`` is one of ``{"linear", "nearest", "cubic", "quintic"}``
        (``"cubic"`` the cubic spline). Out-of-bounds queries return 0. Spline
        methods are smoother but ring across the infeasibility penalty, so they
        suit fields without large cliffs.
        """
        require_grid_method(method, GridField.METHODS)
        grid = values.reshape(self.x_grid_shape)

        return RegularGridInterpolator(
            tuple(self.x_levels),
            grid,
            method=method,
            bounds_error=False,
            fill_value=0.0,
        )

    def interpolate(self, values, queries, method: str = "linear") -> np.ndarray:
        """Interpolate a node-indexed field ``values`` at states ``queries`` (M, n)."""
        interp = self.build_interpolator(values, method)

        return interp(np.asarray(queries, dtype=float))

    def field(self, values, t=None, *, method="linear", outside=None) -> GridField:
        """
        A node-indexed table ``(n_nodes,)`` as a :class:`~minilink.core.fields.GridField` on this grid's levels.

        With times ``t`` ``(T,)``, ``values`` is ``(T, n_nodes)``, one table per
        time. ``method`` is the reading rule, one of
        :attr:`~minilink.core.fields.GridField.METHODS`; ``outside`` the value
        past the grid (the edge held for ``None``).
        """
        require_grid_method(method, GridField.METHODS)
        values = np.asarray(values, dtype=float)
        shape = tuple(self.x_grid_shape) if t is None else (-1, *self.x_grid_shape)

        return GridField(
            self.x_levels, values.reshape(shape), t, method=method, outside=outside
        )

    def grid_from_array(self, values) -> np.ndarray:
        """Reshape a node-indexed array ``(n_nodes,)`` into the state grid shape."""
        return np.asarray(values).reshape(self.x_grid_shape)

    def input_from_policy(self, pi) -> np.ndarray:
        """Map a policy of action ids ``(n_nodes,)`` to inputs ``(n_nodes, m)``."""
        return self.inputs[np.asarray(pi, dtype=int)]

    # Grid lookups

    def nearest_node(self, x) -> int:
        """Return the node id of the grid state closest to ``x``."""
        index = self.nearest_index(x, self.x_lb, self.x_step, self.x_grid_shape)

        return int(np.ravel_multi_index(index, self.x_grid_shape))

    def nearest_action(self, u) -> int:
        """Return the action id of the grid input closest to ``u``."""
        index = self.nearest_index(u, self.u_lb, self.u_step, self.u_grid_shape)

        return int(np.ravel_multi_index(index, self.u_grid_shape))

    def slice_2d(self, grid_nd, x_axis: int = 0, y_axis: int = 1, anchor=None):
        """
        Take a 2-D ``(x_axis, y_axis)`` slice of an ``n``-D grid array.

        Other axes are pinned to the grid node nearest ``anchor`` (defaulting to
        the problem goal when available, otherwise the grid centre).
        """
        grid_nd = np.asarray(grid_nd)
        if self.n == 2:
            return grid_nd if x_axis < y_axis else grid_nd.T

        # The other axes pinned at the node nearest the anchor
        anchor = self.default_anchor() if anchor is None else np.asarray(anchor)
        index = list(
            self.nearest_index(anchor, self.x_lb, self.x_step, self.x_grid_shape)
        )

        # The (x_axis, y_axis) plane through that node
        nx = self.x_grid_shape[x_axis]
        ny = self.x_grid_shape[y_axis]
        out = np.empty((nx, ny), dtype=float)
        for i in range(nx):
            for j in range(ny):
                index[x_axis] = i
                index[y_axis] = j
                out[i, j] = grid_nd[tuple(index)]

        return out

    # Plotting

    def plot_cost_to_go(
        self,
        values,
        *,
        is_3d=False,
        x_axis=0,
        y_axis=1,
        anchor=None,
        vmin=None,
        vmax=None,
        cmap="YlOrRd",
        title="Cost-to-go",
        figsize=None,
        renderer="matplotlib",
        show=True,
        ax=None,
    ) -> PlotResult:
        """
        Draw a node-indexed field on this grid: a heatmap, or a surface with ``is_3d``.

        ``values`` has shape ``(n_nodes,)`` — a cost-to-go, a policy's value, a
        fitted approximation. The heatmap's colours span ``[vmin, vmax]``,
        ``vmin`` 0 by default; the surface is the field clipped to the limits
        given. ``x_axis``, ``y_axis`` and ``anchor`` pick the slice, as in
        :func:`~minilink.planning.dynamic_programming.plotting.plot_cost_to_go`.
        """
        # Lazy import: the graphics load on first use, not with the core
        from minilink.graphical.figure import draw
        from minilink.planning.dynamic_programming import plotting

        values = np.asarray(values, dtype=float)
        slice_of = dict(x_axis=x_axis, y_axis=y_axis, anchor=anchor)

        # A surface takes no colour limits: the field itself is clipped to [vmin, vmax]
        if is_3d:
            if vmin is not None or vmax is not None:
                values = np.clip(values, vmin, vmax)
            spec = plotting.value_surface_figure(
                self, values, **slice_of, cmap=cmap, title=title
            )
            return draw(spec, figsize=figsize, renderer=renderer, show=show, ax=ax)

        # The heatmap, its colours over [vmin, vmax], vmin 0 by default
        spec = plotting.field_figure(
            self,
            values,
            **slice_of,
            vmin=0.0 if vmin is None else vmin,
            vmax=vmax,
            cmap=cmap,
            title=title,
        )

        return draw(spec, figsize=figsize, renderer=renderer, show=show, ax=ax)

    # Persistence

    def save(self, path: str) -> None:
        """Save the successor and validity tables to ``path`` (single ``.npz``)."""
        x_next, action_ok, x_next_ok = self.transition(0.0)
        np.savez(path, x_next=x_next, action_ok=action_ok, x_next_ok=x_next_ok)

    def load(self, path: str) -> None:
        """Load successor and validity tables saved by :meth:`save`."""
        data = np.load(path)
        self.x_next = data["x_next"]
        self.action_ok = data["action_ok"]
        self.x_next_ok = data["x_next_ok"]
        self.precomputed = True

    ###########################################################################
    # Internal machinery
    ###########################################################################

    @staticmethod
    def coerce_shape(shape, dim, label):
        """The grid shape as integers: ``dim`` axes, at least two levels on each."""
        shape = tuple(int(s) for s in shape)
        if len(shape) != dim:
            raise ValueError(f"{label} must have length {dim}")
        if any(s < 2 for s in shape):
            raise ValueError(f"{label} entries must be at least 2")

        return shape

    def state_bounds(self, problem):
        """The state set's bounding box, or the system's state bounds when it is not finite."""
        box = problem.X.bounding_box()
        if not is_finite_box(box):
            box = self.sys.state.box

        return self.require_finite_box(box.lower, box.upper, "state")

    def input_bounds(self, problem):
        """The input set's bounding box; an input set without one is refused."""
        box = problem.U.bounding_box()
        if box is None:
            raise ValueError("StateSpaceGrid needs an input set with a bounding box")

        return self.require_finite_box(box.lower, box.upper, "input")

    @staticmethod
    def require_finite_box(lower, upper, label):
        """Refuse an infinite bound; return the bounds as float arrays."""
        lower = np.asarray(lower, dtype=float)
        upper = np.asarray(upper, dtype=float)
        if not (np.all(np.isfinite(lower)) and np.all(np.isfinite(upper))):
            line = "U=plant.input_box" if label == "input" else "X=plant.state.box"
            raise ValueError(
                f"StateSpaceGrid needs finite {label} bounds: the problem's set is "
                f"unbounded. Declare it on the problem ({line}, the plant's declared "
                "range, or a finite box set)."
            )

        return lower, upper

    @staticmethod
    def step_sizes(lb, ub, shape):
        """Spacing of the levels on each axis, ``(ub − lb) / (N − 1)``."""
        counts = np.asarray(shape, dtype=int)
        spans = np.asarray(ub, dtype=float) - np.asarray(lb, dtype=float)

        step = np.where(counts > 1, spans / np.maximum(counts - 1, 1), 1.0)

        return step

    @staticmethod
    def grid_points(levels):
        """Cartesian product of per-axis levels as rows, C-order over the shape."""
        mesh = np.meshgrid(*levels, indexing="ij")

        return np.stack([axis.ravel() for axis in mesh], axis=1)

    @staticmethod
    def require_precompute_backend(precompute_backend):
        """Refuse an unknown engine for the table build."""
        if precompute_backend not in (BACKEND_NUMPY, BACKEND_JAX):
            raise ValueError(f"Unknown precompute_backend {precompute_backend!r}")

    def print_mesh_summary(self):
        """Print grid size summary (mirrors pyro ``GridDynamicSystem.compute``)."""
        name = self.sys.name
        print(f"\nGenerating mesh for: {name}")
        print("---------------------------------------------------")
        print(f"State space dimensions: {self.n}  Input space dimension: {self.m}")
        print(f"Number of nodes: {self.n_nodes}  Number of actions: {self.n_actions}")
        print(f"Number of node-action pairs: {self.n_nodes * self.n_actions}")
        print("---------------------------------------------------")

    def build_transition(self, t):
        """Build successor and validity tables with the selected precompute backend."""
        if self.precompute_backend == BACKEND_JAX:
            return self.compute_transition(t, ensure_jax_x64().numpy)

        return self.compute_transition(t, np)

    @staticmethod
    def nearest_index(point, lb, step, shape):
        """The multi-index of the grid level nearest ``point`` on every axis."""
        point = np.asarray(point, dtype=float).reshape(-1)

        # i = round((p − lb) / Δ), clipped to the grid
        raw = np.rint((point - lb) / step).astype(int)
        index = tuple(np.clip(raw, 0, np.asarray(shape) - 1))

        return index

    def default_anchor(self):
        """The problem's goal point (``Xf``'s point, else the cost's ``x_bar``, else the start)."""
        return self.problem.goal_point()


###############################################################################
# Internal machinery
###############################################################################


def pair_table(
    fn, grid, xp, *, nodes=None, like=0.0, label="", verbose=False, error=None
):
    """
    A table of ``fn`` over ``grid``'s (node, action) pairs, ``fn(x, u)``, shape ``(n_nodes, n_actions, ...)``; or over the states ``nodes`` ``(M, n)``, ``fn(x)``, shape ``(M, ...)``.

    ``like`` is one value of ``fn`` as a template: a number (``0.0``, ``False``)
    for one table, a tuple for one table per output, each shaped and typed as
    its template. On NumPy (``xp`` is ``numpy``) the per-pair loop; on JAX a
    ``vmap`` over chunks of :data:`PAIR_CHUNK_SIZE` flat indices, every full
    chunk compiled once. ``label`` names the build in its progress lines
    (``verbose``); ``error`` is the message of the ``ValueError`` a JAX build
    that fails raises (``None``: its own error).
    """
    several = isinstance(like, tuple)
    templates = like if several else (like,)

    # The table's leading shape: the pairs, or the states given
    if nodes is None:
        lead = (grid.n_nodes, grid.n_actions)
    else:
        lead = (len(nodes),)
    tables = [
        np.empty(lead + np.shape(v), dtype=np.asarray(v).dtype) for v in templates
    ]

    if xp is np:
        fill_by_loop(fn, grid, nodes, tables, templates, label, verbose)
    else:
        try:
            fill_by_chunks(fn, grid, nodes, tables, label, verbose)
        except Exception as exc:
            if error is None:
                raise
            raise ValueError(error) from exc

    return tuple(tables) if several else tables[0]


def fill_by_loop(fn, grid, nodes, tables, templates, label, verbose):
    """:func:`pair_table`'s NumPy build: one call of ``fn`` per pair (per state), written in place."""
    # A number's table takes float(value); the others the value as it is
    writers = [
        float if np.ndim(v) == 0 and np.asarray(v).dtype == float else None
        for v in templates
    ]

    def write(index, value):
        values = value if len(tables) > 1 else (value,)
        for table, writer, v in zip(tables, writers, values, strict=True):
            table[index] = v if writer is None else writer(v)

    # Over the states given
    if nodes is not None:
        for k in progress(range(len(nodes)), label, verbose):
            write(k, fn(nodes[k]))
        return

    states = grid.states
    inputs = grid.inputs
    A = grid.n_actions

    # For all state nodes, all control actions
    rows = progress(range(grid.n_nodes), label, verbose, unit="pairs", per_item=A)
    for s in rows:
        x = states[s]
        for a in range(A):
            u = inputs[a]
            write((s, a), fn(x, u))


def fill_by_chunks(fn, grid, nodes, tables, label, verbose):
    """:func:`pair_table`'s JAX build: ``vmap`` over chunks of flat indices, the full chunks compiled once for their shape."""
    jax = ensure_jax_x64()
    jnp = jax.numpy
    interval = PAIR_CHUNK_SIZE

    # The flat index of a pair, sa = s A + a; of a state, its row
    if nodes is None:
        states = jnp.asarray(grid.states)
        inputs = jnp.asarray(grid.inputs)
        A = grid.n_actions
        total = grid.n_nodes * A
        lead = 2
        unit = "pairs"

        def one(s, a):
            return fn(states[s], inputs[a])

        def chunk(sa):
            return jax.vmap(one)(sa // A, sa % A)

    else:
        points = jnp.asarray(nodes)
        total = len(nodes)
        lead = 1
        unit = "nodes"

        def one(k):
            return fn(points[k])

        def chunk(k):
            return jax.vmap(one)(k)

    compiled = jax.jit(chunk)

    # Each table seen flat over its pairs (states), the chunks written in place
    flats = [table.reshape(total, *table.shape[lead:]) for table in tables]

    if verbose:
        print(f"{label}.. {total:,} {unit}", flush=True)

    build_start = time.time()
    state = {"enabled": verbose}
    for begin in range(0, total, interval):
        end = min(begin + interval, total)

        # The full chunks run compiled; the shorter last one runs eagerly
        k = jnp.arange(begin, end)
        piece = compiled(k) if end - begin == interval else chunk(k)

        pieces = piece if len(tables) > 1 else (piece,)
        for flat, values in zip(flats, pieces, strict=True):
            flat[begin:end] = np.asarray(values)
        maybe_print_build_progress(
            end, total, build_start, prefix=label, unit=unit, state=state
        )

    if verbose:
        print_build_complete(label, time.time() - build_start, f"({total:,} {unit})")


if __name__ == "__main__":
    from minilink.core.system import DynamicSystem

    class DoubleIntegrator(DynamicSystem):
        def __init__(self):
            super().__init__(state_dim=2, input_dim=1, output_dim=2)
            self.state.lower = np.array([-2.0, -2.0])
            self.state.upper = np.array([2.0, 2.0])
            self.inputs["u"].lower = np.array([-1.0])
            self.inputs["u"].upper = np.array([1.0])

        def f(self, x, u, t=0, params=None):
            return np.array([x[1], u[0]])

    plant = DoubleIntegrator()
    problem = PlanningProblem(plant, U=plant.input_box)
    grid = StateSpaceGrid(problem, x_grid=(11, 11), u_grid=(3,), dt=0.1)
    print("nodes:", grid.n_nodes, "actions:", grid.n_actions)
    print("x_next shape:", grid.successors().shape)
