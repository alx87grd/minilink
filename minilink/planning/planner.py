"""The planner base: a planner solves a declarative problem into a stored solution."""

from __future__ import annotations

import warnings
from abc import ABC
from copy import deepcopy
from typing import TYPE_CHECKING

import numpy as np

from minilink.blocks.sources import TrajectorySource
from minilink.core.params import (
    ParamTree,
    checked,
    first_path,
    flatten,
    holds_path,
    lookup,
    map_leaves,
    merge_known,
    set_leaf,
)
from minilink.core.roles import command_port
from minilink.planning.problems import PlanningProblem, planner_view_of
from minilink.planning.results import (
    PlanningSolution,
    require_cost_to_go,
)

if TYPE_CHECKING:
    from minilink.graphical.common.plot_result import PlotResult

###############################################################################
# Public API
###############################################################################


class Planner(ABC):
    """
    Base class for planners.

    Concrete planners live in family subpackages: ``trajectory_optimization/``,
    ``search/`` (RRT family) and ``dynamic_programming/`` (dynamic programming)
    here, and ``minilink.learning``'s ``reinforcement_learning/`` (the neural
    learner). Every ``solve`` returns a
    :class:`~minilink.planning.results.PlanningSolution` and stores it as
    :attr:`last_solution`; the :class:`~minilink.planning.problems.PlanningProblem`
    stays declarative and does not solve itself.

    Parameters
    ----------
    problem : PlanningProblem
        Declarative planning problem consumed by this planner.

    Notes
    -----
    Offline entry is :meth:`solve`, which returns and stores the
    :class:`~minilink.planning.results.PlanningSolution`, and mirrors it:
    :attr:`controller` is its block, :meth:`cost_to_go` its cost-to-go at a
    state, :meth:`plot_trajectory`, :meth:`animate` and :meth:`plot_cost` its
    plan or its controller's trajectory (integrated on the planner's :attr:`dt`, the
    step its solution carries), :meth:`plot_control_law` and
    :meth:`plot_cost_to_go` its law and cost-to-go.
    """

    #: Planners that read the uncertainty of a stochastic problem set this;
    #: the others read its start set ``X0`` and its ``x0``, and warn.
    accepts_stochastic = False

    #: Planners that minimize over the duration too set this; the others plan on
    #: ``horizon``, and warn.
    chooses_duration = False

    #: The constructor keywords that are the method's numbers, ``params["method"]``
    number_names: tuple = ()

    #: The planner's own step: the step its solution carries, and of its views' simulation
    #: of a feedback law (``None``: none, the loop's automatic step)
    dt = None

    def __init__(self, problem: PlanningProblem) -> None:
        # The declarative problem, and the seed of a planner that draws (None: none)
        self.problem = problem
        self.seed = None

        # Memory
        self.last_solution: PlanningSolution | None = None

        # A deterministic planner reads a stochastic problem's start set, not its draws
        if problem.is_stochastic and not self.accepts_stochastic:
            warnings.warn(
                f"{type(self).__name__} is a deterministic planner: it reads the "
                "start set X0 of this stochastic problem (the support of its start "
                "law) and its x0, and plans on its parameters' means with its "
                "random sources at their mean. Pass problem.nominal() to plan from "
                "the mean start alone.",
                stacklevel=2,
            )

        # A planner on a fixed duration takes the horizon, not its bounds
        if (
            getattr(problem, "horizon_bounds", None) is not None
            and not self.chooses_duration
        ):
            warnings.warn(
                f"{type(self).__name__} plans on a fixed duration: it reads "
                f"horizon={problem.horizon:g} s, not horizon_bounds.",
                stacklevel=2,
            )

    @property
    def params(self) -> dict:
        """
        The planner's tree: the problem's leaves by role, ``"method"`` its numbers, ``"seed"`` its seed.

        A copy, read from the problem at each access: the tree a caller edits
        and passes to ``solve(params=)``, which solves on the planner rebuilt
        there (:func:`planner_at`) and leaves the problem as it is. ``solve()``
        reads the live problem, so an edit meant for every later solve is
        written on the problem (``problem.params["plant"]["m"] = 2.0``). On a
        problem with a law on the plant, the plant is at its design point
        (each law at its mean), wherever a part holds it, the numbers the
        planner plans with; the seed is ``None`` for a planner that draws
        nothing.
        """
        method = {name: getattr(self, name) for name in self.number_names}
        problem = planner_view_of(self.problem)

        return deepcopy(ParamTree({**problem, "method": method, "seed": self.seed}))

    def build_kwargs(self) -> dict:
        """The keywords that rebuild this planner on another problem: its structure and the numbers it was given, never a display (the workflow is the verb's)."""
        raise NotImplementedError(f"{type(self).__name__} has no build_kwargs")

    def rebuilt_on(self, problem, kwargs) -> Planner:
        """A planner of this kind on ``problem`` from ``kwargs`` (:meth:`build_kwargs`, the changed numbers in): what :func:`planner_at` solves with."""
        return type(self)(problem, **kwargs)

    # Solve entries: each family overrides its own

    def solve(self, **kwargs):
        """
        Offline solve entry: the planner's verb, each planner's own solve.

        Every planner answers ``solve``, the one offline entry of the family.
        """
        raise NotImplementedError(f"{type(self).__name__}.solve is not implemented")

    # The latest solution's controller and cost-to-go

    @property
    def controller(self):
        """The latest solution's controller: a feedback block, or the open-loop source of a trajectory planner."""
        return require_solution(self).controller

    def cost_to_go(self, x, t=None) -> float:
        """The latest solution's cost-to-go field read at ``x`` (at ``t`` when given), a ``float``."""
        solution = require_solution(self)
        J = require_cost_to_go(solution, type(self).__name__)
        x = np.asarray(x, dtype=float)

        # J(x), or J(x, t) on a field that reads the time
        if t is None:
            value = J(x)
        else:
            value = J(x, t=t)

        return float(value)

    # Views of the latest solution

    def plot_trajectory(
        self,
        *,
        dt=None,
        signals=("x", "u"),
        figsize=None,
        renderer="matplotlib",
        show=True,
        ax=None,
    ) -> PlotResult:
        """The latest solution's plan, else its controller's trajectory on ``dt``, by default the planner's (:meth:`PlanningSolution.plot_trajectory`)."""
        return require_solution(self).plot_trajectory(
            dt=self.dt if dt is None else dt,
            signals=signals,
            figsize=figsize,
            renderer=renderer,
            show=show,
            ax=ax,
        )

    def animate(
        self,
        *,
        dt=None,
        speed=1.0,
        is_3d=False,
        scene_title=None,
        camera=None,
        overlays=None,
        renderer="matplotlib",
        show=True,
    ):
        """The latest solution's plan, else its controller's trajectory on ``dt``, by default the planner's, animated (:meth:`PlanningSolution.animate`)."""
        return require_solution(self).animate(
            dt=self.dt if dt is None else dt,
            speed=speed,
            is_3d=is_3d,
            scene_title=scene_title,
            camera=camera,
            overlays=overlays,
            renderer=renderer,
            show=show,
        )

    def plot_cost(
        self, *, dt=None, figsize=None, renderer="matplotlib", show=True, ax=None
    ) -> PlotResult:
        """The running cost along the latest solution's plan, else its controller's trajectory on ``dt``, by default the planner's (:meth:`PlanningSolution.plot_cost`)."""
        return require_solution(self).plot_cost(
            dt=self.dt if dt is None else dt,
            figsize=figsize,
            renderer=renderer,
            show=show,
            ax=ax,
        )

    def plot_control_law(
        self,
        *,
        x_axis=None,
        y_axis=None,
        u_axis=0,
        anchor=None,
        bounds=None,
        grid_shape=(101, 101),
        t=0.0,
        is_3d=False,
        trajectory=None,
        title=None,
        figsize=None,
        renderer="matplotlib",
        show=True,
        ax=None,
    ) -> PlotResult:
        """The latest solution's law (:meth:`PlanningSolution.plot_control_law`, the same keywords): a ``PlotResult``."""
        return require_solution(self).plot_control_law(
            x_axis=x_axis,
            y_axis=y_axis,
            u_axis=u_axis,
            anchor=anchor,
            bounds=bounds,
            grid_shape=grid_shape,
            t=t,
            is_3d=is_3d,
            trajectory=trajectory,
            title=title,
            figsize=figsize,
            renderer=renderer,
            show=show,
            ax=ax,
        )

    def plot_cost_to_go(
        self,
        *,
        x_axis=0,
        y_axis=1,
        anchor=None,
        bounds=None,
        grid_shape=(51, 51),
        t=0.0,
        jmax=None,
        is_3d=False,
        trajectory=None,
        title=None,
        figsize=None,
        renderer="matplotlib",
        show=True,
        ax=None,
    ) -> PlotResult:
        """The latest solution's cost-to-go field (:meth:`PlanningSolution.plot_cost_to_go`, the same keywords): a ``PlotResult``."""
        return require_solution(self).plot_cost_to_go(
            x_axis=x_axis,
            y_axis=y_axis,
            anchor=anchor,
            bounds=bounds,
            grid_shape=grid_shape,
            t=t,
            jmax=jmax,
            is_3d=is_3d,
            trajectory=trajectory,
            title=title,
            figsize=figsize,
            renderer=renderer,
            show=show,
            ax=ax,
        )

    ###########################################################################
    # Internal machinery
    ###########################################################################

    def store_solution(self, solution: PlanningSolution) -> PlanningSolution:
        """Keep ``solution`` as :attr:`last_solution`, and return it."""
        self.last_solution = solution
        return solution


###############################################################################
# Internal machinery
###############################################################################


def require_solution(planner) -> PlanningSolution:
    """Refuse a planner with no solution yet; return the latest one."""
    if planner.last_solution is None:
        raise ValueError("No solution has been computed yet")

    return planner.last_solution


def open_loop_controller_of(trajectory, sys, *, hold="linear") -> TrajectorySource:
    """
    The trajectory's input as a source block ``u = pi(t)`` for the plant ``sys``: ``controller >> sys``.

    The source carries the plant's action port (``u``, or its single
    input) so that series wiring and the evaluator feed it as the plant
    expects; a plant with several named ports and no ``u`` gets the
    stacked input vector, to wire by hand.
    """
    u = trajectory.u

    # The command port's values, when the plant has a u port or a single input
    if "u" in sys.inputs or len(sys.inputs) == 1:
        u = sys.ports(u, command_port(sys))

    return TrajectorySource(trajectory.t, u, hold=hold)


def planner_at(planner, params) -> Planner:
    """
    A planner of the same kind at the complete tree ``params`` of ``planner.params``: what ``solve(params=)`` solves with.

    A new planner, built from the planner's keywords (the numbers it was
    given, never the defaults it derived, so a changed problem derives its
    own) on a copy of its problem holding the tree; the planner is unchanged.
    It inherits no display: the caller's ``solve`` hands its own workflow
    keywords (``verbose``, ``callback``, ...) to the rebuilt planner's.
    A method number the tree leaves at the planner's value is not given: it
    is derived again on the new problem (the discount factor follows a new
    rate); a number the tree changes is given. The host planners solve
    through it (value iteration, LQR, RRT, RRT*); a planner
    with a compiled face (trajectory optimization, MPPI) solves at a tree
    through the face.
    """
    require_known_numbers(planner, (params or {}).get("method"))
    reference = planner.params
    params = checked(params, reference)
    problem_leaves, method, seed = planner_tree_parts(params)
    problem = problem_with(planner.problem, problem_leaves, reference)

    # The numbers the tree changes: the others stay derived (or given) as they were
    own = reference["method"]
    changed = {
        name: value
        for name, value in (method or {}).items()
        if not np.array_equal(np.asarray(value), np.asarray(own[name]))
    }
    kwargs = {**planner.build_kwargs(), **changed}
    if seed is not None:
        kwargs["seed"] = seed

    return planner.rebuilt_on(problem, kwargs)


def given_numbers(**numbers) -> dict:
    """The numbers the caller gave (``None``: derived from the problem, left out)."""
    return {name: value for name, value in numbers.items() if value is not None}


def planner_tree_parts(params):
    """``(problem, method, seed)``: a planner's tree split into the problem's leaves, the method's numbers and the seed."""
    if not params:
        return None, None, None
    problem = ParamTree(
        {key: value for key, value in params.items() if key not in ("method", "seed")}
    )

    return problem, params.get("method"), params.get("seed")


def require_known_numbers(planner, method):
    """Refuse a number the planner's method does not have."""
    unknown = sorted(set(method or {}) - set(planner.number_names))
    if unknown:
        raise ValueError(
            f"{type(planner).__name__} has no number(s) {unknown} under "
            f'params["method"]; its numbers are {list(planner.number_names)}'
        )


def host_copy(tree):
    """A copy of a planner's complete tree for its solution, every leaf on the host (:func:`host_tree`)."""
    return host_tree(deepcopy(tree))


def host_tree(tree):
    """A tree with every leaf a NumPy value (``None`` kept, an empty subtree kept empty), or ``None`` for none."""
    if not tree:
        return None
    if not isinstance(tree, dict):
        return tree

    return map_leaves(host_leaf, tree)


def host_leaf(value):
    """One leaf on the host: a NumPy value, ``None`` kept."""
    return None if value is None else np.asarray(value)


def problem_with(problem, params, reference):
    """
    The problem itself for no values, else a copy holding them: its parts copied, so the caller's stay as they are.

    ``reference`` is the tree ``params`` was edited from (the tool's own). A law
    whose number ``params`` changes is dropped: that number is the one given. A
    law whose number is as in ``reference`` stays, so the copy draws it as the
    problem does.
    """
    if not params:
        return problem
    params = host_tree(params)

    merged = merge_known(problem.parts_view(), params)
    copy = deepcopy(problem)
    copy.params = merged
    copy.distributions = laws_kept(
        problem.distributions, params, reference, problem.parts_view()
    )

    return copy


def laws_kept(laws, params, reference, view):
    """
    The laws whose number ``params`` leaves as it is in ``reference``: a number set by hand is not drawn.

    A law's number is read at its first path in the problem's ``view`` (the
    plant's, for a law written at a limit's path); a number the tool's tree does
    not hold (a box lowered to the program's bounds) is not set by it, and its
    law stays.
    """
    kept = {}
    for path, law in flatten(laws):
        number = first_path(view, path)
        if not holds_path(params, number):
            set_leaf(kept, path, law)
            continue
        given = np.asarray(lookup(params, number))
        own = np.asarray(lookup(reference, number))
        if given.shape == own.shape and np.array_equal(given, own):
            set_leaf(kept, path, law)

    return kept
