"""Every planner's numbers: one tree, overridden per solve (DESIGN §6, the four kinds of argument)."""

from unittest import mock

import numpy as np
import pytest

from minilink import (
    DynamicProgrammingPlanner,
    LQRPlanner,
    Pendulum,
    PlanningProblem,
    QuadraticCost,
    RRTPlanner,
    RRTStarPlanner,
)
from minilink.core.sets import BallSet
from minilink.planning.planner import planner_at
from tests.unittest.planning_helpers import edited

X_UP = np.array([np.pi, 0.0])


def bounded_pendulum():
    plant = Pendulum()
    plant.state.lower = np.array([-np.pi, -6.0])
    plant.state.upper = np.array([np.pi, 6.0])
    return plant


def regulation():
    plant = bounded_pendulum()
    cost = QuadraticCost.from_system(plant, Q=np.eye(2), R=0.1 * np.eye(1))
    return PlanningProblem(
        plant,
        x0=np.zeros(2),
        cost=cost,
        X=plant.state.box,
        U=plant.input_box,
        discount_rate=0.5,
    )


def reach():
    plant = bounded_pendulum()
    cost = QuadraticCost.from_system(plant, x_bar=X_UP)
    return PlanningProblem(
        plant,
        x0=np.zeros(2),
        cost=cost,
        X=plant.state.box,
        U=plant.input_box,
        Xf=BallSet(X_UP, 0.5),
        horizon=5.0,
    )


GRID = dict(x_grid=(9, 9), u_grid=(3,), dt=0.1)

PLANNERS = {
    "value iteration": (
        lambda **k: DynamicProgrammingPlanner(
            regulation(), max_iterations=30, **GRID, **k
        ),
        {"gamma": 0.9},
    ),
    "LQR": (
        lambda **k: LQRPlanner(reach().replace(Xf=None), **k),
        {"x_bar": X_UP},
    ),
    "RRT": (
        lambda **k: RRTPlanner(reach(), max_iterations=60, **k),
        {"goal_bias": 0.3},
    ),
    "RRT*": (
        lambda **k: RRTStarPlanner(reach(), max_iterations=40, **k),
        {"radius_constant": 2.0},
    ),
}


def fingerprint(solution):
    """The numbers a solution carries: its cost-to-go at a few states, else its plan."""
    states = [np.array([a, 0.0]) for a in (-1.0, 0.5, 2.0)]
    if solution.cost_to_go is not None:
        return np.array([solution.cost_to_go(x) for x in states])
    return np.asarray(solution.trajectory.x)


@pytest.mark.parametrize("name", list(PLANNERS))
def test_every_planner_answers_its_tree(name):
    build, numbers = PLANNERS[name]
    planner = build()
    tree = planner.params

    assert {"plant", "cost", "x0", "t0", "method", "seed"} <= set(tree)
    assert set(numbers) <= set(tree["method"])


@pytest.mark.parametrize("name", list(PLANNERS))
def test_a_solve_at_a_tree_is_the_planner_built_there(name):
    build, numbers = PLANNERS[name]
    planner = build()
    before = {
        key: np.copy(value)
        for key, value in planner.params["method"].items()
        if value is not None
    }

    at_tree = planner.solve(params=edited(planner.params, {"method": numbers}))
    built_there = build(**numbers).solve()

    np.testing.assert_allclose(fingerprint(at_tree), fingerprint(built_there))
    for key, value in before.items():
        np.testing.assert_array_equal(planner.params["method"][key], value)


def test_a_changed_problem_derives_its_own_numbers():
    """The rebuild keeps the numbers given, never the defaults derived: the discount follows the rate."""
    vi = DynamicProgrammingPlanner(regulation(), max_iterations=30, **GRID)
    at_faster_rate = planner_at(vi, edited(vi.params, {"discount_rate": 1.0}))

    np.testing.assert_allclose(at_faster_rate.gamma, np.exp(-1.0 * GRID["dt"]))
    np.testing.assert_allclose(vi.gamma, np.exp(-0.5 * GRID["dt"]))


def test_an_unknown_number_is_refused_with_the_known_ones():
    vi = DynamicProgrammingPlanner(regulation(), max_iterations=30, **GRID)
    with pytest.raises(ValueError, match="its numbers are"):
        vi.solve(params={"method": {"learning_rate": 0.1}})


def test_the_shortcuts_read_the_solution_a_solve_at_a_tree_returned():
    """One last answer (RULES 2.4): the planner's shortcuts follow ``last_solution``, never older tables."""
    build, numbers = PLANNERS["value iteration"]
    planner = build()
    planner.solve()
    solution = planner.solve(params=edited(planner.params, {"method": numbers}))
    x = np.array([0.5, 0.0])

    assert solution is planner.last_solution
    assert planner.cost_to_go(x) == solution.cost_to_go(x)
    assert planner.controller is solution.controller


def test_every_planner_takes_params_by_keyword_only():
    """One ``solve`` shape (DESIGN §6): ``params=`` by keyword on every planner that takes it."""
    import inspect

    from minilink import TrajectoryOptimizationPlanner
    from minilink.planning import MPPIPlanner

    planners = (
        DynamicProgrammingPlanner,
        LQRPlanner,
        RRTPlanner,
        RRTStarPlanner,
        TrajectoryOptimizationPlanner,
        MPPIPlanner,
    )
    for planner in planners:
        parameter = inspect.signature(planner.solve).parameters["params"]
        assert parameter.kind is inspect.Parameter.KEYWORD_ONLY, planner.__name__


WORKFLOW = {"verbose", "callback", "live_plot", "record_history", "history_stride"}


@pytest.mark.parametrize("name", list(PLANNERS))
def test_a_rebuilt_planner_inherits_no_display(name):
    build, _ = PLANNERS[name]
    kwargs = build().build_kwargs()

    assert not {key for key in kwargs if key in WORKFLOW or key.startswith("live_plot")}


def test_a_verbose_solve_at_a_tree_reports_once_from_the_verb(capsys):
    """``solve(params=, verbose=True)``: the rebuilt planner gets no display keyword, its solve prints once."""
    from unittest import mock

    build, numbers = PLANNERS["value iteration"]
    planner = build()
    constructor = DynamicProgrammingPlanner.__init__
    with mock.patch.object(
        DynamicProgrammingPlanner, "__init__", autospec=True, side_effect=constructor
    ) as built:
        planner.solve(params=edited(planner.params, {"method": numbers}), verbose=True)

    assert built.call_count == 1
    assert not set(built.call_args.kwargs) & WORKFLOW
    assert capsys.readouterr().out.count("Bellman equation solved!") == 1


def test_the_grids_table_options_survive_a_discount_and_a_tree():
    """A grid built with precompute=False keeps it through gamma= and solve(params=)."""
    from minilink.planning.dynamic_programming.discretizer import StateSpaceGrid

    problem = regulation()
    grid = StateSpaceGrid(problem, x_grid=(9, 9), u_grid=(3,), dt=0.1, precompute=False)
    planner = DynamicProgrammingPlanner(problem, grid=grid, gamma=0.9, max_iterations=5)
    assert planner.grid is not grid and not planner.grid.precompute

    with mock.patch.object(
        DynamicProgrammingPlanner,
        "__init__",
        autospec=True,
        side_effect=DynamicProgrammingPlanner.__init__,
    ) as built:
        planner.solve(params=edited(planner.params, {"method": {"gamma": 0.8}}))
    rebuilt = built.call_args.args[0]
    assert rebuilt.grid.precompute is False and rebuilt.grid.precomputed is False
    assert rebuilt.gamma == 0.8


def test_every_planner_takes_verbose_off_by_default():
    """``verbose=False`` on every planner's solve (LQR, RRT, RRT* and MPPI included)."""
    import inspect

    from minilink import ReinforcementLearningPlanner, TrajectoryOptimizationPlanner
    from minilink.planning import MPPIPlanner

    planners = (
        DynamicProgrammingPlanner,
        LQRPlanner,
        RRTPlanner,
        RRTStarPlanner,
        TrajectoryOptimizationPlanner,
        MPPIPlanner,
        ReinforcementLearningPlanner,
    )
    for planner in planners:
        parameter = inspect.signature(planner.solve).parameters["verbose"]
        assert parameter.default is False, planner.__name__
        assert parameter.kind is inspect.Parameter.KEYWORD_ONLY, planner.__name__


@pytest.mark.parametrize("name", ["LQR", "RRT", "RRT*"])
def test_a_verbose_solve_prints_its_record_once(name, capsys):
    build, numbers = PLANNERS[name]
    planner = build()
    solution = planner.solve(verbose=True)
    assert capsys.readouterr().out == f"{solution.record}\n"
    planner.solve(params=edited(planner.params, {"method": numbers}), verbose=True)
    assert (
        capsys.readouterr().out.count("\n")
        == str(planner.last_solution.record).count("\n") + 1
    )
    planner.solve()
    assert capsys.readouterr().out == ""


def test_solve_steps_takes_a_tree_as_solve_does():
    build, numbers = PLANNERS["value iteration"]
    planner = build()
    at_tree = planner.solve_steps(5, params=edited(planner.params, {"method": numbers}))
    built_there = build(**numbers).solve_steps(5)
    np.testing.assert_allclose(fingerprint(at_tree), fingerprint(built_there))
    assert at_tree is planner.last_solution


def small_learner():
    """A small RL planner on a bounded pendulum, built without training."""
    pytest.importorskip("jax")
    import warnings

    from minilink import ReinforcementLearningPlanner

    plant = Pendulum()
    plant.inputs["u"].lower = np.array([-4.0])
    plant.inputs["u"].upper = np.array([4.0])
    problem = PlanningProblem(
        plant,
        x0=[0.1, 0.0],
        cost=QuadraticCost.from_system(plant),
        U=plant.input_box,
        horizon=np.inf,
    )
    with warnings.catch_warnings():
        warnings.simplefilter("ignore")  # the default discount's notice
        return ReinforcementLearningPlanner(
            problem,
            dt=0.1,
            hidden=(4,),
            n_rollouts=2,
            n_steps_per_update=8,
            batch_size=16,
        )


@pytest.mark.jax
def test_the_learning_curve_and_a_sources_signal_take_show():
    import matplotlib

    matplotlib.use("Agg")
    from minilink import Step

    planner = small_learner()
    planner.solve(n_timesteps=16)
    # A session with a window: show=False shows nothing, the default shows once
    with (
        mock.patch("minilink.graphical.common.show.show_in_window") as shown,
        mock.patch(
            "minilink.graphical.common.show.resolve_show",
            side_effect=lambda show, renderer: "window" if show else None,
        ),
    ):
        ax = planner.plot_learning_curve(show=False).axes
        source = Step()
        source.compute_trajectory(tf=2.0)
        source.plot_trajectory(show=False)
        assert not shown.called
        planner.plot_learning_curve()
        assert shown.call_count == 1
    assert ax.get_xlabel() == "timesteps"


@pytest.mark.jax
def test_the_learning_curve_draws_on_plotly():
    pytest.importorskip("plotly")
    planner = small_learner()
    planner.solve(n_timesteps=16)
    result = planner.plot_learning_curve(renderer="plotly", show=False)
    assert result.renderer == "plotly"
    assert [trace.type for trace in result.figure.data] == ["scatter"]


@pytest.mark.jax
def test_an_mppi_solve_prints_its_record_when_verbose(capsys):
    from minilink.planning import MPPIPlanner

    problem = reach().replace(Xf=None, horizon=0.5)
    planner = MPPIPlanner(problem, dt=0.1, n_rollouts=8, n_iterations=1)
    solution = planner.solve(verbose=True)
    assert capsys.readouterr().out == f"{solution.record}\n"


def test_a_random_plants_plan_scores_alike_at_a_copy_of_the_planners_tree():
    """The judge draws the plant's noise per trial from its key, whatever seed the planner's tree holds."""
    import copy

    from minilink import NoisyPendulum
    from minilink.blocks.sources import WhiteNoise
    from minilink.core.diagram import DiagramSystem
    from minilink.planning.trajectory_optimization.planner import (
        TrajectoryOptimizationPlanner,
    )

    plant = DiagramSystem()
    plant.add_subsystem(NoisyPendulum(), "pendulum")
    plant.add_subsystem(WhiteNoise(1, psd=0.5, sample_period=0.05, seed=3), "noise")
    plant.connect("noise", "y", "pendulum", "d")
    plant.expose_input("u", [("pendulum", "u")])
    plant.inputs["u"].lower = np.array([-5.0])
    plant.inputs["u"].upper = np.array([5.0])
    cost = QuadraticCost.from_system(plant, Q=np.eye(2), R=0.1 * np.eye(1))
    problem = PlanningProblem(
        plant, x0=[0.5, 0.0], cost=cost, horizon=1.0, U=plant.input_box
    )

    planner = TrajectoryOptimizationPlanner(problem, n_steps=10, backend="numpy")
    own = problem.evaluate(planner.solve(), n_trials=4, backend="numpy")
    copied = problem.evaluate(
        planner.solve(params=copy.deepcopy(planner.params)),
        n_trials=4,
        backend="numpy",
    )
    np.testing.assert_array_equal(own.J, copied.J)
    assert len(np.unique(own.J)) == 4


def test_a_planners_tree_is_a_copy_and_a_solve_reads_the_live_problem():
    """An edit of ``planner.params`` stays in the copy; ``solve()`` reads the problem, ``solve(params=)`` the tree."""
    plant = Pendulum()
    plant.inputs["u"].lower = np.array([-5.0])
    plant.inputs["u"].upper = np.array([5.0])
    cost = QuadraticCost.from_system(plant, x_bar=np.array([np.pi, 0.0]))
    problem = PlanningProblem(plant, cost=cost, horizon=np.inf, U=plant.input_box)
    planner = LQRPlanner(problem)

    # The tree is read from the problem at each access, and is the caller's to edit
    tree = planner.params
    tree["plant"]["m"] = 2.0
    assert plant.params["m"] == 1.0 and planner.params["plant"]["m"] == 1.0
    assert tree["plant"] is not plant.params

    # A solve at the tree plans on its numbers and leaves the problem as it is
    own = planner.solve()
    at_tree = planner.solve(params=tree)
    assert not np.allclose(at_tree.record.K, own.record.K)
    assert plant.params["m"] == 1.0

    # An edit of the problem is seen by the next solve and the next tree
    problem.params["plant"]["m"] = 2.0
    np.testing.assert_allclose(planner.solve().record.K, at_tree.record.K)
    assert planner.params["plant"]["m"] == 2.0


def test_a_partial_tree_is_refused_by_its_whole_path():
    """The partial merge and the complete check name a number by its whole path."""
    from minilink.core.params import merge_known, require_complete

    tree = {"plant": {"m": 1.0, "inertia": {"I": np.eye(2)}}}
    with pytest.raises(ValueError, match=r"params\['plant'\] has no entry 'k'"):
        merge_known(tree, {"plant": {"k": 2.0}})
    with pytest.raises(
        ValueError, match=r"params\['plant'\]\['inertia'\]\['I'\] has shape \(2, 2\)"
    ):
        merge_known(tree, {"plant": {"inertia": {"I": np.eye(3)}}})
    with pytest.raises(
        ValueError, match=r"params\['plant'\]\['inertia'\] is a subtree"
    ):
        merge_known(tree, {"plant": {"inertia": 3.0}})
    with pytest.raises(ValueError, match=r"params\['plant'\]\['m'\] is a leaf"):
        merge_known(tree, {"plant": {"m": {"value": 3.0}}})
    with pytest.raises(
        ValueError, match=r"params\['plant'\]\['inertia'\]\['I'\] has shape \(2, 2\)"
    ):
        require_complete({"plant": {"m": 1.0, "inertia": {"I": np.eye(3)}}}, tree)
