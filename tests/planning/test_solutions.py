"""What every planner returns, and its score."""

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
from minilink.blocks import TrajectorySource
from minilink.core.sets import BallSet, SingletonSet
from minilink.core.trajectory import Trajectory
from minilink.dynamics.catalog.equations import DoubleIntegrator
from minilink.planning import (
    PlanningSolution,
    Uniform,
)
from tests.helpers import (
    GRID,
    X_UP,
    edited,
    reach,
    regulation,
    small_rl_planner,
)


def move_problem(stochastic=False):
    """A double integrator brought to rest at the origin in two seconds."""
    plant = DoubleIntegrator()
    plant.inputs["u"].lower = np.array([-2.0])
    plant.inputs["u"].upper = np.array([2.0])
    cost = QuadraticCost.from_system(plant, Q=np.eye(2), R=0.1 * np.eye(1))
    if stochastic:
        return PlanningProblem(
            plant,
            cost=cost,
            horizon=2.0,
            Xf=SingletonSet([0.0, 0.0]),
            x0=Uniform([0.8, -0.2], [1.2, 0.2]),
            U=plant.input_box,
        )
    return PlanningProblem(
        plant,
        x0=[1.0, 0.0],
        Xf=SingletonSet([0.0, 0.0]),
        cost=cost,
        horizon=2.0,
        U=plant.input_box,
    )


# --- open-loop planners: the source block replays the schedule ---


# --- feedback planners: the law handed out is the law scored and drawn ---


# --- the solution knows its problem, shows what the planner produced, and compares ---


def solved_pendulum():
    """One problem, two feedback solutions (value iteration and LQR) with their rollouts."""
    import matplotlib

    matplotlib.use("Agg")
    from minilink import LQRPlanner

    plant = Pendulum()
    plant.state.lower = np.array([-2.0 * np.pi, -8.0])
    plant.state.upper = np.array([2.0 * np.pi, 8.0])
    plant.inputs["u"].lower = np.array([-5.0])
    plant.inputs["u"].upper = np.array([5.0])
    cost = QuadraticCost.from_system(plant, Q=np.eye(2), R=np.eye(1), x_bar=[np.pi, 0])
    problem = PlanningProblem(
        plant,
        x0=[0.0, 0.0],
        Xf=SingletonSet([np.pi, 0.0]),
        cost=cost,
        horizon=np.inf,
        X=plant.state.box,
        penalize_failure=True,
        failure_cost=500.0,
        U=plant.input_box,
    )
    vi = DynamicProgrammingPlanner(
        problem, x_grid=(21, 21), u_grid=(3,), dt=0.1, gamma=0.95, tol=0.5
    )
    return (
        problem,
        vi.solve(),
        LQRPlanner(problem, dt=0.1).solve(),
    )


def test_planner_shortcuts_draw_the_latest_solution():
    """A planner's plots draw its latest solution; refused before any solve."""
    from minilink import LQRPlanner

    problem, vi, lqr = solved_pendulum()
    planner = LQRPlanner(problem)
    with pytest.raises(ValueError):
        planner.plot_control_law()
    planner.solve()
    assert planner.plot_control_law(show=False).figure is not None
    assert planner.plot_cost_to_go(show=False, grid_shape=(9, 9)).figure is not None


def test_value_iteration_plots_its_own_tables_under_the_solution_names():
    """On the grid planner, plot_cost_to_go and plot_control_law draw the J and π tables."""
    problem, vi, lqr = solved_pendulum()
    planner = DynamicProgrammingPlanner(
        problem, x_grid=(11, 11), u_grid=(3,), dt=0.2, gamma=0.9, tol=1.0
    )
    with pytest.raises(ValueError):
        planner.plot_control_law()
    planner.solve()
    assert planner.plot_cost_to_go(show=False).figure is not None
    assert planner.plot_control_law(show=False).figure is not None


def test_compare_reads_the_solutions_side_by_side():

    problem, vi, lqr = solved_pendulum()
    race = problem.compare(VI=vi, LQR=lqr, dt=0.1, backend="numpy")
    assert len(race) == 2 and race["LQR"] is lqr and list(race) == ["VI", "LQR"]
    table = str(race)
    assert table.splitlines()[1].startswith("Comparison, ")
    titles = [half.strip() for half in table.splitlines()[3].split("│")]
    assert titles == ["", "nominal trajectory", "simulation"]
    assert "converged" not in table and "converged" in str(race["VI"])

    axes = race.plot_control_law(show=False).axes
    assert [ax.get_title() for ax in axes] == ["VI", "LQR"]
    assert axes[0].collections[0].get_clim() == axes[1].collections[0].get_clim()
    axes = race.plot_cost_to_go(show=False, grid_shape=(9, 9)).axes
    assert axes[0].collections[0].get_clim() == axes[1].collections[0].get_clim()
    axes = race.plot_simulated_trajectory(show=False).axes
    assert len(axes) == 3 and len(axes[0].get_lines()) == 2

    # The same panels with Plotly, titled above them
    pytest.importorskip("plotly")
    laws = race.plot_control_law(title="laws", renderer="plotly", show=False)
    assert [type(trace).__name__ for trace in laws.figure.data] == ["Heatmap"] * 2
    assert laws.figure.layout.title.text == "laws"
    runs = race.plot_simulated_trajectory(renderer="plotly", show=False)
    assert [trace.name for trace in runs.figure.data[:2]] == ["VI", "LQR"]

    # one evaluation scores every policy on the same draws; a solution stands for its policy
    scored = race
    J_lqr = problem.evaluate(lqr.controller, dt=0.1, backend="numpy").J
    np.testing.assert_array_equal(scored.evaluations["LQR"].J, J_lqr)
    assert f"{float(J_lqr[0]):.4g}" in str(scored) and scored.problem is problem
    np.testing.assert_array_equal(
        scored.difference("VI", "LQR"),
        scored.evaluations["VI"].J - scored.evaluations["LQR"].J,
    )

    # a bare controller and an evaluation already computed take part too
    mixed = problem.compare(LQR=lqr.controller, VI=scored.evaluations["VI"], dt=0.1)
    assert list(mixed) == ["LQR"] and str(mixed["LQR"].record) == "given"
    assert [line.split()[0] for line in str(mixed).splitlines()[6:-1]] == ["LQR", "VI"]
    on_grid = DynamicProgrammingPlanner(problem, x_grid=(11, 11), u_grid=(3,), dt=0.2)
    assert np.all(np.isfinite(on_grid.evaluate_policy(lqr).params["values"]))

    with pytest.raises(TypeError, match="named entries"):
        problem.compare(vi, dt=0.1)
    with pytest.raises(ValueError, match="at least one entry"):
        problem.compare(dt=0.1)


def test_compare_reads_dt_as_evaluate_does():
    """A sampled controller runs on its own clock, dt omitted; a continuous one on dt, else its automatic step."""
    from minilink.control import lqr as lqr_design

    plant = Pendulum()
    cost = QuadraticCost.from_system(plant)
    problem = PlanningProblem(plant, x0=np.array([0.3, 0.0]), cost=cost, horizon=2.0)
    law = lqr_design(plant, np.eye(2), np.eye(1))

    on_clock = problem.compare(LQR=law % 0.1, backend="numpy").evaluations["LQR"]
    alone = problem.evaluate(law % 0.1, backend="numpy")
    np.testing.assert_array_equal(on_clock.J, alone.J)
    stated = problem.compare(LQR=law % 0.1, dt=0.1, backend="numpy").evaluations["LQR"]
    np.testing.assert_array_equal(stated.J, alone.J)

    continuous = problem.compare(LQR=law, backend="numpy").evaluations["LQR"]
    np.testing.assert_array_equal(
        continuous.J, problem.evaluate(law, backend="numpy").J
    )
    with pytest.raises(ValueError, match="own clock"):
        problem.compare(LQR=law % 0.1, dt=0.05, backend="numpy")


# --- a comparison reads each answer's plan beside its run ---


class HandPlanRecord:
    """The record of a plan written by hand."""

    success = True

    def __str__(self):
        return "written by hand"


def judged_move(t0=0.0, horizon=2.0, radius=0.2, x0=(1.0, 0.0)):
    """A double integrator brought into a ball around the origin by t0 + horizon, |u| ≤ 2."""
    plant = DoubleIntegrator()
    plant.inputs["u"].lower = np.array([-2.0])
    plant.inputs["u"].upper = np.array([2.0])
    cost = QuadraticCost.from_system(plant, Q=np.eye(2), R=0.1 * np.eye(1))

    return PlanningProblem(
        plant,
        x0=x0,
        Xf=BallSet(np.zeros(2), radius),
        cost=cost,
        horizon=horizon,
        t0=t0,
        U=plant.input_box,
    )


def hand_plan(problem, length=2.5):
    """A plan of ``length`` seconds from the problem's start, longer than its horizon: x₁ = 1 − 0.4 (t − t0), u = 0."""
    t = problem.t0 + np.linspace(0.0, length, int(round(10 * length)) + 1)
    x = np.vstack([1.0 - 0.4 * (t - problem.t0), np.full(t.size, -0.4)])
    u = np.zeros((1, t.size))
    plan = Trajectory(t, x, u)

    return PlanningSolution(
        problem=problem,
        controller=TrajectorySource(t, u, hold="zoh"),
        record=HandPlanRecord(),
        trajectory=plan,
    )


def halves_of(table, name):
    """The nominal half and the simulation half of ``name``'s line in a comparison's table."""
    line = next(line for line in table.splitlines() if line.startswith(f"{name} "))
    _, plan, run = (half.strip() for half in line.split("│"))

    return plan, run


def test_the_table_scores_the_nominal_trajectory_cut_at_the_horizon_beside_the_simulation():
    """A plan of 2.5 s on a 2 s horizon is scored on [t0, t0 + 2], the state at t0 + 2 interpolated."""
    from minilink.control import lqr as lqr_design
    from minilink.planning.evaluation import evaluate_trajectory

    problem = judged_move()
    plan = hand_plan(problem)
    law = lqr_design(problem.sys, np.eye(2), 0.1 * np.eye(1))
    comparison = problem.compare(Law=law, Plan=plan, dt=0.05, backend="numpy")
    table = str(comparison)

    # The plan scored on its first 2 s, the state at t = 2 a sample of the plan
    p = plan.trajectory
    kept = p.t <= 2.0 + 1e-12
    cut = evaluate_trajectory(
        problem, Trajectory(p.t[kept], p.x[:, kept], p.u[:, kept])
    )
    # A framed panel: the title between two rules, a closing rule, as wide as the table
    lines = table.splitlines()
    assert lines[1] == "Comparison, DoubleIntegrator, horizon=2"
    assert lines[0] == lines[2] == lines[-1] == "=" * max(map(len, lines))
    titles = [half.strip() for half in lines[3].split("│")]
    assert titles == ["", "nominal trajectory", "simulation"]
    assert lines[4].split("│")[2].split() == ["J", "goal", "constraints"]
    plan_half, run_half = halves_of(table, "Plan")
    assert plan_half.split() == [f"{float(cut.J[0]):.4g}", "missed", "ok"]
    assert len(run_half.split()) == 3

    # The law has no nominal trajectory; its simulation is the judge's
    plan_half, run_half = halves_of(table, "Law")
    assert plan_half == "-"
    assert run_half.startswith(f"{float(comparison.evaluations['Law'].J[0]):.4g}")

    # The records stay on the solutions, out of the table
    assert "given" not in table and "written by hand" not in table


def test_a_plan_that_starts_after_the_deadline_says_so_and_the_table_prints():
    """A plan beginning at t0 + T or later has nothing on the horizon: its plan half says so, its run is still judged."""

    problem = judged_move()
    late = hand_plan(judged_move(t0=5.0))
    table = str(problem.compare(Plan=late, dt=0.05))

    plan_half, run_half = halves_of(table, "Plan")
    assert plan_half == "starts after the deadline"
    assert len(run_half.split()) == 3


def test_the_table_reads_several_draws_an_evaluation_and_a_diverged_run():
    """Several draws: the criterion heads J, goal and constraints are counts; an Evaluation entry has no nominal trajectory; a run not finite reads diverged."""
    from dataclasses import replace

    from minilink.control import lqr as lqr_design
    from minilink.planning.evaluation import evaluate_trajectory

    # Several draws of the start
    problem = judged_move(x0=Uniform([0.8, -0.2], [1.2, 0.2]))
    law = lqr_design(problem.sys, np.eye(2), 0.1 * np.eye(1))
    comparison = problem.compare(Law=law, dt=0.05, n_trials=5, backend="numpy")
    table = str(comparison)
    assert table.splitlines()[1].endswith("criterion=expectation, 5 draws")
    header = table.splitlines()[4].split("│")[2].split()
    assert header == ["E[J]", "σ(J)", "max", "J", "goal", "constraints"]
    _, run_half = halves_of(table, "Law")
    evaluation = comparison.evaluations["Law"]
    statistics = [evaluation.mean, evaluation.std, evaluation.worst]
    assert run_half.split() == [
        *(f"{float(value):.4g}" for value in statistics),
        f"{int(np.sum(evaluation.reached))}/5",
        f"{int(np.sum(~evaluation.failed))}/5",
    ]

    # Another criterion comes first, each statistic once
    for criterion, labels in (
        (("cvar", 0.2), ["CVaR_0.2(J)", "E[J]", "σ(J)", "max", "J"]),
        ("worst_case", ["max", "J", "E[J]", "σ(J)"]),
    ):
        judged = problem.replace(criterion=criterion)
        table = str(judged.compare(Law=law, dt=0.05, n_trials=5, backend="numpy"))
        header = table.splitlines()[4].split("│")[2].split()
        assert header == [*labels, "goal", "constraints"]

    # A run not finite, given as an evaluation that keeps no run
    t = np.linspace(0.0, 2.0, 21)
    x = np.zeros((2, t.size))
    x[0, 5:] = np.nan
    diverged = evaluate_trajectory(
        judged_move(), Trajectory(t, x, np.zeros((1, t.size)))
    )
    mixed = judged_move().compare(
        Law=law, Diverged=replace(diverged, trajectories=None), dt=0.05
    )
    plan_half, run_half = halves_of(str(mixed), "Diverged")
    assert plan_half == "-"
    assert run_half.split()[1:] == ["missed", "diverged"]


def test_the_plan_is_scored_on_the_judged_problem_whatever_the_entries_order():
    """The judged problem scores the plan and marks the figure, not the first entry's own."""
    from minilink.control import lqr as lqr_design
    from minilink.planning.evaluation import evaluate_trajectory

    own = judged_move(horizon=2.5, radius=1.0)
    judged = judged_move(t0=1.0, horizon=2.0)
    plan = hand_plan(own)
    law = lqr_design(judged.sys, np.eye(2), 0.1 * np.eye(1))

    for entries in ({"Plan": plan, "Law": law}, {"Law": law, "Plan": plan}):
        comparison = judged.compare(**entries, dt=0.05, backend="numpy")
        assert comparison.problem is judged

        # Scored on the judged problem, whole: the plan's [0, 2.5] ends before the judged
        # deadline t0 + T = 3; it misses the small goal
        expected = evaluate_trajectory(judged, plan.trajectory)
        plan_half, _ = halves_of(str(comparison), "Plan")
        assert plan_half.split()[:2] == [f"{float(expected.J[0]):.4g}", "missed"]

        # Both figures' horizon is the judged t0 + T on every row
        axes = [
            *comparison.plot_nominal_trajectory(show=False).axes,
            *comparison.plot_simulated_trajectory(show=False).axes,
        ]
        for ax in axes:
            verticals = [
                line.get_xdata()[0]
                for line in ax.get_lines()
                if line.get_linestyle() == ":"
                and line.get_xdata()[0] == line.get_xdata()[-1]
            ]
            assert verticals == [3.0]


def test_the_figures_marks_follow_each_rows_signal():
    """The goal's extent on the x rows at t0 + T, the input limits on the u rows, the horizon on every row."""
    from minilink.control import lqr as lqr_design
    from minilink.planning.comparison import GOAL_COLOR, LIMIT_COLOR

    problem = judged_move(t0=1.0)
    law = lqr_design(problem.sys, np.eye(2), 0.1 * np.eye(1))
    comparison = problem.compare(Law=law, Plan=hand_plan(problem), dt=0.05)

    def marks(ax, color):
        return [
            (tuple(line.get_xdata()), tuple(line.get_ydata()))
            for line in ax.get_lines()
            if line.get_color() == color
        ]

    # On the input row alone: the two limits and the horizon, no goal
    (u_row,) = [comparison.plot_simulated_trajectory(signals=("u",), show=False).axes]
    assert marks(u_row, GOAL_COLOR) == []
    limits = [ys for xs, ys in marks(u_row, LIMIT_COLOR) if ys[0] == ys[-1]]
    assert sorted(ys[0] for ys in limits) == [-2.0, 2.0]

    # x rows: the goal's extent at t0 + T = 3, the ball of radius 0.2; the u row: no
    # goal; on both figures
    for plot in (
        comparison.plot_nominal_trajectory,
        comparison.plot_simulated_trajectory,
    ):
        axes = plot(show=False).axes
        for k in range(2):
            assert marks(axes[k], GOAL_COLOR) == [((3.0, 3.0), (-0.2, 0.2))]
        assert marks(axes[2], GOAL_COLOR) == []


# --- the controller is the block handed out; the function is the compiled face's ---


@pytest.mark.parametrize("make", ["dp", "lqr"])
def test_the_planner_mirrors_its_latest_solution(make, monkeypatch):
    import matplotlib.pyplot as plt

    from minilink import LQRPlanner

    problem = move_problem().replace(horizon=np.inf)
    if make == "dp":
        planner = DynamicProgrammingPlanner(
            problem, x_grid=(11, 11), u_grid=(5,), dt=0.2
        )
    else:
        planner = LQRPlanner(problem)
    x = np.array([0.4, -0.3])

    # Before a solve, the mirrors refuse
    with pytest.raises(ValueError, match="No solution"):
        planner.controller  # noqa: B018

    # After it, each reads the latest solution
    solution = planner.solve()
    assert planner.controller is planner.last_solution.controller
    assert planner.cost_to_go(x) == float(solution.cost_to_go(x))
    assert isinstance(planner.cost_to_go(x), float)
    with pytest.raises(AttributeError):
        planner.controller = None

    # The views carry the solution's words; the retired ones are gone
    assert callable(planner.plot_trajectory) and callable(planner.animate)
    retired = (
        "plot_solution",
        "animate_solution",
        "get_controller",
        "value_at",
        "policy",
        "nominal_trajectory",
        "holds_policy",
    )
    for name in retired:
        assert not hasattr(planner, name)
    planner.plot_trajectory(dt=0.05, show=False)
    planner.plot_cost(show=False)
    plt.close("all")

    # The views run the law on the planner's own dt, the step of its evidence
    given = []
    monkeypatch.setattr(
        PlanningSolution, "plot_cost", lambda self, **kwargs: given.append(kwargs)
    )
    planner.plot_cost(show=False)
    planner.plot_cost(dt=0.01)
    assert planner.dt is not None
    assert given == [
        {
            "dt": planner.dt,
            "figsize": None,
            "renderer": "matplotlib",
            "show": False,
            "ax": None,
        },
        {
            "dt": 0.01,
            "figsize": None,
            "renderer": "matplotlib",
            "show": True,
            "ax": None,
        },
    ]


def test_the_3d_cost_to_go_draws_the_surface_alone():
    """is_3d draws one figure, the surface: on the grid's nodes and on a sampled field."""
    import matplotlib.pyplot as plt

    problem, vi, lqr = solved_pendulum()
    for solution in (vi, lqr):
        plt.close("all")
        drawn = solution.plot_cost_to_go(is_3d=True, show=False)
        assert [panel.is_3d for panel in drawn.spec.panels] == [True]
        assert plt.get_fignums() == [drawn.figure.number]
    plt.close("all")


def test_the_planning_plots_overlay_a_run_and_refuse_what_they_cannot_draw():
    problem, vi, lqr = solved_pendulum()
    loop = lqr.controller @ problem.sys
    traj = loop.compute_trajectory(tf=1.0, verbose=False).of("plant")
    for solution in (vi, lqr):
        drawn = solution.plot_cost_to_go(trajectory=traj, show=False)
        assert any(line.get_label() == "trajectory" for line in drawn.axes.get_lines())
        drawn = solution.plot_control_law(trajectory=traj, show=False)
        assert any(line.get_label() == "trajectory" for line in drawn.axes.get_lines())
        with pytest.raises(ValueError, match="cannot be used together"):
            solution.plot_cost_to_go(is_3d=True, trajectory=traj, show=False)
    with pytest.raises(ValueError, match="anchor"):
        lqr.plot_control_law(anchor=[np.pi, 0.0], show=False)
    assert vi.plot_control_law(anchor=[np.pi, 0.0], show=False).figure is not None


# --- the solution's params: the planner's complete tree, solved again ---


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


def test_an_unknown_number_is_refused_with_the_known_ones():
    vi = DynamicProgrammingPlanner(regulation(), max_iterations=30, **GRID)
    with pytest.raises(ValueError, match="its numbers are"):
        vi.solve(params={"method": {"learning_rate": 0.1}})


WORKFLOW = {"verbose", "callback", "live_plot", "record_history", "history_stride"}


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


@pytest.mark.jax
def test_the_learning_curve_draws_on_plotly():
    pytest.importorskip("plotly")
    planner = small_rl_planner(batch_size=16)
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
