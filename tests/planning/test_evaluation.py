"""Scores of a closed loop, its trials and its gradients."""

import numpy as np
import pytest

from minilink import (
    PID,
    Pendulum,
    PlanningProblem,
    QuadraticCost,
    Simulator,
    WhiteNoise,
    closed_loop,
)
from minilink.analysis import linearize_matrices, poles
from minilink.blocks import MLP
from minilink.control import ModelPredictiveController
from minilink.core.backends import configure_jax
from minilink.core.costs import CostFunction
from minilink.core.distributions import Gaussian, Particles, Uniform
from minilink.core.sets import BallSet, BoxSet
from minilink.core.trajectory import Trajectory
from minilink.planning import TrajectoryOptimizationPlanner
from minilink.planning.dynamic_programming.dp import DynamicProgrammingPlanner
from minilink.planning.evaluation import reduce_criterion
from tests.helpers import edited

UPRIGHT = {"r": np.array([np.pi])}


def upright(pe):
    """The evaluator's tree with the reference upright: the complete tree a verb takes."""
    return edited(pe.params, UPRIGHT)


def plant():
    return Pendulum()


def upright_problem(**fields):
    sys = plant()
    cost = QuadraticCost.from_system(
        sys, x_bar=np.array([np.pi, 0.0]), R=0.01 * np.eye(1)
    )
    fields.setdefault("horizon", 2.0)
    fields.setdefault("U", BoxSet([-50.0], [50.0]))
    return PlanningProblem(sys, cost=cost, **fields)


def pid():
    return PID(Kp=40.0, Ki=1.0, Kd=8.0)


# --- the run: the loop's trajectory, its signals and the plant's role ---


@pytest.mark.jax
def test_the_fixed_step_run_matches_the_adaptive_simulator():
    problem = upright_problem()
    pe = problem.compile(pid(), dt=0.001, backend="jax")
    traj = pe.trajectory(upright(pe))

    loop = pe.loop
    loop.inputs["r"].nominal_value = np.array([np.pi])
    sim = Simulator(loop, tf=2.0, solver="scipy")
    sim.solver_backend_options.update(rtol=1e-10, atol=1e-10)
    reference = sim.solve()
    assert np.allclose(traj.x[:, -1], reference.x[:, -1], rtol=1e-5, atol=1e-6)


# --- the score: one formula for every run ---


# --- the draws: one run, or n_trials from one key ---


def stochastic_problem(**fields):
    sys = plant()
    cost = QuadraticCost.from_system(sys)
    return PlanningProblem(
        sys=sys,
        cost=cost,
        horizon=1.0,
        U=BoxSet([-50.0], [50.0]),
        x0=Gaussian(mean=np.array([0.5, 0.0]), std=np.array([0.1, 0.1])),
        distributions={"plant": {"m": Uniform(np.array([0.9]), np.array([1.1]))}},
        **fields,
    )


# --- the gradient and the program ---


def test_the_program_holds_its_start_and_reads_its_z_back():
    problem = upright_problem()
    controller = pid()
    program = problem.program(
        controller, ["controller.Kp", "x0"], dt=0.01, backend="numpy"
    )
    assert program.z0.tolist() == [40.0, 0.0, 0.0]

    # The run's whole tree at z, the leaves not tuned as they are
    tuned = program.unpack(np.array([3.0, 0.1, 0.2]))
    assert tuned["controller"]["Kp"].tolist() == [3.0]
    assert tuned["x0"].tolist() == [0.1, 0.2]
    assert tuned["controller"]["Kd"].tolist() == [8.0]

    # An entry is its subsystem's own params: it assigns back, and the tree runs
    controller.params = tuned["controller"]
    assert controller.params["Kp"] == 3.0 and "x0" not in controller.params
    J = problem.compile(controller, dt=0.01, backend="numpy")
    np.testing.assert_allclose(J(tuned), program.J(np.array([3.0, 0.1, 0.2])))
    assert J.trajectory(tuned).x.shape == (4, 201)

    with pytest.raises(KeyError, match="names no number"):
        problem.program(pid(), ["controller.K"], dt=0.01, backend="numpy")


def test_the_read_back_of_a_program_over_draws_is_the_tree_of_one_run():
    from minilink.optimization.mathematical_program import MathematicalProgram

    problem = stochastic_problem()
    wrt = ["controller.Kp", "controller.Kd"]
    program = problem.program(pid(), wrt, dt=0.01, backend="numpy", n_trials=4, key=2)
    J = problem.compile(pid(), dt=0.01, backend="numpy")

    # The problem's verb is the compiled loop's program at its realized draws
    held = J.program(wrt, params=J.realize(2, 4))
    np.testing.assert_array_equal(program.J(program.z0), held.J(held.z0))
    np.testing.assert_array_equal(program.J(program.z0), J(J.realize(2, 4)))

    # The read-back is one run's tree: the drawn leaves at the compile's numbers
    tuned = program.unpack(np.array([30.0, 5.0]))
    assert tuned["x0"].shape == (2,) and np.shape(tuned["plant"]["m"]) == ()
    assert tuned["controller"]["Kp"].tolist() == [30.0]
    assert J.trajectory(tuned).x.shape[1] == 101

    # A number a law draws is not tuned, and a program written by hand reads its own z
    with pytest.raises(ValueError, match="'plant.m' is drawn by the law"):
        problem.program(pid(), ["plant.m"], dt=0.01, backend="numpy", n_trials=4)
    with pytest.raises(ValueError, match="no read-back"):
        MathematicalProgram(n_z=1, J=lambda z: z @ z).unpack(np.zeros(1))


@pytest.mark.jax
def test_the_program_reads_the_same_objective_and_the_declared_rows():
    problem = upright_problem(Xf=BallSet(center=[np.pi, 0.0], radius=0.5))
    pe = problem.compile(pid(), dt=0.01, backend="jax")
    wrt = ["controller.Kp", "controller.Kd"]

    program = pe.program(wrt, bounds={"controller.Kp": (0.0, None)}, params=upright(pe))
    z0 = program.z0

    assert program.n_z == 2 and program.backend == "jax"
    assert program.lower.tolist() == [0.0, -np.inf]
    assert program.metadata["rows"] == ["feasibility_margin", "reachability_margin"]
    assert float(program.J(z0)) == pytest.approx(
        float(pe.evaluate(upright(pe)).objective)
    )
    assert np.asarray(program.g(z0)).shape == (2,)
    assert np.asarray(program.grad_J(z0)).shape == (2,)


def test_a_stochastic_program_refuses_x0_in_wrt():
    pe = stochastic_problem().compile(pid(), dt=0.01, backend="numpy")
    with pytest.raises(ValueError, match="x0"):
        pe.program(["controller.Kp", "x0"], params=pe.realize(0, 4))


# --- the loop: what the evaluator accepts ---


# --- a trajectory you already hold ---


def test_evaluate_trajectory_scores_the_plant_run_of_a_loop_or_a_logged_run():
    from minilink.planning.evaluation import evaluate_trajectory

    problem = upright_problem()
    pe = problem.compile(pid(), dt=0.01, backend="numpy")
    traj = pe.trajectory(upright(pe))
    report = pe.evaluate(upright(pe))

    # The loop's run carries its running cost: the evaluator's score, to the bit
    np.testing.assert_array_equal(evaluate_trajectory(problem, traj).J, report.J)

    # The plant's run alone is a logged run: the trapezoid on its samples, close
    logged = evaluate_trajectory(problem, traj.of("plant")).J
    np.testing.assert_allclose(logged, report.J, rtol=2e-3)
    assert not np.array_equal(logged, report.J)

    # Signals without a role, or the wrong sizes, are refused
    with pytest.raises(ValueError, match="role"):
        evaluate_trajectory(
            problem, Trajectory(traj.t, traj.x, traj.u, signals={"s": traj.u})
        )
    with pytest.raises(ValueError, match="plant's"):
        evaluate_trajectory(problem, Trajectory(traj.t, traj.x, traj.u))

    # A plan that carries its own cost signals is scored by the line the refusal names
    plan = traj.of("plant").with_cost(problem.cost)
    with pytest.raises(ValueError, match=r"Trajectory\(traj.t, traj.x, traj.u\)"):
        evaluate_trajectory(problem, plan)
    bare = evaluate_trajectory(problem, Trajectory(plan.t, plan.x, plan.u)).J
    np.testing.assert_array_equal(bare, logged)


# --- the problem's parameters: a live view of the parts, and leaves of the run ---


def test_the_problems_params_are_a_live_view_whose_writes_reach_the_parts():
    problem = upright_problem(discount_rate=0.0)
    sys, cost = problem.sys, problem.cost
    view = problem.params
    assert view["plant"] is sys.params and view["cost"] is cost.params
    # The start's singleton X0 is not a second entry: its point is x0
    assert set(view) == {
        "plant",
        "cost",
        "X",
        "U",
        "x0",
        "t0",
        "discount_rate",
    }

    # In place, and by assignment: the parts change
    problem.params["cost"]["R"][0, 0] = 2.0
    assert cost.R[0, 0] == 2.0
    problem.params = edited(problem.params, {"plant": {"m": 3.0}, "discount_rate": 0.5})
    assert sys.params["m"] == 3.0 and problem.discount_rate == 0.5
    problem.params = edited(problem.params, {"x0": [0.2, 0.0]})
    assert problem.x0.tolist() == [0.2, 0.0] and problem.X0.point.tolist() == [
        0.2,
        0.0,
    ]

    with pytest.raises(ValueError, match="unknown problem role"):
        problem.params = {"gains": {}}
    # A set is a value: its numbers move it, a new set in the role
    problem.params = edited(
        problem.params, {"U": {"lower": np.array([-2.0]), "upper": np.array([2.0])}}
    )
    assert problem.U.box.upper.tolist() == [2.0]


def test_the_recorded_plant_command_is_the_reconstructed_signal():
    pe = upright_problem().compile(pid(), dt=0.01, backend="numpy")
    traj = pe.trajectory(upright(pe))

    loop = pe.loop
    loop.inputs["r"].nominal_value = np.array([np.pi])
    rebuilt = loop.reconstruct_internal_signals(traj)
    np.testing.assert_allclose(
        traj.signals["plant:u"], rebuilt.signals["controller:u"], atol=1e-12
    )


def test_a_problem_realizes_its_draws_from_one_key():
    problem = stochastic_problem()
    tree = problem.realize(0, 5)
    assert tree["x0"].shape == (5, 2) and tree["plant"]["m"].shape == (5,)
    again = problem.realize(0, 5)
    np.testing.assert_array_equal(tree["x0"], again["x0"])  # one key
    assert np.all((tree["plant"]["m"] >= 0.9) & (tree["plant"]["m"] <= 1.1))
    assert problem.drawn_paths() == [("x0",), ("plant", "m")]

    # A deterministic problem has one realization: its start, the shared numbers
    deterministic = upright_problem()
    one = deterministic.realize()
    assert one["x0"].shape == (1, 2) and one["plant"] is deterministic.sys.params
    with pytest.raises(ValueError, match="one realization"):
        upright_problem().realize(0, 3)


def noisy_loop(seed=3):
    noise = WhiteNoise(1, psd=0.5, sample_period=0.01, seed=seed)
    return closed_loop(PID(Kp=20.0, Ki=1.0, Kd=4.0), plant(), disturbance=noise)


def point_start_problem():
    sys = plant()
    return PlanningProblem(
        sys=sys,
        cost=QuadraticCost.from_system(sys),
        horizon=1.0,
        x0=Gaussian(mean=np.array([0.5, 0.0]), std=np.array([0.0, 0.0])),
    )


def test_each_trial_realizes_the_noise_blocks_of_the_loop():
    pe = point_start_problem().compile(noisy_loop(), dt=0.01, backend="numpy")
    report = pe.evaluate(pe.realize(1, 3))

    # One start for all, a noise realization per trial
    np.testing.assert_array_equal(report.x0, np.tile([0.5, 0.0], (3, 1)))
    assert len(np.unique(report.J)) == 3

    # One key, the same trials; another key, other trials
    np.testing.assert_array_equal(pe.evaluate(pe.realize(1, 3)).J, report.J)
    assert not np.allclose(pe.evaluate(pe.realize(2, 3)).J, report.J)

    # One trial is trial 0, in the evaluation and in the trajectory
    np.testing.assert_array_equal(pe.evaluate(pe.realize(1, 1)).J, report.J[:1])
    np.testing.assert_array_equal(
        pe.trajectory(pe.realize(1, 1)).x,
        pe.evaluate(pe.realize(1, 1), trajectories=True).trajectories[0].x,
    )
    with pytest.raises(ValueError, match="a trajectory is that of one trial"):
        pe.trajectory(pe.realize(1, 3))
    with pytest.raises(TypeError, match="integer key"):
        pe.realize(np.random.default_rng(1), 3)


def test_the_cvar_counts_the_worst_fraction_without_rounding_up():
    J = np.arange(100.0)
    assert reduce_criterion(J, ("cvar", 0.07)) == np.mean(J[-7:])


def test_a_disturbance_source_runs_in_the_evaluated_loop_with_a_seed_per_trial():
    from minilink import NoisyPendulum

    sys = NoisyPendulum()
    problem = PlanningProblem(
        sys,
        cost=QuadraticCost.from_system(sys),
        x0=Uniform([-0.1, -0.1], [0.1, 0.1]),
        horizon=1.0,
        disturbances={"d": WhiteNoise(1, psd=1.0, sample_period=0.05)},
    )
    pe = problem.compile(PID(Kp=5.0, Kd=1.0), dt=0.05, backend="numpy")
    assert "disturbance" in pe.loop.subsystems  # closed_loop's name for d's source
    assert pe.params["disturbance"]["psd"].shape == (1,)

    # Each trial its own seed, named by the port: the same trial without the
    # noise scores differently, and the seeds are the tree's leaves
    tree = problem.realize(1, 3)
    seeds = tree["disturbance"]["seed"]
    assert seeds.shape == (3,) and len(set(seeds)) == 3
    quiet = problem.replace(disturbances={}).compile(PID(Kp=5.0, Kd=1.0), dt=0.05)
    assert not np.allclose(
        pe.evaluate(pe.realize(1, 3)).J, quiet.evaluate(quiet.realize(1, 3)).J
    )

    # A disturbance is a source block: a bare law is refused, naming the fix
    with pytest.raises(TypeError, match="WhiteNoise"):
        PlanningProblem(sys, disturbances={"d": Gaussian([0.0], [1.0])})


def swing_up_plan():
    """The pendulum swing-up's RRT plan (seed 0): a held open-loop plan that reaches the goal."""
    from minilink.planning.search.rrt import RRTPlanner

    sys = Pendulum()
    cost = QuadraticCost.from_system(sys, Q=np.eye(2), R=np.eye(1))
    problem = PlanningProblem(
        sys,
        x0=[0.0, 0.0],
        cost=cost,
        horizon=10.0,
        X=sys.state.box,
        U=sys.input_box,
        Xf=BallSet([np.pi, 0.0], 0.3),
    )

    return problem, RRTPlanner(problem, seed=0).solve()


def test_a_plan_is_scored_over_the_problems_horizon():
    """Ruling 23b: one judge, the problem's horizon; the plan's last input held after it ends."""
    problem, solution = swing_up_plan()
    plan = solution.trajectory
    dt = float(np.median(np.diff(plan.t)))
    assert plan.tf < problem.horizon

    # The solution carries the path's median step; its evaluation is its
    # controller's, on the loop's automatic step
    assert solution.dt == dt
    scored = problem.evaluate(solution, backend="numpy")
    report = problem.evaluate(solution.controller, backend="numpy")

    np.testing.assert_array_equal(scored.J, report.J)
    assert solution.record.success and not bool(scored.reached[0])


@pytest.mark.jax
def test_a_held_plan_scores_alike_on_jax():
    pytest.importorskip("jax")
    problem, solution = swing_up_plan()
    plan = solution.trajectory
    over_plan = problem.replace(horizon=float(plan.tf))
    dt = float(np.median(np.diff(plan.t)))

    reports = [
        over_plan.evaluate(solution.controller, dt=dt, backend=backend)
        for backend in ("numpy", "jax")
    ]

    np.testing.assert_allclose(reports[1].J, reports[0].J, rtol=1e-10)
    assert bool(reports[1].reached[0])


# --- the problem's laws, sources and starts: the seam review's cases ---


def two_noise_source():
    from minilink.blocks.routing import Sum
    from minilink.core.diagram import DiagramSystem

    source = DiagramSystem()
    source.add_subsystem(WhiteNoise(1, psd=1.0, sample_period=0.05, seed=1), "w1")
    source.add_subsystem(WhiteNoise(1, psd=0.5, sample_period=0.05, seed=2), "w2")
    source.add_subsystem(Sum(signs=(1.0, 1.0)), "sum")
    source.connect("w1", "y", "sum", "in0")
    source.connect("w2", "y", "sum", "in1")
    source.connect_new_output_port("sum", "y", "y")
    return source


def test_a_diagram_source_draws_a_seed_per_noise_block_per_trial():
    from minilink import NoisyPendulum

    sys = NoisyPendulum()
    problem = PlanningProblem(
        sys,
        cost=QuadraticCost.from_system(sys),
        x0=[0.1, 0.0],
        horizon=1.0,
        disturbances={"d": two_noise_source()},
    )
    assert problem.drawn_paths() == [
        ("x0",),
        ("disturbance", "w1", "seed"),
        ("disturbance", "w2", "seed"),
    ]
    tree = problem.realize(1, 3)
    w1, w2 = tree["disturbance"]["w1"]["seed"], tree["disturbance"]["w2"]["seed"]
    assert w1.shape == w2.shape == (3,) and not np.array_equal(w1, w2)

    report = problem.evaluate(PID(Kp=5.0, Kd=1.0), dt=0.05, n_trials=3, key=1)
    assert len(np.unique(report.J)) == 3


def test_a_start_set_that_cannot_draw_is_refused():
    with pytest.raises(ValueError, match="cannot draw a start"):
        start = BallSet(np.zeros(2), 1.0) & BoxSet(-np.ones(2), np.ones(2))
        PlanningProblem(plant(), x0=start, horizon=1.0)


def test_the_failure_cost_follows_the_evaluations_discount_rate():
    from minilink import Pendulum, PlanningProblem, QuadraticCost, StateFeedback

    plant = Pendulum()
    cost = QuadraticCost.from_system(plant)
    problem = PlanningProblem(
        plant,
        cost=cost,
        horizon=2.0,
        x0=np.array([0.5, 0.0]),
        U=plant.input_box,
        penalize_failure=True,
    )
    pe = problem.compile(StateFeedback(np.array([[2.0, 0.5]])), dt=0.05)
    cost_own, _ = pe.failure_cost_and_bound(pe.params)
    cost_fast, _ = pe.failure_cost_and_bound({**pe.params, "discount_rate": 2.0})
    assert cost_fast == pytest.approx(problem.cost_bound(2.0, discount_rate=2.0))
    assert cost_fast < cost_own


def test_a_run_made_with_record_none_is_refused_by_name_when_scored():
    from minilink.planning.evaluation import evaluate_trajectory

    problem = upright_problem()
    loop = pid() @ problem.sys
    bare = loop.compute_trajectory(tf=0.5, dt=0.01, record=None)
    with pytest.raises(ValueError, match="record=\\('plant:u',\\)"):
        evaluate_trajectory(problem, bare)

    # The default run records the plant's input: it scores as it is
    recorded = loop.compute_trajectory(tf=0.5, dt=0.01)
    assert np.isfinite(evaluate_trajectory(problem, recorded).J).all()


def test_a_swept_cost_number_is_refused_when_the_failure_is_charged():
    pe = upright_problem().compile(pid(), dt=0.01, backend="numpy")
    sweep = upright(pe)
    sweep["cost"]["R"] = np.stack([0.01 * np.eye(1), 0.1 * np.eye(1)])
    each = [edited(upright(pe), {"cost": {"R": R}}) for R in sweep["cost"]["R"]]

    # With no failure charged, a sweep of a weight is the runs one at a time
    np.testing.assert_allclose(pe.evaluate(sweep).J, [pe(p) for p in each], rtol=1e-12)

    # The failure cost is the cost's bound at each weight: one call per value
    charged = upright_problem(penalize_failure=True).compile(
        pid(), dt=0.01, backend="numpy"
    )
    with pytest.raises(ValueError, match="one value per trial"):
        charged.evaluate(sweep)


def pendulum():
    plant = Pendulum()
    plant.state.lower = np.array([-2 * np.pi, -10.0])
    plant.state.upper = np.array([2 * np.pi, 10.0])
    return plant


def quadratic(plant):
    return QuadraticCost.from_system(plant, Q=np.eye(2), R=np.eye(1))


# --- cost horizon and discount, problem exit rule ---


def test_horizon_is_the_problem_tf_and_the_cost_only_discounts():
    plant = pendulum()
    cost = quadratic(plant)
    assert (
        PlanningProblem(plant, cost=cost, horizon=5.0, U=plant.input_box).horizon_kind()
        == "finite"
    )
    assert (
        PlanningProblem(
            plant, cost=cost, horizon=np.inf, U=plant.input_box
        ).horizon_kind()
        == "infinite"
    )
    assert (
        PlanningProblem(plant, cost=cost, U=plant.input_box).horizon_kind()
        == "infinite"
    )
    assert not hasattr(CostFunction, "horizon")  # one owner: the problem's tf

    # The discount has one owner too: the problem
    discounted = PlanningProblem(plant, cost=cost, horizon=np.inf, discount_rate=0.5)
    np.testing.assert_allclose(discounted.discount_factor(0.1), np.exp(-0.05))
    assert PlanningProblem(plant, cost=cost).discount_factor(0.1) == 1.0
    assert not hasattr(CostFunction, "discount_rate")
    with pytest.raises(ValueError, match="discount_rate"):
        PlanningProblem(plant, cost=cost, discount_rate=-1.0)


def test_problem_exit_rule_and_penalty():
    plant = pendulum()
    problem = PlanningProblem(
        plant, cost=quadratic(plant), horizon=np.inf, U=plant.input_box
    )
    assert problem.penalize_failure is False and problem.failure_cost is None
    assert problem.X.contains(np.array([1e9, -1e9]))  # unconstrained by default
    assert problem.horizon_kind() == "infinite"

    scalar = PlanningProblem(
        plant, horizon=2.0, penalize_failure=True, failure_cost=50, U=plant.input_box
    )
    assert scalar.failure_cost == 50.0
    assert scalar.failure_cost_at() == 50.0
    assert scalar.horizon_kind() == "finite"

    # The switch a bool, the cost a number (None: the bound); anything else is refused
    assert PlanningProblem(plant, penalize_failure=True).failure_cost is None
    for refused in (lambda x, t: 1.0, True, "big"):
        with pytest.raises(TypeError, match="failure_cost"):
            PlanningProblem(plant, failure_cost=refused)
    with pytest.raises(TypeError, match="penalize_failure"):
        PlanningProblem(plant, penalize_failure=50.0)


def test_the_cost_bound_integrates_the_cost_maximum_over_the_horizon():
    plant = pendulum()  # state box ±2π × ±10, input box the plant's ±5
    cost = QuadraticCost.from_system(plant, Q=np.eye(2), R=np.eye(1), S=np.eye(2))
    g_max = (2 * np.pi) ** 2 + 10.0**2 + 5.0**2
    h_max = (2 * np.pi) ** 2 + 10.0**2

    # Finite horizon: g_max T + h_max
    finite = PlanningProblem(
        plant, cost=cost, horizon=2.0, X=plant.state.box, U=plant.input_box
    )
    assert finite.cost_bound() == pytest.approx(2.0 * g_max + h_max)
    assert finite.failure_cost_at() == pytest.approx(2.0 * g_max + h_max)

    # Discounted infinite horizon: g_max / ρ, no h
    discounted = PlanningProblem(
        plant,
        cost=cost,
        horizon=np.inf,
        X=plant.state.box,
        U=plant.input_box,
        discount_rate=0.5,
    )
    assert discounted.cost_bound() == pytest.approx(g_max / 0.5)

    # Undiscounted infinite horizon: no bound, 1e6 announced
    undiscounted = PlanningProblem(plant, cost=cost, horizon=np.inf, U=plant.input_box)
    with pytest.warns(UserWarning, match="failure_cost"):
        assert undiscounted.cost_bound() == 1.0e6


# --- distributions and the stochastic problem ---


def test_stochastic_problem_is_a_planning_problem_with_a_nominal_bridge():
    plant = pendulum()
    problem = PlanningProblem(
        plant,
        cost=quadratic(plant),
        horizon=np.inf,
        x0=Uniform([-np.pi, -1.0], [np.pi, 1.0]),
        distributions={"plant": {"m": Uniform([0.8], [1.2])}},
        penalize_failure=True,
        failure_cost=100.0,
        U=plant.input_box,
    )
    assert isinstance(problem, PlanningProblem)
    np.testing.assert_allclose(problem.x0, [0.0, 0.0])
    assert problem.X0.contains(np.array([1.0, 0.5]))  # the support of the draw
    assert problem.sample_x0(0, n=4).shape == (4, 2)
    assert set(problem.sample_params(0)["plant"]) == {"m"}
    assert problem.is_stochastic
    assert isinstance(problem.distributions["plant"]["m"], Uniform)
    assert problem.params["plant"]["m"] == plant.params["m"]  # numbers only

    nominal = problem.nominal()
    assert type(nominal) is PlanningProblem and not nominal.is_stochastic
    np.testing.assert_allclose(nominal.x0, [0.0, 0.0])
    assert nominal.failure_cost == 100.0 and nominal.penalize_failure

    with pytest.raises(ValueError):
        PlanningProblem(plant, x0=Gaussian([0.0], 1.0), U=plant.input_box)
    with pytest.raises(ValueError):
        PlanningProblem(
            plant,
            x0=Gaussian([0.0, 0.0], 1.0),
            distributions={"plant": {"nope": Uniform([0.0], [1.0])}},
            U=plant.input_box,
        )


# --- the shared scoring contract ---


def test_evaluate_trajectory_applies_the_discount_rate():
    from minilink.core.trajectory import Trajectory

    class Unit(CostFunction):
        def g(self, x, u, t=0.0, params=None):
            return 1.0

        def h(self, x, t=0.0, params=None):
            return 0.0

    t = np.linspace(0.0, 1.0, 101)
    traj = Trajectory(t=t, x=np.zeros((2, t.size)), u=np.zeros((1, t.size)))
    J = traj.with_cost(Unit(), discount_rate=1.0).signals["J"][0, -1]
    np.testing.assert_allclose(J, 1.0 - np.exp(-1.0), atol=1e-4)  # int_0^1 e^{-t} dt


def test_an_exiting_run_scores_alike_on_the_step_and_the_adaptive_solver():
    from minilink.control import StateFeedback

    plant = pendulum()
    problem = PlanningProblem(
        plant,
        cost=quadratic(plant),
        horizon=np.inf,
        X=plant.state.box,
        x0=Particles([[6.0, 5.0]]),  # leaves θ ≤ 2π within 0.1 s
    )
    ctl = StateFeedback(K=[[0.0, 0.0]])
    settings = dict(dt=0.01, n_trials=1, episode_length=1.0, backend="numpy")
    step = problem.evaluate(ctl, **settings)
    adaptive = problem.evaluate(ctl, solver="scipy", **settings)
    assert step.failed[0] and adaptive.failed[0]
    assert np.isfinite(step.J[0])  # the switch off: the plain cost, failure reported
    np.testing.assert_allclose(adaptive.J, step.J, rtol=1e-3)


@pytest.mark.jax
def test_the_default_backend_falls_back_on_a_numpy_only_set_or_cost():
    """The JAX run traces X and the cost as well: a NumPy-only one keeps "auto" on NumPy."""
    from minilink.control import StateFeedback
    from minilink.core.backends import array_module
    from minilink.core.sets import Set
    from minilink.planning import ProblemEvaluator

    class NumpyBand(Set):
        """|z_i| <= r, the margin written with NumPy only."""

        params = {"r": 0.8}

        def margin(self, z, t=0.0, params=None):
            r = (self.params if params is None else params)["r"]

            return np.concatenate([np.asarray(z) + r, r - np.asarray(z)])

    class Band(Set):
        """The same band, written for both backends."""

        params = {"r": 0.8}

        def margin(self, z, t=0.0, params=None):
            r = (self.params if params is None else params)["r"]
            xp = array_module(z)

            return xp.concatenate([z + r, r - z])

    class NumpyEnergy(CostFunction):
        """g = x'x + u'u, written with NumPy only."""

        def g(self, x, u, t=0.0, params=None):
            return float(np.dot(x, x) + np.dot(u, u))

        def h(self, x, t=0.0, params=None):
            return 0.0

    plant = pendulum()
    law = StateFeedback(K=[[5.0, 1.0]])
    task = dict(
        horizon=1.0,
        x0=Uniform([-0.5, -0.5], [0.5, 0.5]),
        penalize_failure=True,
        failure_cost=5.0,
    )
    for X, cost in ((NumpyBand(), quadratic(plant)), (plant.state.box, NumpyEnergy())):
        problem = PlanningProblem(plant, cost=cost, X=X, **task)
        auto = ProblemEvaluator(problem, law, 0.1)
        assert auto.backend == "numpy"
        numpy = ProblemEvaluator(problem, law, 0.1, backend="numpy")
        np.testing.assert_array_equal(
            auto.evaluate(auto.realize(0, 3)).J, numpy.evaluate(numpy.realize(0, 3)).J
        )

    # the same band written with xp traces, and keeps the JAX backend
    problem = PlanningProblem(plant, cost=quadratic(plant), X=Band(), **task)
    assert ProblemEvaluator(problem, law, 0.1).backend == "jax"


def test_gymnasium_view_of_a_stochastic_problem():
    pytest.importorskip("gymnasium")
    from minilink.core.distributions import Particles
    from minilink.interfaces.gymnasium import Sys2Gym

    plant = pendulum()
    plant.inputs["u"].lower = np.array([-4.0])
    plant.inputs["u"].upper = np.array([4.0])
    problem = PlanningProblem(
        plant,
        cost=quadratic(plant),
        horizon=1.0,
        X=plant.state.box,
        x0=Particles([[0.3, 0.0], [-0.3, 0.0]]),
        penalize_failure=True,
        failure_cost=50.0,
        U=plant.input_box,
    )
    env = Sys2Gym.from_problem(problem, dt=0.05)
    starts = {
        tuple(np.round(np.asarray(env.reset(seed=s)[0], dtype=float), 3))
        for s in range(6)
    }
    assert starts <= {(0.3, 0.0), (-0.3, 0.0)} and len(starts) == 2
    # a charged exit: terminated, the failure_cost on the reward
    env.x = np.array([2 * np.pi - 0.01, 9.9])
    _, r, terminated, truncated, _ = env.step(np.array([4.0]))
    assert terminated and not truncated and r < -49.0
    # the horizon: terminated with h (= 0 here), not truncated
    env.reset(seed=0)
    for _ in range(20):
        _, r, terminated, truncated, _ = env.step(np.array([0.0]))
    assert terminated


# --- the Evaluation record, and open-loop policies in the loop ---


def test_the_evaluation_of_one_trajectory_prints_a_single_cost():
    from minilink.control import StateFeedback
    from minilink.planning import evaluate_trajectory

    plant = pendulum()
    problem = PlanningProblem(plant, cost=quadratic(plant), horizon=1.0)
    t = np.linspace(0.0, 1.0, 6)
    traj = Trajectory(t=t, x=np.vstack([0.1 * t, np.zeros(6)]), u=np.zeros((1, 6)))
    single = evaluate_trajectory(problem, traj)
    assert single.n_trials == 1 and single.trajectories[0] is traj
    assert str(single).startswith("J = ") and "runs" not in str(single)

    # a deterministic problem is one run for the evaluation as well
    law = StateFeedback(K=[[1.0, 0.5]], x_bar=[0.0, 0.0])
    report = problem.evaluate(law, dt=0.1, backend="numpy")
    assert report.n_trials == 1 and np.all(report.x0[0] == problem.x0)


def test_the_cost_bound_is_one_formula_read_by_the_judge_the_environment_and_value_iteration():
    from minilink.planning.environment import RolloutEnvironment

    plant = pendulum()
    cost = QuadraticCost.from_system(plant, Q=np.eye(2), R=np.eye(1), S=np.eye(2))
    problem = PlanningProblem(
        plant, cost=cost, horizon=2.0, X=plant.state.box, U=plant.input_box
    )
    dt = 0.1
    step_problem = problem.discretize(dt)
    env = RolloutEnvironment(problem, dt=dt, backend="numpy")
    vi = DynamicProgrammingPlanner(problem, x_grid=(5, 5), u_grid=(3,), dt=dt)

    # Undiscounted and finite: the integral g_max T and the sum g_max dt N agree
    bound = problem.cost_bound()
    np.testing.assert_allclose(
        [step_problem.cost_bound(), env.failure_cost, vi.out_of_bound_cost],
        bound,
        rtol=1e-12,
    )

    # A failure cost given: every tool charges it
    fixed = problem.replace(penalize_failure=True, failure_cost=7.0)
    assert fixed.discretize(dt).failure_cost_at() == 7.0
    assert RolloutEnvironment(fixed, dt=dt, backend="numpy").failure_cost == 7.0


def test_a_problem_without_a_cost_is_judged_on_its_sets_only():
    # A feasibility question: does the loop reach Xf from each start? Every run
    # costs 0, and the reached flags are those of the same problem with a cost
    from minilink import BallSet, lqr

    plant = pendulum()
    x_up = np.array([np.pi, 0.0])
    ctl = lqr(plant, Q=np.eye(2), R=np.eye(1), x_bar=x_up)
    starts = Uniform(x_up - [0.5, 1.0], x_up + [0.5, 1.0])
    problem = PlanningProblem(plant, x0=starts, Xf=BallSet(x_up, 0.05), horizon=8.0)

    judged = problem.evaluate(ctl, n_trials=50, backend="numpy")
    with_cost = problem.replace(cost=quadratic(plant)).evaluate(
        ctl, n_trials=50, backend="numpy"
    )

    np.testing.assert_array_equal(judged.raw_cost, 0.0)
    np.testing.assert_array_equal(judged.reached, with_cost.reached)
    assert problem.cost_bound() == 0.0

    # A failure is charged only the failure cost the problem is given
    charged = problem.replace(penalize_failure=True, failure_cost=7.0)
    J = charged.evaluate(ctl, n_trials=50, backend="numpy").J
    np.testing.assert_array_equal(J, np.where(judged.reached, 0.0, 7.0))


def double_loop():
    """The compiled double loop's evaluator: the MPC (period 0.1 s) around the network on the pendulum, scored over 1 s."""
    configure_jax(enable_x64=True)

    # The inner loop: u = MLP(x) on the pendulum, a free input d added to u
    plant = Pendulum()
    net = MLP(input_dim=2, output_dim=1, hidden=(4,), output_gain=0.1)
    inner = closed_loop(
        net.rename_ports(u="x"), plant, reference=False, disturbance=True
    )
    inner.inputs["d"].lower = np.array([-2.0])
    inner.inputs["d"].upper = np.array([2.0])

    # The outer loop: an MPC planning d by three gradient steps a tick, its setpoint r
    x0 = np.array([1.0, 0.0])
    cost = QuadraticCost.from_system(inner, Q=np.diag([1.0, 0.1]), R=0.01 * np.eye(1))
    plan = PlanningProblem(inner, cost=cost, x0=x0, horizon=0.3, U=inner.input_box)
    planner = TrajectoryOptimizationPlanner(
        plan,
        n_steps=3,
        transcription="single_shooting",
        backend="jax",
        method="gd",
        n_iterations=3,
        learning_rate=0.05,
    )
    mpc = ModelPredictiveController(planner, inputs={"x0": "y", "cost.x_bar": "r"})

    problem = PlanningProblem(inner, cost=cost, x0=x0, horizon=1.0)
    return problem.compile(mpc % 0.1, backend="jax")


@pytest.mark.jax
def test_the_loop_linearization_matches_finite_differences_and_has_finite_poles():
    loop = double_loop().loop

    # The operating point: the pendulum at rest, the MPC's memory holding a plan
    x_bar = np.zeros(loop.n)
    x_bar[:-2] = 1e-3

    A_jax = linearize_matrices(loop, x_bar, method="jax")[0]
    A_fd = linearize_matrices(loop, x_bar, method="fd")[0]
    p = poles(loop, x_bar, method="jax")

    np.testing.assert_allclose(A_jax, A_fd, atol=1e-5)
    assert np.all(np.isfinite(p))
