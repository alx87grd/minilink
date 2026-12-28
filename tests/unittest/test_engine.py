"""The problem evaluator: the run, the scoring formula, the draws, the gradient and the program."""

import warnings

import numpy as np
import pytest

from minilink import PID, DoubleIntegrator, Pendulum, Simulator
from minilink.blocks.sources import WhiteNoise
from minilink.core.closed_loop import closed_loop
from minilink.core.costs import QuadraticCost
from minilink.core.distributions import Gaussian, Uniform
from minilink.core.params import lookup
from minilink.core.sets import BallSet, BoxSet
from minilink.core.trajectory import Trajectory
from minilink.planning.evaluation import Evaluation, evaluation_row, reduce_criterion
from minilink.planning.evaluator import closed_loop_of
from minilink.planning.problems import PlanningProblem
from tests.unittest.planning_helpers import edited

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


@pytest.mark.parametrize(
    "backend", ["numpy", pytest.param("jax", marks=pytest.mark.jax)]
)
def test_the_run_records_every_block_output_and_the_plant_role(backend):
    pe = upright_problem().compile(pid(), dt=0.01, backend=backend)
    traj = pe.trajectory(upright(pe))

    # The loop's state on the grid, every block output recorded, the plant's input among them
    assert traj.x.shape == (4, 201)
    assert np.allclose(traj.t[-1], 2.0)
    assert "controller:u" in traj.signals
    assert np.allclose(traj.signals["plant:u"], traj.signals["controller:u"])

    # The plant's run: its state slice and its input
    run = traj.of("plant")
    assert run.x.shape == (2, 201) and run.u.shape == (1, 201)
    assert np.allclose(run.x[:, 0], 0.0)


@pytest.mark.jax
def test_numpy_and_jax_runs_agree():
    problem = upright_problem()
    evaluators = [
        problem.compile(pid(), dt=0.01, backend=backend) for backend in ("numpy", "jax")
    ]
    reports = [pe.evaluate(upright(pe)) for pe in evaluators]
    assert np.allclose(reports[0].J, reports[1].J, rtol=1e-9)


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


def test_the_score_is_the_integral_plus_the_terminal_cost():
    sys = plant()
    cost = QuadraticCost.from_system(sys, S=np.eye(2))
    problem = PlanningProblem(sys, cost=cost, horizon=1.0, U=sys.input_box)
    t = np.linspace(0.0, 1.0, 101)
    x = np.vstack([np.ones_like(t), np.zeros_like(t)])
    u = np.zeros((1, t.size))

    row = evaluation_row(problem, Trajectory(t, x, u))

    # ∫₀¹ x₁² dt = 1, plus h = x₁(1)² = 1
    assert row["raw_cost"] == pytest.approx(2.0)
    assert row["J"] == pytest.approx(2.0)
    assert not row["failed"] and row["reached"]


def test_the_failure_switch_charges_a_failed_or_missed_run():
    sys = plant()
    cost = QuadraticCost.from_system(sys)
    goal = BallSet(center=[np.pi, 0.0], radius=0.1)
    t = np.linspace(0.0, 1.0, 11)
    run = Trajectory(t, np.zeros((2, t.size)), np.full((1, t.size), 10.0))

    # Off: J is the cost; the run left U (|u| > 5) and missed the goal
    off = evaluation_row(
        PlanningProblem(sys, cost=cost, horizon=1.0, Xf=goal, U=sys.input_box), run
    )
    assert off["failed"] and not off["reached"]
    assert off["J"] == pytest.approx(off["raw_cost"])
    assert off["feasibility_margin"] == pytest.approx(-5.0)
    assert off["reachability_margin"] == pytest.approx(0.1 - np.pi)

    # On: the failure_cost is added once
    on = evaluation_row(
        PlanningProblem(
            sys,
            cost=cost,
            horizon=1.0,
            Xf=goal,
            penalize_failure=True,
            failure_cost=1000.0,
            U=sys.input_box,
        ),
        run,
    )
    assert on["J"] == pytest.approx(off["raw_cost"] + 1000.0)


def test_a_run_that_is_not_finite_costs_inf_or_the_failure_cost():
    sys = plant()
    cost = QuadraticCost.from_system(sys)
    t = np.linspace(0.0, 1.0, 11)
    x = np.zeros((2, t.size))
    x[0, -1] = np.nan
    run = Trajectory(t, x, np.zeros((1, t.size)))

    off = evaluation_row(
        PlanningProblem(sys, cost=cost, horizon=1.0, U=sys.input_box), run
    )
    assert off["failed"] and off["J"] == np.inf and off["raw_cost"] == np.inf

    problem = PlanningProblem(
        sys,
        cost=cost,
        horizon=1.0,
        penalize_failure=True,
        failure_cost=50.0,
        U=sys.input_box,
    )
    on = evaluation_row(problem, run)
    assert on["J"] == pytest.approx(problem.cost_bound(1.0) + 50.0)


def test_a_run_that_is_not_finite_never_reaches_the_goal():
    """Scored on zeros, a diverged run would sit in a goal around the origin: it is not reached."""
    sys = plant()
    t = np.linspace(0.0, 1.0, 11)
    x = np.zeros((2, t.size))
    x[0, 3] = np.nan
    run = Trajectory(t, x, np.zeros((1, t.size)))

    at_origin = PlanningProblem(sys, horizon=1.0, Xf=BallSet(np.zeros(2), 0.1))
    no_goal = PlanningProblem(sys, horizon=1.0)

    assert not evaluation_row(at_origin, run)["reached"]
    assert not evaluation_row(no_goal, run)["reached"]
    for problem in (at_origin, no_goal):
        row = evaluation_row(problem, run)
        assert row["feasibility_margin"] == -np.inf
        assert row["reachability_margin"] == -np.inf
        assert row["failed"]
    assert evaluation_row(at_origin, Trajectory(t, np.zeros((2, t.size)), run.u))[
        "reached"
    ]


def test_a_run_not_finite_scores_above_a_finite_run_that_leaves_x():
    sys = plant()
    cost = QuadraticCost.from_system(sys)
    problem = PlanningProblem(
        sys,
        cost=cost,
        horizon=1.0,
        penalize_failure=True,
        failure_cost=50.0,
        X=sys.state.box,
        U=sys.input_box,
    )
    t = np.linspace(0.0, 1.0, 11)
    diverged = np.zeros((2, t.size))
    diverged[0, -1] = np.inf
    left = np.zeros((2, t.size))
    left[0, -1] = 10.0  # Past the state box, |θ| ≤ 2π
    u = np.zeros((1, t.size))

    nan_row = evaluation_row(problem, Trajectory(t, diverged, u))
    out_row = evaluation_row(problem, Trajectory(t, left, u))

    # J = cost_bound + failure_cost for the run not finite, cost + failure_cost for the one that left
    assert nan_row["failed"] and out_row["failed"]
    assert np.isfinite(nan_row["J"])
    assert nan_row["J"] == pytest.approx(problem.cost_bound(1.0) + 50.0)
    assert out_row["J"] == pytest.approx(out_row["raw_cost"] + 50.0)
    assert nan_row["J"] > out_row["J"]


def test_the_criteria_reduce_the_runs():
    J = np.array([1.0, 2.0, 3.0, 10.0])
    assert reduce_criterion(J, "expectation") == pytest.approx(4.0)
    assert reduce_criterion(J, "worst_case") == pytest.approx(10.0)
    assert reduce_criterion(J, ("cvar", 0.5)) == pytest.approx(6.5)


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


def test_a_deterministic_problem_is_one_run():
    pe = upright_problem().compile(pid(), dt=0.01, backend="numpy")
    assert pe.evaluate(upright(pe)).n_trials == 1
    assert pe.realize(0, None)["x0"].shape == (2,)
    with pytest.raises(ValueError, match="one trial"):
        pe.realize(0, 5)


@pytest.mark.parametrize(
    "backend", ["numpy", pytest.param("jax", marks=pytest.mark.jax)]
)
def test_a_stochastic_problem_draws_its_trials(backend):
    pe = stochastic_problem().compile(pid(), dt=0.01, backend=backend)
    with pytest.raises(ValueError, match="n_trials"):
        pe.realize(0, None)

    report = pe.evaluate(pe.realize(0, 8), trajectories=True)
    assert report.x0.shape == (8, 2)
    assert len(np.unique(report.x0[:, 0])) == 8
    assert len(report.trajectories) == 8
    assert np.allclose(report.trajectories[3].of("plant").x[:, 0], report.x0[3])

    # One key, the same draws
    again = pe.evaluate(pe.realize(0, 8))
    assert np.allclose(report.J, again.J)


@pytest.mark.parametrize(
    "backend", ["numpy", pytest.param("jax", marks=pytest.mark.jax)]
)
def test_a_sweep_written_by_hand_is_one_call(backend):
    pe = upright_problem().compile(pid(), dt=0.01, backend=backend)

    # A leaf with one more leading dimension holds one value per run, read
    # member by member; the other leaves, the start among them, are shared
    masses = np.linspace(0.5, 2.0, 5)
    sweep = upright(pe)
    sweep["plant"]["m"] = masses
    sweep["controller"]["Kp"] = np.linspace(30.0, 50.0, 5).reshape(5, 1)
    report = pe.evaluate(sweep)
    assert report.J.shape == (5,) and report.x0.shape == (5, 2)

    one = upright(pe)
    one["plant"]["m"] = masses[3]
    one["controller"]["Kp"] = sweep["controller"]["Kp"][3]
    np.testing.assert_allclose(report.J[3], pe(one), rtol=1e-12)
    np.testing.assert_allclose(pe(sweep), np.mean(report.J), rtol=1e-12)

    # One run axis: leaves of different lengths are refused, by name
    sweep["controller"]["Kd"] = np.ones((4, 1))
    with pytest.raises(ValueError, match="different numbers of trials"):
        pe.evaluate(sweep)


@pytest.mark.jax
def test_the_gradient_over_the_draws_keeps_each_leafs_shape():
    pytest.importorskip("jax")
    import jax

    pe = stochastic_problem().compile(pid(), dt=0.01, backend="jax")
    runs = pe.realize(key=0, n_trials=6)
    assert runs["x0"].shape == (6, 2) and runs["plant"]["m"].shape == (6,)

    # One number per shared leaf, one per run on a drawn one
    grad = jax.grad(pe)(runs)
    assert grad["controller"]["Kp"].shape == (1,) and grad["x0"].shape == (6, 2)
    assert np.all(np.isfinite(grad["plant"]["m"]))


def test_the_facade_is_compile_then_evaluate():
    report = stochastic_problem().evaluate(pid(), dt=0.01, n_trials=4, backend="numpy")
    assert isinstance(report, Evaluation) and report.n_trials == 4


def test_the_facade_reads_a_sampled_controllers_clock_and_a_continuous_ones_automatic_step():
    from minilink.core.system import automatic_step_of

    problem = upright_problem()

    # A sampled controller runs on its own clock
    on_clock = problem.evaluate(pid() % 0.01, backend="numpy")
    assert isinstance(on_clock, Evaluation)
    assert on_clock.trajectories is None

    # A continuous controller with no dt runs on the loop's automatic step,
    # Δt = 0.1 τ_min shortened to divide the run: dt = tf / ⌈tf / Δt⌉
    pe = problem.compile(pid(), backend="numpy")
    step = automatic_step_of(pe.loop.solver_info)
    assert pe.dt <= step and pe.n_steps == int(np.ceil(pe.horizon / step - 1e-9))
    np.testing.assert_allclose(pe.n_steps * pe.dt, pe.horizon, rtol=1e-12)
    automatic = problem.evaluate(pid(), backend="numpy")
    stated = problem.evaluate(pid(), dt=pe.dt, backend="numpy")
    np.testing.assert_array_equal(automatic.J, stated.J)


@pytest.mark.parametrize(
    "backend", ["numpy", pytest.param("jax", marks=pytest.mark.jax)]
)
def test_a_step_longer_than_the_closed_loops_fastest_time_constant_is_announced(
    backend,
):
    from minilink import StateFeedback

    # θ̈ = u with u = −100 θ − 101 θ̇: poles −1 and −100, τ = 0.01 s
    cart = DoubleIntegrator()
    problem = PlanningProblem(
        cart, x0=np.array([1.0, 0.0]), cost=QuadraticCost.from_system(cart), horizon=1.0
    )
    law = StateFeedback(np.array([[100.0, 101.0]]))

    with pytest.warns(UserWarning, match="fastest time constant"):
        problem.evaluate(law, dt=0.02, backend=backend)

    # A step shorter than τ is silent, by dt or by substeps, and so is an adaptive solver
    with warnings.catch_warnings():
        warnings.simplefilter("error")
        problem.evaluate(law, dt=0.005, backend=backend)
        problem.evaluate(law, dt=0.02, substeps=4, backend=backend)
        if backend == "numpy":
            problem.evaluate(law, dt=0.02, solver="scipy", backend=backend)


# --- the gradient and the program ---


@pytest.mark.jax
def test_the_gradient_matches_a_central_difference():
    import jax

    pe = upright_problem().compile(pid(), dt=0.01, backend="jax")
    params = pe.merged(upright(pe))
    wrt = ["controller.Kp", "controller.Kd"]

    grad = jax.grad(lambda p: pe.evaluate(p).objective)(params)

    program = pe.program(wrt, params=params)
    z = program.z0
    h = 1e-5
    for i, path in enumerate(wrt):
        dz = np.zeros_like(z)
        dz[i] = h
        J_plus = pe.evaluate(program.unpack(z + dz)).objective
        J_minus = pe.evaluate(program.unpack(z - dz)).objective
        central = (float(J_plus) - float(J_minus)) / (2 * h)
        leaf = path.split(".")[1]
        assert float(grad["controller"][leaf][0]) == pytest.approx(central, rel=1e-4)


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


def test_a_built_loop_is_taken_as_it_is_and_a_step_system_refused():
    problem = upright_problem()
    loop = pid() @ problem.sys
    assert closed_loop_of(problem, loop) is loop

    from minilink.blocks.step import UnitDelay

    with pytest.raises(TypeError, match="tick law"):
        closed_loop_of(problem, UnitDelay())


def test_dt_must_divide_the_horizon():
    with pytest.raises(ValueError, match="divide"):
        upright_problem(horizon=1.0).compile(pid(), dt=0.3)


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


@pytest.mark.jax
def test_evaluate_trajectory_agrees_on_numpy_and_jax_with_an_exit_and_a_divergence():
    import jax.numpy as jnp

    from minilink.planning.evaluation import evaluate_trajectory

    sys = plant()
    cost = QuadraticCost.from_system(sys)
    problem = PlanningProblem(
        sys,
        cost=cost,
        horizon=1.0,
        U=sys.input_box,
        penalize_failure=True,
        failure_cost=100.0,
    )
    t = np.linspace(0.0, 1.0, 11)
    runs = {
        "inside": np.zeros((1, t.size)),
        "exit": np.full((1, t.size), 10.0),
        "diverges": np.where(t > 0.5, np.inf, 0.0)[None, :],
    }
    for name, u in runs.items():
        x = np.vstack([np.sin(t), np.cos(t)])
        on_numpy = evaluate_trajectory(problem, Trajectory(t, x, u))
        on_jax = evaluate_trajectory(
            problem, Trajectory(jnp.asarray(t), jnp.asarray(x), jnp.asarray(u))
        )
        np.testing.assert_allclose(np.asarray(on_jax.J), on_numpy.J, rtol=1e-6)
        assert bool(on_jax.failed[0]) == bool(on_numpy.failed[0]) == (name != "inside")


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


@pytest.mark.jax
def test_the_gradient_reaches_the_cost_weights_and_the_discount():
    import jax

    pe = upright_problem().compile(pid(), dt=0.01, backend="jax")
    params = pe.merged(upright(pe))
    assert set(params["cost"]) == {"Q", "R", "S", "x_bar", "u_bar"}

    grad = jax.grad(lambda p: pe.evaluate(p).objective)(params)

    # dJ/dR₁₁ by a central difference
    h = 1e-5
    plus = edited(params, {"cost": {"R": params["cost"]["R"] + h}})
    minus = edited(params, {"cost": {"R": params["cost"]["R"] - h}})
    central = (
        float(pe.evaluate(plus).objective) - float(pe.evaluate(minus).objective)
    ) / (2 * h)
    assert float(grad["cost"]["R"][0, 0]) == pytest.approx(central, rel=1e-5)
    assert float(grad["discount_rate"]) < 0.0  # discounting lowers the cost


@pytest.mark.jax
@pytest.mark.parametrize("path", ["plant.m", "x0"])
def test_the_gradient_reaches_the_plants_mass_and_the_start(path):
    import jax

    pe = upright_problem().compile(pid(), dt=0.01, backend="jax")
    params = pe.merged(edited(upright(pe), {"x0": np.array([0.3, 0.0])}))
    grad = jax.grad(lambda p: pe.evaluate(p).objective)(params)

    # The derivative along the first entry of the leaf, by a central difference
    program = pe.program([path], params=params)
    z = program.z0
    dz = np.zeros_like(z)
    dz[0] = 1e-5
    J_plus = float(pe.evaluate(program.unpack(z + dz)).objective)
    J_minus = float(pe.evaluate(program.unpack(z - dz)).objective)
    central = (J_plus - J_minus) / 2e-5
    analytic = np.reshape(lookup(grad, path), (-1,))[0]
    assert float(analytic) == pytest.approx(central, rel=1e-4)


def test_the_recorded_plant_command_is_the_reconstructed_signal():
    pe = upright_problem().compile(pid(), dt=0.01, backend="numpy")
    traj = pe.trajectory(upright(pe))

    loop = pe.loop
    loop.inputs["r"].nominal_value = np.array([np.pi])
    rebuilt = loop.reconstruct_internal_signals(traj)
    np.testing.assert_allclose(
        traj.signals["plant:u"], rebuilt.signals["controller:u"], atol=1e-12
    )


@pytest.mark.jax
def test_a_tuning_that_leaves_X_comes_back_inside_through_the_margin_row():
    from minilink import Optimizer
    from minilink.core.sets import BoxSet

    sys = plant()
    cost = QuadraticCost.from_system(
        sys, x_bar=np.array([np.pi, 0.0]), R=0.001 * np.eye(1)
    )
    X = BoxSet([-1.0, -20.0], [np.pi + 0.05, 20.0])  # no overshoot past upright
    problem = PlanningProblem(sys, cost=cost, horizon=3.0, X=X)
    pe = problem.compile(PID(Kp=60.0, Ki=0.0, Kd=2.0), dt=0.01, backend="jax")
    assert pe.evaluate(upright(pe)).failed[0]  # the start overshoots

    wrt = ["controller.Kp", "controller.Kd"]
    bounds = {"controller.Kp": (1.0, 200.0), "controller.Kd": (0.0, 50.0)}
    program = pe.program(wrt, bounds=bounds, params=upright(pe))
    assert program.metadata["rows"] == ["feasibility_margin"]
    result = Optimizer(program, method="slsqp", options={"maxiter": 100}).solve()

    tuned = pe.evaluate(program.unpack(result.z))
    assert not tuned.failed[0] and float(tuned.feasibility_margin[0]) >= 0.0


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


@pytest.mark.jax
def test_numpy_and_jax_draw_the_same_noise_for_an_integer_key():
    problem = point_start_problem()
    reports = [
        problem.evaluate(noisy_loop(), dt=0.01, backend=backend, n_trials=3, key=1)
        for backend in ("numpy", "jax")
    ]
    np.testing.assert_allclose(reports[0].J, reports[1].J, rtol=1e-9)


def test_a_deterministic_problem_runs_the_noise_blocks_own_seed():
    sys = plant()
    problem = PlanningProblem(
        sys, x0=[0.5, 0.0], cost=QuadraticCost.from_system(sys), horizon=1.0
    )
    loop = noisy_loop(seed=3)
    pe = problem.compile(loop, dt=0.01, backend="numpy")
    traj = pe.trajectory()

    # The loop simulated with its own params: the block's seed 3
    x0 = np.array(loop.x0, dtype=float)
    a, b = loop.state_index["plant"]
    x0[a:b] = [0.5, 0.0]
    reference = Simulator(loop, x0=x0, tf=1.0, dt=0.01, solver="rk4").solve()
    np.testing.assert_allclose(traj.x[:, -1], reference.x[:, -1], rtol=1e-9)

    # An evaluation draws a seed per trial: a block's own seed is only its default
    # realization, never the trials' seed, so another seed on the block scores the same trials
    other = problem.compile(noisy_loop(seed=4), dt=0.01, backend="numpy")
    np.testing.assert_array_equal(
        other.evaluate(other.realize(0, 2)).J, pe.evaluate(pe.realize(0, 2)).J
    )
    assert not np.allclose(*pe.evaluate(pe.realize(0, 2)).J)


def test_the_disturbance_shortcut_is_the_loop_closed_loop_builds():
    sys = plant()
    cost = QuadraticCost.from_system(sys)
    start = Uniform([0.4, -0.1], [0.6, 0.1])
    noise = WhiteNoise(1, psd=0.5, sample_period=0.01, seed=3)
    ctl = PID(Kp=20.0, Ki=1.0, Kd=4.0)

    # Explicit: the loop built with its source (a Sum on the command, the plant has
    # no d); the shortcut: the problem's d, wired the same way under the same ids
    explicit = PlanningProblem(sys, x0=start, cost=cost, horizon=1.0).compile(
        closed_loop(ctl, sys, disturbance=noise), dt=0.01, backend="numpy"
    )
    problem = PlanningProblem(
        sys, x0=start, cost=cost, horizon=1.0, disturbances={"d": noise}
    )
    shortcut = problem.compile(ctl, dt=0.01, backend="numpy")
    assert list(shortcut.loop.subsystems) == list(explicit.loop.subsystems)
    assert (
        "disturbance" in problem.params
        and ("disturbance", "seed") in problem.drawn_paths()
    )

    # One diagram, one Monte Carlo score, every source drawing its seed per trial
    np.testing.assert_array_equal(
        shortcut.evaluate(shortcut.realize(0, 3)).J,
        explicit.evaluate(explicit.realize(0, 3)).J,
    )


def test_a_plant_input_left_unwired_reads_its_nominal_value():
    from minilink import NoisyPendulum

    # The noise ports d and n at their nominal zero: the plain pendulum's run
    J = {}
    for sys in (NoisyPendulum(), Pendulum()):
        problem = PlanningProblem(
            sys, x0=[0.5, 0.0], cost=QuadraticCost.from_system(sys), horizon=1.0
        )
        pe = problem.compile(PID(Kp=5.0, Kd=1.0), dt=0.01, backend="numpy")
        J[type(sys).__name__] = pe.evaluate().J
    np.testing.assert_allclose(J["NoisyPendulum"], J["Pendulum"])


@pytest.mark.parametrize(
    "backend", ["numpy", pytest.param("jax", marks=pytest.mark.jax)]
)
def test_an_evaluator_reads_the_failure_switch_now_and_a_new_compile_the_new_goal(
    backend,
):
    problem = upright_problem(x0=[0.0, 0.0], Xf=BallSet([np.pi, 0.0], 0.01))
    pe = problem.compile(PID(Kp=1.0, Kd=0.1), dt=0.05, backend=backend)
    before = pe.evaluate(upright(pe))
    assert not bool(before.reached[0])

    # The failure charged: the switch and its cost are read at each evaluation
    problem.penalize_failure = True
    problem.failure_cost = 1000.0
    charged = pe.evaluate(upright(pe))
    np.testing.assert_allclose(charged.J, before.J + 1000.0)

    # A goal widened after the compile is a new compile's: the held one keeps its numbers
    problem.Xf = BallSet([np.pi, 0.0], 10.0)
    assert not bool(pe.evaluate(upright(pe)).reached[0])
    fresh = problem.compile(PID(Kp=1.0, Kd=0.1), dt=0.05, backend=backend)
    widened = fresh.evaluate(upright(fresh))
    assert bool(widened.reached[0])
    np.testing.assert_allclose(widened.J, before.J)


def test_the_problems_params_write_back_to_themselves():
    problem = upright_problem(x0=[0.1, 0.0], X=plant().state.box)
    problem.params = problem.params
    np.testing.assert_allclose(problem.x0, [0.1, 0.0])


def test_a_new_start_law_brings_its_own_mean_and_support():
    sys = plant()
    problem = PlanningProblem(
        sys,
        cost=QuadraticCost.from_system(sys),
        x0=Uniform([-0.1, -0.1], [0.1, 0.1]),
    )
    moved = problem.replace(x0=Uniform([2.0, 0.0], [2.2, 0.1]))
    np.testing.assert_allclose(moved.x0, [2.1, 0.05])
    assert moved.X0.contains(np.array([2.1, 0.05]))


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


@pytest.mark.jax
def test_one_integer_key_draws_the_same_trials_on_both_backends():
    pytest.importorskip("jax")
    problem = stochastic_problem()
    scores = {
        backend: problem.evaluate(pid(), dt=0.01, backend=backend, n_trials=4, key=7)
        for backend in ("numpy", "jax")
    }
    np.testing.assert_array_equal(scores["numpy"].x0, scores["jax"].x0)
    np.testing.assert_allclose(scores["numpy"].J, scores["jax"].J, rtol=1e-9)


def test_each_law_draws_from_its_own_stream():
    problem = stochastic_problem()
    first = problem.realize(0, 4)
    assert len({tuple(x) for x in first["x0"]}) == 4  # distinct trials

    # Adding a law leaves the other draws unchanged
    laws = {"plant": {**problem.distributions["plant"], "l": Uniform([0.9], [1.1])}}
    more = problem.replace(distributions=laws).realize(0, 4)
    np.testing.assert_array_equal(more["x0"], first["x0"])
    np.testing.assert_array_equal(more["plant"]["m"], first["plant"]["m"])


@pytest.mark.parametrize("substeps", [2.0, np.float32(2.0), True, 0])
def test_the_step_refuses_a_substep_count_that_is_not_a_positive_integer(substeps):
    with pytest.raises(ValueError, match="substeps"):
        upright_problem().compile(pid(), dt=0.01, substeps=substeps)


def test_each_stateful_block_has_its_start_as_a_leaf():
    sys = plant()
    problem = PlanningProblem(
        sys, x0=[0.5, 0.0], cost=QuadraticCost.from_system(sys), horizon=1.0
    )
    controller = pid()
    pe = problem.compile(controller, dt=0.01, backend="numpy")
    assert set(pe.params["subsystem_x0"]) == {"controller"}
    assert "x0" not in pe.params["controller"] and "x0" not in pe.params["plant"]
    np.testing.assert_array_equal(
        pe.params["subsystem_x0"]["controller"], controller.x0
    )

    # A subsystem's entry is its own params: it assigns back to the subsystem
    tuned = edited(pe.params, {"controller": {"Kp": np.array([7.0])}})
    controller.params = tuned["controller"]
    assert controller.params["Kp"] == 7.0 and "x0" not in controller.params
    controller.params = pe.params["controller"]

    # A moved start moves the run, as the block's own x0 would
    moved = {"subsystem_x0": {"controller": np.full(controller.n, 0.2)}}
    controller.x0 = np.full(controller.n, 0.2)
    rebuilt = problem.compile(controller, dt=0.01, backend="numpy")
    np.testing.assert_allclose(
        pe.evaluate(edited(pe.params, moved)).J, rebuilt.evaluate().J, rtol=1e-12
    )


@pytest.mark.jax
def test_the_gradient_reaches_an_observers_start():
    pytest.importorskip("jax")
    import jax

    from minilink.control.state import StateFeedback
    from minilink.core.closed_loop import closed_loop
    from minilink.dynamics.abstraction.state_space import LTISystem
    from minilink.estimation.observer import StateObserver

    A = np.array([[0.0, 1.0], [-2.0, -0.5]])
    B = np.array([[0.0], [1.0]])
    C = np.array([[1.0, 0.0]])
    plant_ = LTISystem(A, B, C)
    observer = StateObserver(plant_, np.array([[3.0], [2.0]]))
    loop = closed_loop(StateFeedback(np.array([[1.0, 1.5]])), plant_, observer=observer)
    problem = PlanningProblem(
        plant_, x0=[1.0, 0.0], cost=QuadraticCost.from_system(plant_), horizon=2.0
    )
    pe = problem.compile(loop, dt=0.01, backend="jax")
    params = pe.params

    grad = jax.grad(lambda p: pe.evaluate(p).objective)(params)["subsystem_x0"][
        "observer"
    ]

    eps = 1e-6
    for i in range(2):
        up, down = (
            {
                **params,
                "subsystem_x0": {
                    **params["subsystem_x0"],
                    "observer": params["subsystem_x0"]["observer"]
                    + s * eps * np.eye(2)[i],
                },
            }
            for s in (1.0, -1.0)
        )
        central = (pe.evaluate(up).objective - pe.evaluate(down).objective) / (2 * eps)
        np.testing.assert_allclose(grad[i], central, rtol=1e-6)


@pytest.mark.jax
def test_a_planned_input_is_a_decision_leaf_with_the_goal_lowered():
    pytest.importorskip("jax")
    from minilink import Optimizer
    from minilink.blocks.sources import TrajectorySource
    from minilink.dynamics.catalog.equations import DoubleIntegrator

    sys = DoubleIntegrator()
    cost = QuadraticCost.from_system(sys, Q=np.zeros((2, 2)), R=np.eye(1))
    goal = BallSet(center=[1.0, 0.0], radius=0.05)
    problem = PlanningProblem(sys, x0=np.zeros(2), cost=cost, horizon=2.0, Xf=goal)
    source = TrajectorySource(np.linspace(0.0, 2.0, 11), np.zeros(11))
    pe = problem.compile(source, dt=0.01, backend="jax")
    assert pe.params["controller"]["values"].shape == (1, 11)
    assert not pe.evaluate().reached[0]

    wrt = ["controller.values"]
    program = pe.program(wrt)
    assert program.n_z == 11 and program.metadata["rows"] == ["reachability_margin"]
    result = Optimizer(program, method="slsqp", options={"maxiter": 200}).solve()

    # The goal reached to the solver's tolerance: the optimum sits on its boundary
    planned = pe.evaluate(program.unpack(result.z))
    assert result.success and float(planned.reachability_margin[0]) >= -1e-8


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


def test_a_held_plan_is_scored_as_planned():
    """Ruling 23a: a held plan's samples are the plant's input held over each step, as compute_trajectory(u=) holds them."""
    problem, solution = swing_up_plan()
    plan = solution.trajectory
    dt = float(np.median(np.diff(plan.t)))
    assert solution.record.success and problem.Xf.contains(plan.x[:, -1])

    # The plan's own length and step: the evidence reproduces the plan
    over_plan = problem.replace(horizon=float(plan.tf))
    report = over_plan.evaluate(solution.controller, dt=dt, trajectories=True)
    run = report.trajectories[0].of("plant")
    np.testing.assert_allclose(run.x, plan.x, atol=1e-9)
    np.testing.assert_allclose(run.u[:, :-1], plan.u[:, :-1], atol=0.0)
    assert bool(report.reached[0])

    # A finer step holds each sample over its own interval: the goal still reached
    assert bool(over_plan.evaluate(solution.controller, dt=0.01).reached[0])

    # The block handed out is unchanged: read at a step's end, it gives the next sample
    no_signal = np.zeros(0)
    t_1 = plan.t[1]
    np.testing.assert_array_equal(
        solution.controller.h(no_signal, no_signal, t_1), plan.u[:, 1]
    )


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


def test_a_law_goes_in_the_distributions_never_in_the_params():
    problem = stochastic_problem()
    m_before = problem.sys.params["m"]
    law = Uniform(np.array([1.5]), np.array([1.6]))
    start = Gaussian(mean=np.array([0.2, 0.0]), std=np.array([0.01, 0.01]))

    # The tree holds numbers: a law written into it is refused, the plant untouched
    with pytest.raises(TypeError, match="distributions"):
        problem.params = {"plant": {**problem.sys.params, "m": law}}
    assert problem.sys.params["m"] is m_before

    # The laws are the problem's distributions, the start's law its x0
    problem = problem.replace(x0=start, distributions={"plant": {"m": law}})
    assert problem.distributions["plant"]["m"] is law
    assert problem.start_law is start
    assert problem.sys.params["m"] is m_before
    tree = problem.realize(0, 4)
    assert np.all(tree["plant"]["m"] >= 1.5)
    np.testing.assert_allclose(tree["x0"].mean(axis=0), [0.2, 0.0], atol=0.05)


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


def test_a_point_start_reads_the_start_the_params_give():
    problem = stochastic_problem().replace(x0=np.array([0.5, 0.0]))
    pe = problem.compile(pid(), dt=0.01, backend="numpy")
    moved = edited(pe.realize(0, 2), {"x0": np.array([0.3, 0.0])})
    report = pe.evaluate(moved)
    np.testing.assert_array_equal(report.x0, np.tile([0.3, 0.0], (2, 1)))


def test_a_start_set_that_cannot_draw_is_refused():
    with pytest.raises(ValueError, match="cannot draw a start"):
        start = BallSet(np.zeros(2), 1.0) & BoxSet(-np.ones(2), np.ones(2))
        PlanningProblem(plant(), x0=start, horizon=1.0)


def test_the_failure_cost_follows_the_overridden_weights():
    sys = plant()
    cost = QuadraticCost.from_system(sys)
    problem = PlanningProblem(
        sys,
        x0=[0.5, 0.0],
        cost=cost,
        horizon=1.0,
        X=sys.state.box,
        U=sys.input_box,
        penalize_failure=True,
    )
    pe = problem.compile(pid(), dt=0.01, backend="numpy")

    calls = []
    g_max = cost.g_max

    def counted(X, U, params=None):
        calls.append(1)
        return g_max(X, U, params)

    cost.g_max = counted
    own_cost, _ = pe.failure_cost_and_bound(pe.params)
    doubled = {"cost": {"Q": 2.0 * cost.params["Q"], "R": 2.0 * cost.params["R"]}}
    doubled_cost, _ = pe.failure_cost_and_bound(pe.merged(edited(pe.params, doubled)))
    assert doubled_cost == pytest.approx(
        2.0 * own_cost, rel=1e-12
    )  # the bound scales with g

    # The compile's own numbers (a call with no tree) take the bound of the build and
    # sample g no more
    n_calls = len(calls)
    assert pe.failure_cost_and_bound(pe.merged(None)) == (
        pe.failure_cost,
        pe.cost_bound,
    )
    assert len(calls) == n_calls


@pytest.mark.parametrize(
    "backend", ["numpy", pytest.param("jax", marks=pytest.mark.jax)]
)
def test_a_robust_gain_tuning_solves_the_sample_average_program(backend):
    from minilink.optimization import Optimizer

    # The seed case: the program is deterministic given its draws, one key
    problem = stochastic_problem()
    pe = problem.compile(PID(Kp=10.0, Kd=1.0), dt=0.02, backend=backend)
    program = pe.program(
        ["controller.Kp", "controller.Kd"],
        bounds={"controller.Kp": (1.0, 80.0), "controller.Kd": (0.1, 20.0)},
        params=pe.realize(4, 6),
    )
    z0 = program.z0
    result = Optimizer(program, method="auto", options={"maxiter": 60}).solve()
    assert float(program.J(result.z)) < float(program.J(z0))
    np.testing.assert_array_equal(program.J(z0), program.J(z0))  # one key, one value

    # A seed is never a decision
    noisy = problem.replace(
        disturbances={"d": WhiteNoise(1, psd=0.1, sample_period=0.02)}
    ).compile(PID(Kp=10.0, Kd=1.0), dt=0.02, backend=backend)
    with pytest.raises(ValueError, match="integer leaf"):
        noisy.program(["disturbance.seed"], params=noisy.realize(4, 2))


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


def test_scoring_a_problem_with_no_horizon_announces_the_length_it_runs():
    """A default that sets what is scored is announced, and silent once the caller names it."""
    import warnings

    problem = upright_problem(horizon=None)

    with pytest.warns(UserWarning, match="scored over 10 s"):
        problem.evaluate(pid(), dt=0.05)

    with warnings.catch_warnings():
        warnings.simplefilter("error")
        problem.evaluate(pid(), dt=0.05, episode_length=2.0)


def test_the_read_back_is_a_tree_of_its_own_at_each_call():
    problem = upright_problem()
    J = problem.compile(pid(), dt=0.01, backend="numpy")
    program = J.program(["controller.Kp"])
    z = np.array([10.0])
    before = float(J()), float(program.J(z))

    # An edit of a tree read back reaches neither the next read, nor J, nor the program
    tuned = program.unpack(z)
    tuned["plant"]["m"] = 5.0
    tuned["plant"]["l"] *= 3.0
    assert program.unpack(z)["plant"]["m"] == 1.0 and J.params["plant"]["l"] == 1.0
    assert (float(J()), float(program.J(z))) == before


def test_a_point_start_is_shared_by_the_draws_and_tuned_over_them():
    problem = PlanningProblem(
        plant(), x0=[0.5, 0.0], cost=QuadraticCost.from_system(plant()), horizon=1.0
    )
    J = problem.compile(noisy_loop(), dt=0.01, backend="numpy")

    # The loop's noise draws a seed per run; the point start stays one value
    runs = J.realize(1, 3)
    assert runs["x0"].shape == (2,) and J.evaluate(runs).x0.shape == (3, 2)
    program = problem.program(
        noisy_loop(), ["x0"], dt=0.01, backend="numpy", n_trials=3
    )
    assert program.z0.tolist() == [0.5, 0.0]

    # Without a key nothing is drawn: every seed at its mean signal
    quiet = J.realize(None, 3)
    assert quiet["disturbance"]["seed"] is None
    assert J.evaluate(quiet).n_trials == 1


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
