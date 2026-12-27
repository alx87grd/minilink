"""Imitation learning: the demonstrations, the two sequence models, the receding-horizon policy and the planner."""

import time
import warnings

import numpy as np
import pytest

pytest.importorskip("jax")

from minilink import (  # noqa: E402
    BallSet,
    PlanningProblem,
    QuadraticCost,
    System,
    Uniform,
)
from minilink.catalog import HolonomicMobileRobot  # noqa: E402
from minilink.core.distributions import CounterKey  # noqa: E402
from minilink.core.trajectory import Trajectory  # noqa: E402
from minilink.learning import (  # noqa: E402
    EpisodeKeyboard,
    ImitationLearningPlanner,
    collect_demonstrations,
)
from minilink.learning.imitation import (  # noqa: E402
    Diffusion,
    Regression,
    SequencePolicy,
    load_demonstrations,
)
from minilink.learning.imitation.demonstrations import sampled_at  # noqa: E402
from minilink.simulation.realtime import RealtimeInput  # noqa: E402

DT = 0.1


@pytest.fixture(autouse=True)
def no_wall_clock(monkeypatch):
    """The live loop does not wait for the wall clock."""
    monkeypatch.setattr(time, "sleep", lambda s: None)


def robot_problem(**changes):
    plant = HolonomicMobileRobot()
    plant.inputs["u"].lower = np.array([-2.0, -2.0])
    plant.inputs["u"].upper = np.array([2.0, 2.0])
    parts = dict(
        x0=Uniform([-1.0, -1.0], [1.0, 1.0]),
        cost=QuadraticCost.from_system(
            plant, x_bar=np.zeros(2), Q=np.eye(2), R=np.eye(2)
        ),
        U=plant.input_box,
        Xf=BallSet(np.zeros(2), 0.5),
        horizon=2.0,
    )

    return PlanningProblem(plant, **{**parts, **changes})


class Hand(RealtimeInput):
    """A stand-in for a person: u = −gain x, polled at the frames."""

    def __init__(self, gain=2.0):
        self.gain = gain
        self.starts = []

    def open(self, sys):
        self.first = True

    def poll(self, t, x):
        if self.first:
            self.starts.append(np.array(x))
            self.first = False

        return np.clip(-self.gain * x, -2.0, 2.0), False


class Law(System):
    """u = −gain x, a continuous feedback block."""

    def __init__(self, gain):
        super().__init__()
        self.params = {"gain": gain}
        self.add_input_port("x", dim=2)
        self.add_output_port("u", dim=2, function=self.ctl, dependencies="all")

    def ctl(self, x, u, t=0.0, params=None):
        params = self.params if params is None else params
        return -params["gain"] * u


def by_hand(problem, n, **options):
    return collect_demonstrations(problem, Hand(), n, dt=DT, renderer=None, **options)


# Demonstrations


@pytest.mark.parametrize("expert", [Hand(1.0), Law(1.0)])
def test_a_person_and_a_block_give_the_same_kind_of_runs(expert):
    problem = robot_problem()

    runs = collect_demonstrations(problem, expert, 3, dt=DT, renderer=None)

    assert len(runs) == 3
    for traj in runs:
        assert np.allclose(np.diff(traj.t), DT)
        assert np.linalg.norm(traj.x[:, -1]) < 0.5
        # The recorded input reproduces the run of an integrator, ẋ = u
        x_end = traj.x[:, 0] + DT * traj.u[:, :-1].sum(axis=1)
        assert np.allclose(x_end, traj.x[:, -1], atol=0.05)


def test_the_input_of_a_live_run_is_averaged_over_each_period():
    problem = robot_problem()

    traj = by_hand(problem, 1)[0]

    # ẋ = u, so x_{k+1} = x_k + dt ū_k exactly, whatever the frames in between
    assert np.allclose(np.diff(traj.x, axis=1), DT * traj.u[:, :-1], atol=1e-9)


@pytest.mark.parametrize("gain", [1.0, 5.0, 30.0])
def test_the_input_of_a_continuous_expert_is_averaged_over_each_period(gain):
    problem = robot_problem(U=None)

    traj = collect_demonstrations(problem, Law(gain), 1, dt=DT)[0]

    # ẋ = u, so the mean input over a period is the displacement over dt
    u_mean = np.diff(traj.x, axis=1) / DT
    assert np.allclose(traj.u[:, :-1], u_mean, atol=2e-3 * np.abs(u_mean).max())


def test_a_period_no_clock_holds_is_refused_before_a_run_is_played():
    hand = Hand()

    with pytest.raises(ValueError, match="nanoseconds"):
        collect_demonstrations(robot_problem(), hand, 1, dt=1 / 30, renderer=None)

    assert hand.starts == []


def test_a_period_the_step_does_not_divide_is_refused():
    traj = Trajectory(t=0.03 * np.arange(10), x=np.zeros((2, 10)), u=np.zeros((2, 10)))

    with pytest.raises(ValueError, match="does not divide"):
        sampled_at(traj, DT)


def test_failed_runs_are_dropped_and_counted():
    with pytest.warns(
        UserWarning, match="of the 10 trajectories played were dropped"
    ) as caught:
        runs = collect_demonstrations(robot_problem(), Law(0.0), 10, dt=DT)

    assert len(runs) < 10
    assert f"{10 - len(runs)} of the 10" in str(caught[0].message)


def test_a_stiff_continuous_expert_is_integrated_between_the_samples():
    problem = robot_problem(U=None)

    assert len(collect_demonstrations(problem, Law(30.0), 5, dt=DT)) == 5


def test_a_folder_is_resumed_on_new_starts_and_overwrites_nothing(tmp_path):
    problem = robot_problem()
    by_hand(problem, 3, folder=tmp_path)
    last = load_demonstrations(tmp_path)[-1].x
    (tmp_path / "0001.npz").unlink()

    runs = by_hand(problem, 3, folder=tmp_path)

    assert len(runs) == 3
    assert np.array_equal(Trajectory.load(tmp_path / "0002.npz").x, last)
    assert len({tuple(run.x[:, 0]) for run in runs}) == 3


def test_a_session_with_no_kept_run_still_moves_to_new_starts(tmp_path):
    problem = robot_problem(Xf=BallSet(np.zeros(2), 1e-6))
    hand = Hand(gain=0.0)

    for _ in range(2):
        collect_demonstrations(problem, hand, 2, dt=DT, renderer=None, folder=tmp_path)

    assert len({tuple(x0) for x0 in hand.starts}) == 4


def test_a_folder_at_another_period_is_refused(tmp_path):
    problem = robot_problem()
    by_hand(problem, 1, folder=tmp_path)

    with pytest.raises(ValueError, match="another folder"):
        collect_demonstrations(problem, Hand(), 2, dt=0.05, folder=tmp_path)


def test_a_game_starts_at_the_problem_time_and_needs_a_horizon():
    traj = by_hand(robot_problem(t0=5.0), 1)[0]

    assert np.allclose(traj.t[[0, -1]], [5.0, 7.0])
    with pytest.raises(ValueError, match="horizon"):
        by_hand(robot_problem(horizon=None), 1)


def test_the_keyboard_waits_for_a_key_and_escape_ends_the_session(monkeypatch):
    pygame = pytest.importorskip("pygame")
    monkeypatch.setenv("SDL_VIDEODRIVER", "dummy")
    keys = [pygame.K_ESCAPE]

    def wait():
        key = keys.pop() if keys else pygame.K_a
        return pygame.event.Event(pygame.KEYDOWN, key=key)

    monkeypatch.setattr(pygame.event, "wait", wait)
    problem = robot_problem(Xf=None)
    keyboard = EpisodeKeyboard()

    assert len(collect_demonstrations(problem, keyboard, 2, dt=DT)) == 0
    # The same device serves the next session
    assert len(collect_demonstrations(problem, keyboard, 2, dt=DT)) == 2


# Models


def test_the_diffusion_draw_is_a_pure_function_of_its_key_on_both_backends():
    import jax.numpy as jnp

    model = Diffusion(3, 4, hidden=(8,))
    theta = model.init()
    z = np.array([0.1, -0.2, 0.3])

    a = model.sample(theta, z, CounterKey(5, 2))

    assert np.array_equal(a, model.sample(theta, z, CounterKey(5, 2)))
    assert not np.allclose(a, model.sample(theta, z, CounterKey(5, 3)))
    assert np.allclose(a, model.sample(theta, jnp.asarray(z), CounterKey(5, 2)))


@pytest.mark.slow
def test_regression_gives_the_mean_of_two_answers_and_diffusion_one_of_them():
    from minilink.learning.imitation.planner import train

    # The expert answers ±0.5, whatever the state
    rng = np.random.default_rng(0)
    z = rng.normal(size=(2000, 1))
    a = 0.5 * rng.choice([-1.0, 1.0], size=(2000, 1))
    numbers = dict(n_iterations=2000, batch_size=128, learning_rate=1e-3, seed=0)

    regression = Regression(1, 1, hidden=(32,))
    theta, _ = train(regression.loss, regression.init(), z, a, **numbers)
    mean = regression.sample(theta, np.zeros(1), CounterKey(0, 0))

    diffusion = Diffusion(1, 1, hidden=(64, 64))
    theta, _ = train(diffusion.loss, diffusion.init(), z, a, **numbers)
    draws = np.array(
        [diffusion.sample(theta, np.zeros(1), CounterKey(0, k))[0] for k in range(200)]
    )

    assert abs(mean[0]) < 0.15
    assert np.mean(np.abs(np.abs(draws) - 0.5) < 0.15) > 0.7
    assert 0.3 < np.mean(draws > 0) < 0.7


# The receding-horizon policy


@pytest.mark.parametrize("backend", ["numpy", "jax"])
def test_a_sequence_is_drawn_every_m_ticks_and_applied_in_order(backend):
    problem = robot_problem()
    planner = ImitationLearningPlanner(problem, by_hand(problem, 1), n_iterations=1)
    model = Diffusion(2, 8, hidden=(8,))
    policy = SequencePolicy(
        planner.actor, model, model.init(), n_steps=4, n_applied=3, dt=DT, seed=1
    )
    evaluator = policy.compile(backend=backend)

    # The loop's clock starts away from zero, off the grid of the predictions
    t0 = 0.5
    x = np.array(policy.x0)
    y = np.array([0.3, -0.1])
    applied = []
    for k in range(6):
        applied.append(np.asarray(evaluator.outputs(x, y, k, t0=t0)["u"]))
        x = evaluator.step(x, y, k, t0=t0)

    first, second = (
        policy.predictor.predict(None, y, t0 + 3 * i * DT).reshape(4, 2)
        for i in range(2)
    )
    assert np.allclose(applied, np.concatenate([first[:3], second[:3]]), atol=1e-6)
    assert not np.allclose(first, second)


def test_the_model_runs_once_per_sequence_and_the_diagram_shows_its_two_blocks():
    problem = robot_problem()
    solution = ImitationLearningPlanner(
        problem,
        by_hand(problem, 1),
        method="diffusion",
        n_steps=4,
        n_applied=3,
        n_iterations=1,
    ).solve()
    policy = solution.controller
    draws = []
    sample = policy.predictor.model.sample
    policy.predictor.model.sample = lambda *args: draws.append(1) or sample(*args)
    evaluator = policy.compile()
    draws.clear()

    evaluator.rollout(policy.x0, np.zeros((6, 2)))

    assert len(draws) == 2
    assert list(policy.subsystems) == ["predictor", "follower"]


@pytest.mark.parametrize(
    "options, message",
    [
        (dict(n_steps=2, n_applied=3), "n_applied"),
        (dict(n_steps=1, n_applied=3), "n_applied"),
        (dict(method="cloning"), "method"),
        (dict(validation_fraction=1.0), "validation_fraction"),
    ],
)
def test_options_no_policy_can_run_are_refused_before_the_training(options, message):
    problem = robot_problem()

    with pytest.raises(ValueError, match=message):
        ImitationLearningPlanner(problem, by_hand(problem, 1), **options)


def test_demonstrations_on_a_period_no_clock_holds_are_refused():
    t = np.arange(5) / 30
    demonstration = Trajectory(t=t, x=np.zeros((2, 5)), u=np.zeros((2, 5)))

    with pytest.raises(ValueError, match="nanoseconds"):
        ImitationLearningPlanner(robot_problem(), [demonstration])


# The planner


@pytest.mark.parametrize(
    "options",
    [
        dict(),
        dict(n_steps=4, n_applied=2),
        dict(method="diffusion", n_steps=4, n_applied=2),
    ],
)
def test_the_fitted_policy_reaches_the_goal(options):
    problem = robot_problem()
    demonstrations = collect_demonstrations(problem, Law(1.5), 20, dt=DT)

    solution = ImitationLearningPlanner(
        problem, demonstrations, n_iterations=1500, **options
    ).solve()
    evaluation = problem.evaluate(solution, n_trials=20, key=1)

    assert solution.record.success
    assert solution.dt == pytest.approx(DT)
    assert np.mean(evaluation.reached) >= 0.9


def test_the_loss_on_held_out_runs_shows_an_overfitted_policy():
    problem = robot_problem()
    rng = np.random.default_rng(0)

    # Inputs that no function of the state predicts, on ten runs
    runs = [
        Trajectory(
            t=DT * np.arange(6),
            x=rng.uniform(-1.0, 1.0, (2, 6)),
            u=rng.uniform(-2.0, 2.0, (2, 6)),
        )
        for _ in range(10)
    ]
    record = ImitationLearningPlanner(problem, runs, n_iterations=2000).solve().record

    assert record.n_held_out == 1
    assert record.n_pairs == 9 * 5
    assert record.validation_loss > 3.0 * np.mean(record.history[-100:])
    assert "held-out" in str(record)


@pytest.mark.parametrize(
    "n_runs, fraction, n_held_out", [(1, 0.1, 0), (2, 0.1, 1), (4, 0.5, 2), (4, 0.0, 0)]
)
def test_whole_runs_are_held_out_and_one_is_left_to_train_on(
    n_runs, fraction, n_held_out
):
    problem = robot_problem()
    planner = ImitationLearningPlanner(
        problem,
        by_hand(problem, n_runs),
        method="diffusion",
        validation_fraction=fraction,
        n_iterations=1,
    )

    record = planner.solve().record

    assert record.n_held_out == n_held_out
    assert record.n_pairs == (n_runs - n_held_out) * 20
    assert (record.validation_loss is None) == (n_held_out == 0)


def test_a_state_without_bounds_is_reported_unless_features_scale_it():
    problem = robot_problem()
    runs = by_hand(problem, 1)

    with pytest.warns(UserWarning, match="not scaled.*x, y"):
        ImitationLearningPlanner(problem, runs)

    with warnings.catch_warnings():
        warnings.simplefilter("error", UserWarning)
        ImitationLearningPlanner(problem, runs, features=lambda x: x / 2.0)
        problem.sys.state.lower = np.array([-2.0, -2.0])
        problem.sys.state.upper = np.array([2.0, 2.0])
        ImitationLearningPlanner(problem, runs)


def test_a_second_solve_leaves_the_first_solution():
    problem = robot_problem()
    planner = ImitationLearningPlanner(problem, by_hand(problem, 2), n_iterations=20)
    x = np.array([0.5, 0.3])

    first = planner.solve()
    u = first.controller.source.action(x)
    params = planner.params
    params["method"]["learning_rate"] = 1e-2
    second = planner.solve(params=params)

    assert np.array_equal(first.controller.source.action(x), u)
    assert not np.allclose(second.controller.source.action(x), u)
    assert planner.learning_rate == 1e-3


def test_only_the_command_port_is_cloned():
    from minilink.core.system import DynamicSystem

    class Pushed(DynamicSystem):
        def __init__(self):
            super().__init__(state_dim=1, output_dim=1, expose_state=True)
            self.add_input_port("u", dim=1, lower=-2.0, upper=2.0)
            self.add_input_port("d", dim=1, lower=-1.0, upper=1.0)

        def f(self, x, u, t=0.0, params=None):
            return u[:1] + u[1:]

    plant = Pushed()
    problem = PlanningProblem(
        plant, x0=Uniform([-1.0], [1.0]), U=plant.input_box, horizon=1.0
    )
    t = DT * np.arange(5)
    x = np.ones((1, 5))
    demonstration = Trajectory(t=t, x=x, u=np.stack([-np.ones(5), np.ones(5)]))

    solution = ImitationLearningPlanner(
        problem, [demonstration], n_iterations=500
    ).solve()

    assert np.allclose(solution.controller.source.action(x[:, 0]), [-1.0], atol=0.1)


@pytest.mark.parametrize("demonstrations, message", [([], "at least one")])
def test_bad_demonstrations_are_refused(demonstrations, message):
    with pytest.raises(ValueError, match=message):
        ImitationLearningPlanner(robot_problem(), demonstrations)
