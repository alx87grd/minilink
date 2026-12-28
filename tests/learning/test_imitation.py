"""Demonstrations, cloned policies and their plots."""

import pytest

from minilink.core.trajectory import Trajectory
from minilink.learning.imitation.planner import samples_of

pytest.importorskip("jax")

import time

import numpy as np

from minilink import (
    BallSet,
    BoxSet,
    PlanningProblem,
    QuadraticCost,
    StateFeedback,
    System,
    Uniform,
)
from minilink.catalog import HolonomicMobileRobot
from minilink.learning import (
    EpisodeKeyboard,
    ImitationLearningPlanner,
    animate_denoising,
    collect_demonstrations,
    plot_denoising_field,
    plot_policy_draws,
    plot_sequence_draws,
)
from minilink.learning.imitation import (
    Diffusion,
    SequencePolicy,
)
from minilink.learning.imitation.demonstrations import sampled_at
from minilink.simulation.realtime import RealtimeInput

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


def test_a_period_the_step_does_not_divide_is_refused():
    traj = Trajectory(t=0.03 * np.arange(10), x=np.zeros((2, 10)), u=np.zeros((2, 10)))

    with pytest.raises(ValueError, match="does not divide"):
        sampled_at(traj, DT)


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


X_START = np.array([0.5, 0.5])


@pytest.fixture(scope="module")
def fitted():
    """The demonstrations of ``u = −x`` on a planar robot, and a policy of each method fitted to them."""
    plant = HolonomicMobileRobot()
    plant.inputs["u"].lower = np.array([-2.0, -2.0])
    plant.inputs["u"].upper = np.array([2.0, 2.0])
    problem = PlanningProblem(
        plant,
        x0=Uniform([-1.0, -1.0], [1.0, 1.0]),
        cost=QuadraticCost.from_system(
            plant, x_bar=np.zeros(2), Q=np.eye(2), R=np.eye(2)
        ),
        U=plant.input_box,
        X=BoxSet([-2.0, -2.0], [2.0, 2.0]),
        horizon=1.0,
    )
    expert = StateFeedback(np.eye(2), x_bar=np.zeros(2)) % DT
    demonstrations = collect_demonstrations(problem, expert, 5, dt=DT)

    def fit(method, **kwargs):
        return ImitationLearningPlanner(
            problem, demonstrations, method=method, n_iterations=200, **kwargs
        ).solve()

    return {
        "demonstrations": demonstrations,
        "diffusion": fit("diffusion", n_steps=4, n_applied=2),
        "regression": fit("regression", n_steps=4, n_applied=2),
        "feedback": fit("regression"),
    }


@pytest.mark.parametrize("method", ["diffusion", "regression"])
def test_draws_over_the_state(fitted, method):
    """Over one axis, the points of the draws over the samples of the expert; over two, the mean and the spread."""
    line = plot_policy_draws(
        fitted[method], demonstrations=fitted["demonstrations"], renderer=None
    ).spec
    plane = plot_policy_draws(
        fitted[method], y_axis=1, grid_shape=(5, 4), renderer=None
    ).spec

    n_draws = 30 if method == "diffusion" else 1
    assert [len(layer.x) for layer in line.panels[0].layers] == [50, 41 * n_draws]
    mean, spread = (panel.layers[0].z for panel in plane.panels)
    assert mean.shape == spread.shape == (4, 5)
    assert (spread.max() > 0.0) == (method == "diffusion")


def test_paths_run_the_plant_from_the_state(fitted):
    """Over two state axes, every path starts at the state and integrates its inputs: ``dx = u``."""
    solution = fitted["diffusion"]

    inputs = plot_sequence_draws(solution, X_START, renderer=None).spec
    paths = plot_sequence_draws(
        solution, X_START, x_axis=0, y_axis=1, renderer=None
    ).spec

    for k, path in enumerate(paths.panels[0].layers):
        u = inputs.panels[0].layers[k].y[::2]
        assert np.allclose(path.x, 0.5 + DT * np.append(0.0, np.cumsum(u)), atol=1e-5)


def test_nearest_demonstrations_are_drawn(fitted):
    spec = plot_sequence_draws(
        fitted["diffusion"],
        X_START,
        demonstrations=fitted["demonstrations"],
        n_nearest=3,
        n_draws=7,
        renderer=None,
    ).spec

    assert len(spec.panels[0].layers) == 3 + 7


def test_denoising_field_in_one_and_two_components(fitted):
    """One component against the angle, or the plane of two at four angles; matplotlib draws both."""
    line = plot_denoising_field(fitted["diffusion"], X_START, show=False)
    plane = plot_denoising_field(fitted["diffusion"], X_START, axes=(0, 1), show=False)

    assert len(line.spec.panels) == 1
    assert len(plane.spec.panels) == 4


def test_denoising_animation_has_a_frame_per_angle(fitted, tmp_path):
    for view in ({}, {"x_axis": 0, "y_axis": 1}):
        result = animate_denoising(
            fitted["diffusion"],
            X_START,
            demonstrations=fitted["demonstrations"],
            n_draws=3,
            show=False,
            **view,
        )
        result.save(tmp_path / "denoising.gif")
        assert (tmp_path / "denoising.gif").stat().st_size > 0


def test_views_refuse_the_policies_they_cannot_draw(fitted):
    with pytest.raises(TypeError, match="plot_control_law"):
        plot_policy_draws(fitted["feedback"])
    with pytest.raises(TypeError, match="Diffusion model"):
        plot_denoising_field(fitted["regression"], X_START)
    with pytest.raises(ValueError, match="distinct indices"):
        plot_denoising_field(fitted["diffusion"], X_START, axes=(0, 0))


def test_plot_control_law_draws_every_policy(fitted):
    for name in ("diffusion", "regression", "feedback"):
        spec = fitted[name].plot_control_law(grid_shape=(5, 5), renderer=None).spec
        assert np.isfinite(spec.panels[0].layers[0].z).all()


def test_a_sample_pairs_a_state_with_the_inputs_that_follow_it():
    traj = Trajectory(
        t=np.arange(4.0), x=[[0.0, 1.0, 2.0, 3.0]], u=[[10.0, 11.0, 12.0, 12.0]]
    )
    X, U = samples_of([traj], 2, slice(0, 1))
    np.testing.assert_array_equal(X[:, 0], [0.0, 1.0, 2.0])
    np.testing.assert_array_equal(
        U[:, :, 0], [[10.0, 11.0], [11.0, 12.0], [12.0, 12.0]]
    )


def test_a_period_holds_the_mean_of_its_own_inputs():
    traj = Trajectory(
        t=np.arange(9) * 0.1, x=np.arange(9.0)[None], u=np.arange(9.0)[None]
    )
    sampled = sampled_at(traj, 0.4)
    np.testing.assert_allclose(sampled.x, [[0.0, 4.0, 8.0]])
    np.testing.assert_allclose(sampled.u, [[1.5, 5.5, 8.0]])
