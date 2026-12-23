"""The views of a sequence policy: draws over the state, sequences from one state, the denoising field and its animation."""

import numpy as np
import pytest

pytest.importorskip("jax")

import jax.numpy as jnp  # noqa: E402

from minilink import (  # noqa: E402
    BoxSet,
    PlanningProblem,
    QuadraticCost,
    StateFeedback,
    Uniform,
)
from minilink.catalog import HolonomicMobileRobot  # noqa: E402
from minilink.core.distributions import CounterKey  # noqa: E402
from minilink.learning import (  # noqa: E402
    ImitationLearningPlanner,
    animate_denoising,
    collect_demonstrations,
    plot_denoising_field,
    plot_policy_draws,
    plot_sequence_draws,
)
from minilink.learning.imitation import Diffusion  # noqa: E402

DT = 0.1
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


def test_a_path_ends_on_the_draw_and_follows_the_field():
    """``path`` ends on ``sample``; its first step is the field's, to the first order in the angle."""
    model = Diffusion(1, 2, n_denoise=2000)
    theta = model.init()
    z = np.array([0.3])
    key = CounterKey(0, 3)

    path = np.asarray(model.path(theta, z, key))
    phis = model.angles(np)
    da = model.velocity(theta, path[0], z, phis[0])

    assert np.array_equal(path[-1], model.sample(theta, z, key))
    assert np.allclose((path[1] - path[0]) / (phis[1] - phis[0]), da, atol=1e-2)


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


def test_the_draws_shown_are_the_policy_s(fitted):
    """The first sequence of the view is the one the controller applies at tick 0."""
    solution = fitted["diffusion"]
    policy = solution.controller.source

    spec = plot_sequence_draws(solution, X_START, renderer=None).spec
    U = policy.sequence(jnp.zeros(policy.n), jnp.asarray(X_START), 0)

    assert len(spec.panels) == 2
    for i, panel in enumerate(spec.panels):
        assert np.allclose(panel.layers[0].y[::2], U[:, i], atol=1e-5)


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
