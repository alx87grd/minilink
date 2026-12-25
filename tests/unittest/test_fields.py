"""The quadratic field and its ellipsoid: value, gradient, schedule, draw and box."""

import copy

import numpy as np
import pytest

from minilink.control.design import lqr_gain_schedule
from minilink.core.backends import ensure_jax_x64, require_jax, require_jax_numpy
from minilink.core.fields import EllipsoidSet, FieldSet, GridField, QuadraticField
from minilink.core.sets import BoxSet

P = np.array([[4.0, 1.0, 0.0], [1.0, 2.0, 0.5], [0.0, 0.5, 3.0]])
CENTER = np.array([0.5, -1.0, 2.0])


def numpy_value(x, center, P):
    d = np.atleast_2d(x) - center
    return np.einsum("ij,jk,ik->i", d, P, d)


def test_value_and_gradient_match_numpy_on_random_points():
    V = QuadraticField(CENTER, P)
    X = np.random.default_rng(1).normal(size=(50, 3))

    np.testing.assert_array_equal(V.value(X), numpy_value(X, CENTER, P))
    assert V(X[0]) == numpy_value(X[0], CENTER, P)[0]
    np.testing.assert_allclose(V.gradient(X[0]), 2.0 * P @ (X[0] - CENTER))


def test_the_exact_gradient_matches_central_differences():
    V = QuadraticField(CENTER, P)
    x = np.array([0.1, 0.2, -0.3])
    eps = 1e-6
    numeric = np.array(
        [(V(x + eps * e) - V(x - eps * e)) / (2 * eps) for e in np.eye(3)]
    )
    np.testing.assert_allclose(V.gradient(x), numeric, rtol=1e-6)


def test_a_shape_that_does_not_match_the_center_is_refused():
    with pytest.raises(ValueError, match="P must be"):
        QuadraticField(np.zeros(2), P)
    with pytest.raises(ValueError, match="schedule"):
        QuadraticField(np.zeros(3), P, t=np.array([0.0, 1.0]))


def test_a_schedule_reads_s_of_t_and_holds_past_its_ends():
    A = np.array([[0.0, 1.0], [0.0, 0.0]])
    B = np.array([[0.0], [1.0]])
    t, _, S = lqr_gain_schedule(A, B, np.eye(2), np.eye(1), 10 * np.eye(2), 2.0)
    V = QuadraticField(np.zeros(2), S, t=t)
    x = np.array([1.0, -0.5])

    np.testing.assert_allclose(V(x, t=t[3]), x @ S[3] @ x)
    np.testing.assert_allclose(
        V(x, t=0.5 * (t[3] + t[4])), x @ (0.5 * (S[3] + S[4])) @ x
    )
    np.testing.assert_allclose(V(x, t=5.0), x @ S[-1] @ x)
    assert isinstance(V.as_set(upper=1.0), FieldSet)
    assert not isinstance(V.as_set(upper=1.0), EllipsoidSet)


def test_the_sublevel_set_draws_inside_and_its_box_holds_every_draw():
    region = QuadraticField(CENTER, P).as_set(upper=2.0)
    points = region.sample(3, 2000)
    box = region.bounding_box()

    assert isinstance(region, EllipsoidSet)
    assert np.all(numpy_value(points, CENTER, P) <= 2.0 + 1e-12)
    assert np.all(points >= box.lower) and np.all(points <= box.upper)
    assert region.contains(points[0])
    np.testing.assert_array_equal(region.sample(None), CENTER)
    assert region.sample(3).shape == (3,)


def test_a_band_is_a_plain_field_set():
    V = QuadraticField(CENTER, P)
    band = V.as_set(lower=1.0, upper=2.0)

    assert not isinstance(band, EllipsoidSet)
    assert not band.contains(CENTER)


@pytest.mark.optional
@pytest.mark.jax
def test_value_and_gradient_trace_under_jit():
    pytest.importorskip("jax")
    jax = require_jax()
    jnp = require_jax_numpy()
    V = QuadraticField(CENTER, P)
    x = np.array([0.3, 0.1, -0.2])

    value = jax.jit(lambda z: V(z))(jnp.asarray(x))
    grad = jax.jit(jax.grad(lambda z: V(z)))(jnp.asarray(x))

    np.testing.assert_allclose(float(value), V(x), rtol=1e-14)
    np.testing.assert_allclose(np.asarray(grad), V.gradient(x), rtol=1e-14)


def test_a_non_symmetric_matrix_and_a_band_called_an_ellipsoid_are_refused():
    with pytest.raises(ValueError, match="symmetric"):
        QuadraticField(np.zeros(2), np.array([[1.0, 2.0], [0.0, 1.0]]))
    V = QuadraticField(CENTER, P)
    with pytest.raises(ValueError, match="level"):
        EllipsoidSet(V, 0.5, None)
    with pytest.raises(ValueError, match="level"):
        EllipsoidSet(V, None, -1.0)


def test_an_ellipsoid_is_built_from_its_center_matrix_and_level():
    """from_matrix(c, P, level) is {x : (x − c)ᵀ P (x − c) ≤ level}, the field's own sublevel set."""
    region = EllipsoidSet.from_matrix(CENTER, P, 2.0)
    same = QuadraticField(CENTER, P).as_set(upper=2.0)

    assert isinstance(region, EllipsoidSet) and region.level == 2.0
    for key in ("center", "P", "level"):
        np.testing.assert_array_equal(region.params[key], same.params[key])
    np.testing.assert_array_equal(region.sample(5, 4), same.sample(5, 4))
    with pytest.raises(ValueError, match="level"):
        EllipsoidSet.from_matrix(CENTER, P, -1.0)


def test_the_ellipsoid_reads_its_params_and_moves_with_them():
    region = QuadraticField(CENTER, P).as_set(upper=2.0)
    moved = copy.deepcopy(region)
    moved.params["center"] = np.zeros(3)
    moved.params["level"] = 1.0

    assert set(region.params) == {"center", "P", "level"}
    np.testing.assert_array_equal(moved.params["center"], np.zeros(3))
    assert moved.level == 1.0
    np.testing.assert_array_equal(
        region.sample(5, 4, params=moved.params), moved.sample(5, 4)
    )
    np.testing.assert_allclose(region.margin(np.zeros(3), params=moved.params), [1.0])
    assert moved.bounding_box().lower[0] < 0.0 < moved.bounding_box().upper[0]


def test_lists_are_states_too():
    V = QuadraticField(CENTER, P)
    x = [0.1, 0.2, -0.3]

    assert V(x) == V(np.asarray(x))
    np.testing.assert_array_equal(V.gradient(x), V.gradient(np.asarray(x)))


@pytest.mark.optional
@pytest.mark.jax
def test_a_jax_key_draws_jax_points_inside_the_ellipsoid():
    pytest.importorskip("jax")
    jax = require_jax()
    region = QuadraticField(CENTER, P).as_set(upper=2.0)

    points = region.sample(jax.random.PRNGKey(0), 500)

    assert not isinstance(points, np.ndarray)
    assert np.all(numpy_value(np.asarray(points), CENTER, P) <= 2.0 + 1e-9)
    assert region.sample(jax.random.PRNGKey(1)).shape == (3,)


@pytest.mark.optional
@pytest.mark.jax
def test_a_schedule_traces_in_t_and_differentiates_in_p():
    pytest.importorskip("jax")
    jax = require_jax()
    times = np.array([0.0, 1.0, 2.0])
    S = np.stack([np.eye(2), 2.0 * np.eye(2), 4.0 * np.eye(2)])
    V = QuadraticField(np.zeros(2), S, t=times)
    x = np.array([1.0, 1.0])

    value = jax.jit(lambda t: V(x, t=t))(0.5)
    dV_dt = jax.grad(lambda t: V(x, t=t))(0.5)
    dV_dP = jax.grad(
        lambda S_: V(x, t=0.5, params={"center": np.zeros(2), "P": S_, "t": times})
    )(S)

    np.testing.assert_allclose(float(value), 3.0, rtol=1e-14)
    np.testing.assert_allclose(float(dV_dt), 2.0, rtol=1e-14)
    np.testing.assert_allclose(np.asarray(dV_dP)[0], 0.5 * np.outer(x, x), rtol=1e-14)


def test_a_fields_numbers_move_its_set_and_its_cost():
    V = QuadraticField(np.zeros(2), np.eye(2))
    x = np.array([1.0, 0.0])
    moved = {"center": np.array([1.0, 0.0]), "P": np.eye(2)}
    sublevel = V.as_set(lower=0.1, upper=2.0)
    cost = V.as_cost(weight=3.0)

    assert sublevel.params["field"]["center"] is V.params["center"]
    np.testing.assert_allclose(sublevel.margin(x), [0.9, 1.0])
    np.testing.assert_allclose(
        sublevel.margin(x, params={**sublevel.params, "field": moved}), [-0.1, 2.0]
    )
    assert float(cost.g(x, np.zeros(1))) == 3.0
    assert float(cost.g(x, np.zeros(1), params={"weight": 3.0, "field": moved})) == 0.0
    moved_set = copy.deepcopy(sublevel)
    moved_set.params["field"]["center"] = moved["center"]
    assert moved_set.field.center[0] == 1.0 and V.center[0] == 0.0


def test_a_set_seen_as_a_cost_carries_the_sets_numbers():
    box = BoxSet([-1.0, -1.0], [1.0, 1.0])
    cost = box.as_cost(weight=1.0)
    x = np.array([1.5, 0.0])

    assert float(cost.g(x, np.zeros(1))) == pytest.approx(0.25)
    narrow = {
        **cost.params,
        "field": {"lower": -np.ones(2), "upper": np.array([2.0, 1.0])},
    }
    assert float(cost.g(x, np.zeros(1), params=narrow)) == 0.0


def test_a_field_with_an_upper_level_alone_is_its_sublevel_set():
    """``as_set(upper=level)`` is ``V ≤ level``: a field that goes negative keeps the points below zero."""
    from minilink.core.fields import MarginField

    clearance = MarginField(BoxSet([-1.0], [1.0]))
    x_outside = np.array([3.0])  # V = −2

    assert clearance.as_set(upper=0.5).contains(x_outside)
    assert "lower" not in clearance.as_set(upper=0.5).params
    assert not clearance.as_set().contains(x_outside)
    assert clearance.as_set(lower=0.0, upper=0.5).params["lower"] == 0.0


def test_a_box_drawn_with_no_key_is_its_center():
    """No key, no draw: a box answers its center, as a uniform law does."""
    box = BoxSet([-1.0, 0.0], [3.0, 2.0])

    np.testing.assert_allclose(box.sample(None), [1.0, 1.0])
    np.testing.assert_allclose(box.sample(None, n=3), [[1.0, 1.0]] * 3)


def test_a_summed_cost_bound_refuses_a_partial_tree():
    """A sum's bounds index their terms' numbers as ``g`` does: a tree missing a term is refused."""
    from minilink.core.costs import QuadraticCost

    total = QuadraticCost(np.eye(1), np.eye(1), np.eye(1), np.zeros(1), np.zeros(1))
    total = total + 2.0 * QuadraticCost(
        np.eye(1), np.eye(1), np.eye(1), np.ones(1), np.zeros(1)
    )
    X = BoxSet([-1.0], [1.0])
    partial = dict(list(total.params.items())[:1])

    with pytest.raises(KeyError):
        total.g_max(X, X, partial)


# The bounds and the dimension where they are known; the ball and the singleton draw


def test_an_input_box_and_a_uniform_law_read_their_bounds_and_dimension():
    from minilink import Pendulum
    from minilink.core.distributions import Uniform

    U = Pendulum().input_box
    np.testing.assert_array_equal(U.lower, U.box.lower)
    np.testing.assert_array_equal(U.upper, U.box.upper)
    assert U.dim == 1
    law = Uniform([-1.0, 0.0], [1.0, 2.0])
    np.testing.assert_array_equal(law.lower, [-1.0, 0.0])
    np.testing.assert_array_equal(law.upper, [1.0, 2.0])
    assert law.dim == 2


def test_every_set_and_field_states_its_dimension_where_it_is_known():
    from minilink.core.fields import GridField, MarginField
    from minilink.core.sets import BallSet, CallableSet, SingletonSet

    box = BoxSet(-np.ones(3), np.ones(3))
    V = QuadraticField(CENTER, P)
    known = {
        "box": box,
        "ball": BallSet(np.zeros(3), 1.0),
        "singleton": SingletonSet(np.zeros(3)),
        "intersection": box & BallSet(np.zeros(3), 1.0),
        "quadratic field": V,
        "ellipsoid": V.as_set(upper=1.0),
        "field set": V.as_set(lower=0.5, upper=1.0),
        "margin field": MarginField(box),
        "grid field": GridField([np.linspace(0.0, 1.0, 3)] * 3, np.zeros((3, 3, 3))),
    }
    for name, obj in known.items():
        assert obj.dim == 3, name
    unknown = CallableSet(margin=lambda z, t, p: z)
    assert not hasattr(unknown, "dim")
    assert not hasattr(unknown & unknown, "dim")


def test_a_ball_draws_inside_itself_and_its_center_with_no_key():
    from minilink.core.sets import BallSet

    ball = BallSet([1.0, -2.0], 0.5)
    np.testing.assert_array_equal(ball.sample(None), [1.0, -2.0])
    np.testing.assert_array_equal(ball.sample(None, n=3), np.tile([1.0, -2.0], (3, 1)))
    points = ball.sample(np.random.default_rng(0), n=500)
    assert points.shape == (500, 2)
    radii = np.linalg.norm(points - ball.center, axis=1)
    assert np.all(radii <= 0.5)
    # Uniform in a disc: P(r ≤ ρ) = (ρ / R)², half the draws inside R / √2
    assert abs(np.mean(radii <= 0.5 / np.sqrt(2.0)) - 0.5) < 0.1
    np.testing.assert_array_equal(ball.sample(3), ball.sample(3))
    assert ball.sample(3).shape == (2,)


@pytest.mark.jax
def test_a_ball_draws_on_jax_under_jit():
    jax = require_jax()
    jnp = require_jax_numpy()
    from minilink.core.sets import BallSet

    ball = BallSet([1.0, -2.0], 0.5)
    draw = jax.jit(lambda key: ball.sample(key, n=200))
    points = draw(jax.random.PRNGKey(0))
    assert isinstance(points, jnp.ndarray)
    assert points.shape == (200, 2)
    assert np.all(np.linalg.norm(np.asarray(points) - ball.center, axis=1) <= 0.5)
    assert bool(jnp.all(jax.vmap(ball.contains)(points)))


def test_a_singleton_draws_its_point_whatever_the_key():
    from minilink.core.sets import SingletonSet

    point = SingletonSet([0.3, 0.4])
    np.testing.assert_array_equal(point.sample(None), [0.3, 0.4])
    np.testing.assert_array_equal(point.sample(7, n=2), [[0.3, 0.4], [0.3, 0.4]])


def test_a_ball_is_a_start_a_problem_draws_from():
    from minilink import Pendulum, PlanningProblem
    from minilink.core.sets import BallSet

    problem = PlanningProblem(Pendulum(), x0=BallSet([0.5, 0.0], 0.1), horizon=1.0)
    starts = problem.start_law.sample(0, n=50)
    assert np.all(np.linalg.norm(starts - [0.5, 0.0], axis=1) <= 0.1)


def test_a_field_terminal_cost_is_the_weighted_shaped_field_at_the_end():
    """``h(x) = w φ(V(x))`` and ``g = 0``; the weight is a held number."""
    from minilink.core.fields import FieldTerminalCost, MarginField

    # V(x) = minᵢ mᵢ(x) on the box [−1, 1] × [−2, 2]: 0.5 at x = (0.5, 0)
    field = MarginField(BoxSet([-1.0, -2.0], [1.0, 2.0]))
    x = np.array([0.5, 0.0])

    cost = FieldTerminalCost(field, weight=3.0)
    assert cost.h(x) == pytest.approx(3.0 * 0.5)
    assert cost.g(x, np.zeros(1)) == 0.0

    shaped = FieldTerminalCost(field, weight=3.0, shaping=lambda v: v**2)
    assert shaped.h(x) == pytest.approx(3.0 * 0.5**2)

    cost.weight = 2.0
    assert cost.params["weight"] == 2.0
    assert cost.h(x) == pytest.approx(2.0 * 0.5)


@pytest.mark.jax
@pytest.mark.parametrize("kind", ["quadratic", "grid"])
def test_a_scheduled_field_differentiates_in_its_times_at_a_python_time(kind):
    """``t`` a float, the state NumPy: the gradient in the schedule's times matches central differences."""
    pytest.importorskip("jax")
    jax = ensure_jax_x64()
    times = np.array([0.0, 0.5, 1.0])
    if kind == "quadratic":
        P = np.stack([np.eye(2), 2.0 * np.eye(2), 5.0 * np.eye(2)])
        field = QuadraticField(np.array([0.1, 0.2]), P, times)
        x = np.array([1.0, -1.0])
    else:
        table = np.array([[0.0, 1.0], [2.0, 5.0], [3.0, 9.0]])
        field = GridField([np.array([0.0, 1.0])], table, times)
        x = np.array([0.3])

    def V(value):
        return field.value(x, None, 0.3, {**field.params, "t": value})

    eps = 1e-6
    central = [(V(times + eps * e) - V(times - eps * e)) / (2 * eps) for e in np.eye(3)]
    np.testing.assert_allclose(jax.grad(V)(times), central, rtol=1e-7, atol=1e-9)
