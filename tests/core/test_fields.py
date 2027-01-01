"""Fields, grids, shapes and paths."""

import numpy as np
import pytest
from scipy.interpolate import RegularGridInterpolator

from minilink.control.design import lqr_gain_schedule
from minilink.core import BoxSet
from minilink.core.backends import require_jax, require_jax_numpy
from minilink.core.fields import EllipsoidSet, FieldSet, GridField, QuadraticField
from minilink.core.geometry import Box, DistanceGrid, Sphere, Union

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


def test_a_non_symmetric_matrix_and_a_band_called_an_ellipsoid_are_refused():
    with pytest.raises(ValueError, match="symmetric"):
        QuadraticField(np.zeros(2), np.array([[1.0, 2.0], [0.0, 1.0]]))
    V = QuadraticField(CENTER, P)
    with pytest.raises(ValueError, match="level"):
        EllipsoidSet(V, 0.5, None)
    with pytest.raises(ValueError, match="level"):
        EllipsoidSet(V, None, -1.0)


def test_a_box_drawn_with_no_key_is_its_center():
    """No key, no draw: a box answers its center, as a uniform law does."""
    box = BoxSet([-1.0, 0.0], [3.0, 2.0])

    np.testing.assert_allclose(box.sample(None), [1.0, 1.0])
    np.testing.assert_allclose(box.sample(None, n=3), [[1.0, 1.0]] * 3)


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


LEVELS = [
    np.linspace(-1.0, 2.0, 7),
    np.array([0.0, 0.5, 1.5, 3.0]),
    np.linspace(-2.0, 2.0, 5),
]
TABLE = np.random.default_rng(0).normal(size=(7, 4, 5))


def inside_points(n=60, seed=1):
    rng = np.random.default_rng(seed)
    return np.column_stack([rng.uniform(level[0], level[-1], n) for level in LEVELS])


def test_linear_and_nearest_read_as_scipy_inside_the_grid():
    X = inside_points()
    for method in ("linear", "nearest"):
        V = GridField(LEVELS, TABLE, method=method)
        reference = RegularGridInterpolator(tuple(LEVELS), TABLE, method=method)(X)

        np.testing.assert_allclose(V.value(X), reference, rtol=1e-12, atol=1e-12)
        assert np.ndim(V(X[0])) == 0
        np.testing.assert_allclose(V(X[0]), reference[0], rtol=1e-12, atol=1e-12)


def test_a_spline_reads_as_scipy():
    X = inside_points()
    V = GridField(LEVELS, TABLE, method="cubic")
    reference = RegularGridInterpolator(tuple(LEVELS), TABLE, method="cubic")(X)

    np.testing.assert_allclose(V.value(X), reference, rtol=1e-12)
    assert np.ndim(V(X[0])) == 0
    assert V(X[0]) == pytest.approx(reference[0], rel=1e-12)


def test_the_gradient_is_the_cells_multilinear_one():
    V = GridField(LEVELS, TABLE)
    x = np.array([0.23, 0.71, -0.37])
    eps = 1e-7
    numeric = np.array(
        [(V(x + eps * e) - V(x - eps * e)) / (2 * eps) for e in np.eye(3)]
    )

    np.testing.assert_allclose(V.gradient(x), numeric, rtol=1e-6, atol=1e-8)
    assert V.gradient(inside_points(5)).shape == (5, 3)


def test_a_time_axis_reads_linearly_and_holds_past_its_ends():
    t = np.array([0.0, 1.0, 3.0])
    values = np.stack([TABLE, 2.0 * TABLE, -TABLE])
    V = GridField(LEVELS, values, t=t)
    x = inside_points(1)[0]
    V0 = GridField(LEVELS, TABLE)(x)

    assert V(x, t=0.0) == pytest.approx(V0)
    assert V(x, t=0.5) == pytest.approx(1.5 * V0)
    assert V(x, t=2.0) == pytest.approx(0.5 * V0)
    assert V(x, t=10.0) == pytest.approx(-V0)
    assert V(x, t=-1.0) == pytest.approx(V0)


def test_bad_shapes_and_methods_are_refused():
    with pytest.raises(ValueError, match="shape"):
        GridField(LEVELS, TABLE[:, :, :3])
    with pytest.raises(ValueError, match="increasing"):
        GridField([np.array([0.0, 0.0, 1.0])], np.zeros(3))
    with pytest.raises(ValueError, match="method"):
        GridField(LEVELS, TABLE, method="spline")


# The planners' cost-to-go


def test_construction_validation():
    with pytest.raises(ValueError):
        Sphere([0.0, 0.0], -1.0)
    with pytest.raises(ValueError):
        Box(lower=[1.0, 1.0], upper=[0.0, 0.0])
    with pytest.raises(ValueError):
        Union(())


def test_the_round_shapes_and_the_box_give_the_norm_to_the_last_bit():
    from minilink.core.geometry.shapes import Box, Sphere
    from minilink.core.sets import BallSet

    center = np.array([1.0, -0.5])
    ball = BallSet(center, 0.3)
    sphere = Sphere((1.0, -0.5), 0.3)
    box = Box((0.0, -1.0), (2.0, 0.0))
    points = np.random.default_rng(0).normal(size=(200, 2)) * 3.0

    for p in points:
        assert ball.margin(p)[0] == 0.3 - np.linalg.norm(p - center)
        assert sphere.sdf(p) == np.linalg.norm(p - center) - 0.3
        d = np.maximum(np.array([0.0, -1.0]) - p, p - np.array([2.0, 0.0]))
        outside = np.linalg.norm(np.maximum(d, 0.0))
        assert box.sdf(p) == outside + min(np.max(d), 0.0)


def disc_table(cell=0.1):
    """A disc's signed distance tabulated at the centres of a grid of ``cell``, and the disc."""
    disc = Sphere(np.array([0.33, -0.17]), 1.5)
    origin = np.array([-3.0, -3.0])
    centres = origin[0] + (np.arange(60) + 0.5) * cell
    X, Y = np.meshgrid(centres, centres)
    values = np.hypot(X - disc.center[0], Y - disc.center[1]) - disc.radius
    return disc, DistanceGrid(values, (*origin, 0.0), cell)


def test_a_tabulated_disc_is_the_disc_within_a_cell():
    disc, grid = disc_table()
    rng = np.random.default_rng(0)
    points = rng.uniform(-2.5, 2.5, size=(500, 2))

    assert grid.dim == 2
    exact = np.array([disc.sdf(point) for point in points])
    assert np.max(np.abs(grid.sdf(points) - exact)) < 0.5 * grid.cell
    # At a centre the table is read as it is; past the outer centres the edge is
    # held, or the number given
    origin = grid.pose[:2]
    centre = origin + (np.array([5, 7]) + 0.5) * grid.cell
    assert grid.sdf(centre) == pytest.approx(grid.values[7, 5])
    assert grid.sdf(np.array([50.0, 0.0])) == pytest.approx(
        grid.sdf(np.array([2.95, 0.0]))
    )
    free = DistanceGrid(grid.values, grid.pose, grid.cell, outside=9.0)
    assert free.sdf(np.array([50.0, 0.0])) == 9.0
    assert free.sdf(centre) == grid.sdf(centre)
    assert grid.contains(np.array([0.33, -0.17]))
    assert not grid.contains(np.array([2.5, 2.5]))
    # A shape like any other: in a union, inflated
    both = grid | Sphere(np.array([2.5, 2.5]), 0.2)
    assert both.contains(np.array([2.5, 2.5]))
    assert grid.inflate(0.3).sdf(points[0]) == pytest.approx(grid.sdf(points[0]) - 0.3)

    # The same table turned about its corner reads the turned point
    theta = 0.7
    R = np.array([[np.cos(theta), -np.sin(theta)], [np.sin(theta), np.cos(theta)]])
    turned = DistanceGrid(grid.values, (*origin, theta), grid.cell)
    q = points[:20]
    assert np.allclose(turned.sdf(origin + (q - origin) @ R.T), grid.sdf(q))

    with pytest.raises(ValueError, match="at least 2"):
        DistanceGrid(np.zeros((1, 5)))


def test_a_tabulated_disc_is_drawn_by_its_boundary():
    from minilink.planning.spatial.plotting import plot_scene
    from minilink.planning.spatial.scene import Scene

    disc, grid = disc_table()

    # One closed curve, on the disc's circle within a cell
    (curve,) = grid.outlines()
    x, y = curve
    assert (x[0], y[0]) == (x[-1], y[-1])
    radius = np.hypot(x - disc.center[0], y - disc.center[1])
    assert np.max(np.abs(radius - disc.radius)) < 0.5 * grid.cell
    # Grown by a margin, its level at the margin
    (grown,) = grid.outlines(level=0.3)
    radius = np.hypot(grown[0] - disc.center[0], grown[1] - disc.center[1])
    assert np.max(np.abs(radius - disc.radius - 0.3)) < 0.5 * grid.cell

    # A solid that reaches the table's border is closed along it
    wall = DistanceGrid(np.tile(np.linspace(-1.0, 1.0, 8), (8, 1)), cell=0.5)
    (curve,) = wall.outlines()
    assert (curve[0][0], curve[1][0]) == (curve[0][-1], curve[1][-1])

    # A scene holding it is plotted, and drawn in an animation
    scene = Scene(obstacles=[grid, grid.inflate(0.2)])
    result = plot_scene(scene, show=False)
    assert result.figure is not None
    skin = scene.as_visualizer().get_kinematic_geometry()
    assert len(next(iter(skin.values()))) == 2
