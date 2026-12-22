import numpy as np
import pytest

from minilink.core.geometry import Box, DistanceGrid, Inflated, Sphere, Union


def test_sphere_sdf_sign_and_value():
    disc = Sphere(center=[0.0, 0.0], radius=1.0)
    assert disc.dim == 2
    assert disc.sdf(np.array([0.0, 0.0])) == pytest.approx(-1.0)  # center, inside
    assert disc.sdf(np.array([1.0, 0.0])) == pytest.approx(0.0)  # boundary
    assert disc.sdf(np.array([3.0, 0.0])) == pytest.approx(2.0)  # outside


def test_box_sdf_inside_face_and_corner():
    box = Box(lower=[-1.0, -1.0], upper=[1.0, 1.0])
    assert box.sdf(np.array([0.0, 0.0])) == pytest.approx(-1.0)  # center
    assert box.sdf(np.array([1.0, 0.0])) == pytest.approx(0.0)  # face
    assert box.sdf(np.array([4.0, 0.0])) == pytest.approx(3.0)  # outside along x
    assert box.sdf(np.array([4.0, 5.0])) == pytest.approx(5.0)  # corner gap (3, 4) -> 5


def test_union_is_pointwise_min():
    a = Sphere([0.0, 0.0], 1.0)
    b = Sphere([5.0, 0.0], 1.0)
    field = a | b
    p = np.array([5.0, 0.0])

    assert isinstance(field, Union)
    assert field.sdf(p) == pytest.approx(-1.0)
    assert field.sdf(p) == pytest.approx(min(float(a.sdf(p)), float(b.sdf(p))))


def test_inflate_subtracts_radius():
    disc = Sphere([0.0, 0.0], 1.0)
    grown = disc.inflate(0.5)
    p = np.array([2.0, 0.0])

    assert isinstance(grown, Inflated)
    assert grown.sdf(p) == pytest.approx(float(disc.sdf(p)) - 0.5)


def test_contains_is_numpy_boundary():
    disc = Sphere([0.0, 0.0], 1.0)
    assert disc.contains([0.0, 0.0])
    assert not disc.contains([2.0, 0.0])


def test_construction_validation():
    with pytest.raises(ValueError):
        Sphere([0.0, 0.0], -1.0)
    with pytest.raises(ValueError):
        Box(lower=[1.0, 1.0], upper=[0.0, 0.0])
    with pytest.raises(ValueError):
        Union(())


def test_jax_twin_matches_numpy_and_traces():
    jax = pytest.importorskip("jax")
    import jax.numpy as jnp

    disc = Sphere([0.0, 0.0], 1.0)
    wall = Box([2.0, -1.0], [3.0, 1.0])
    field = disc | wall
    p = [0.5, 0.25]

    reference = float(field.sdf(np.array(p)))

    def sdf(q):
        return field.sdf(q)

    # value parity (NumPy vs JAX) and branch-free traceability (jit + grad run)
    assert float(field.sdf(jnp.array(p))) == pytest.approx(reference)
    assert float(jax.jit(sdf)(jnp.array(p))) == pytest.approx(reference)

    gradient = jax.grad(sdf)(jnp.array([0.5, 0.0]))  # interior of disc → smooth
    assert np.asarray(gradient).shape == (2,)


@pytest.mark.jax
def test_the_round_shapes_and_the_box_have_finite_gradients_inside():
    """The ball's margin, the sphere's and the box's signed distances differentiate at the centre and inside."""
    import jax

    from minilink.core.backends import configure_jax
    from minilink.core.geometry.shapes import Box, Sphere
    from minilink.core.sets import BallSet

    configure_jax(enable_x64=True)
    jnp = jax.numpy
    centre = jnp.array([1.0, -0.5])

    ball = BallSet(np.array([1.0, -0.5]), 0.3)
    sphere = Sphere((1.0, -0.5), 0.3)
    box = Box((0.0, -1.0), (2.0, 0.0))

    for grad in (
        jax.jacobian(lambda z: ball.margin(z))(centre),
        jax.grad(lambda p: sphere.sdf(p))(centre),
        jax.grad(lambda p: box.sdf(p))(centre),
        jax.grad(lambda p: box.sdf(p))(jnp.array([0.2, -0.4])),
    ):
        assert np.all(np.isfinite(np.asarray(grad)))

    np.testing.assert_allclose(
        np.asarray(jax.grad(lambda p: sphere.sdf(p))(jnp.array([2.0, -0.5]))),
        [1.0, 0.0],
    )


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


def test_a_tabulated_disc_traces_and_differentiates_in_its_point_and_its_table():
    jax = pytest.importorskip("jax")
    jnp = jax.numpy
    disc, grid = disc_table()
    p = np.array([1.4, 0.9])

    # The gradient in the point: the disc's unit normal, to the table's resolution
    normal = (p - disc.center) / np.linalg.norm(p - disc.center)
    gradient = jax.grad(lambda q: grid.sdf(q))(jnp.asarray(p))
    assert np.allclose(np.asarray(gradient), normal, atol=0.05)
    assert float(grid.sdf(jnp.asarray(p))) == pytest.approx(float(grid.sdf(p)))

    # The table and the corner are numbers: a moved grid is a new params
    moved = {**grid.params, "pose": grid.pose + np.array([1.0, 0.0, 0.0])}
    assert float(grid.sdf(p + np.array([1.0, 0.0]), params=moved)) == pytest.approx(
        float(grid.sdf(p))
    )
    d_table = jax.grad(
        lambda v: grid.sdf(jnp.asarray(p), params={**grid.params, "values": v})
    )(jnp.asarray(grid.values))
    assert float(jnp.sum(d_table)) == pytest.approx(1.0)

    # The gradient in the grid's place, the point an array of NumPy: minus the normal
    d_pose = jax.grad(lambda pose: grid.sdf(p, params={**grid.params, "pose": pose}))(
        jnp.asarray(grid.pose)
    )
    assert np.allclose(np.asarray(d_pose[:2]), -normal, atol=0.05)

    # The number past the table is a leaf too; a turned grid reads its outer centres
    turned = DistanceGrid(grid.values, (1.0, 2.0, 0.3), grid.cell, outside=9.0)
    d_outside = jax.grad(
        lambda o: turned.sdf(
            np.array([50.0, 50.0]), params={**turned.params, "outside": o}
        )
    )(9.0)
    assert float(d_outside) == 1.0
    c, s = np.cos(0.3), np.sin(0.3)
    corner_centre = np.array([1.0, 2.0]) + 0.5 * turned.cell * np.array([c - s, s + c])
    assert turned.sdf(corner_centre) == pytest.approx(turned.values[0, 0])
