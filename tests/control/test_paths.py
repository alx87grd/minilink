"""Path-tracking laws."""

import numpy as np
import pytest

from minilink.control import HeadingController, LineOfSight, PurePursuit, Stanley
from minilink.core.backends import configure_jax
from minilink.core.geometry import (
    circuit_waypoints,
    from_waypoints,
    is_closed,
    resample,
)

WHEELBASE = 0.34
LOOKAHEAD = 0.6


def state_at(x, y, theta, speed, dim=9):
    """Vehicle state in the minilink layout ``[x, y, theta, vx, ...]``."""
    state = np.zeros(dim)
    state[0], state[1], state[2], state[3] = x, y, theta, speed

    return state


def straight_path(length=10.0, n_points=51):
    """An open path along ``y = 0``, from the origin forward."""
    waypoints = np.column_stack(
        [np.linspace(0.0, length, n_points), np.zeros(n_points)]
    )

    return from_waypoints(waypoints)


def circle_path(radius, n_points=3601):
    """A closed path on a circle centred on the origin, counter-clockwise."""
    angles = np.linspace(0.0, 2.0 * np.pi, n_points, endpoint=False)
    waypoints = radius * np.column_stack([np.cos(angles), np.sin(angles)])

    return from_waypoints(waypoints, closed=True)


# The path


def test_circuit_is_a_closed_loop_with_even_spacing():
    """Waypoints go once around, evenly spaced, with no repeated point."""
    path = circuit_waypoints(length=10.0, width=6.0, radius=1.5, spacing=0.2)

    steps = np.linalg.norm(np.diff(path, axis=0), axis=1)

    assert steps.min() > 0.0
    assert steps.max() == pytest.approx(steps.min(), rel=2e-3)
    assert steps.max() == pytest.approx(0.2, rel=0.05)
    assert np.linalg.norm(path[-1] - path[0]) == pytest.approx(steps[0], rel=2e-3)
    assert path[:, 0].max() == pytest.approx(5.0, abs=0.05)
    assert path[:, 1].max() == pytest.approx(3.0, abs=0.05)


def test_a_loop_is_read_as_closed_and_a_line_as_open():
    """The closing gap tells the two apart; a path is open unless told it loops."""
    line = np.column_stack([np.linspace(0.0, 10.0, 51), np.zeros(51)])

    assert is_closed(circuit_waypoints()) is True
    assert is_closed(line) is False
    assert from_waypoints(circuit_waypoints()).closed is False
    assert from_waypoints(circuit_waypoints(), closed=True).closed is True


def test_a_resampled_line_keeps_its_ends_and_steps_evenly():
    """An open polyline: both ends kept, equal steps near the spacing, the same curve."""
    corner = np.array([[0.0, 0.0], [3.0, 0.0], [3.0, 4.0]])

    waypoints = resample(corner, 0.45)
    steps = np.linalg.norm(np.diff(waypoints, axis=0), axis=1)
    path = from_waypoints(corner)

    assert waypoints[0] == pytest.approx(corner[0], abs=0.0)
    assert waypoints[-1] == pytest.approx(corner[-1], abs=0.0)
    assert len(steps) == round(7.0 / 0.45)
    assert steps.max() == pytest.approx(7.0 / len(steps), rel=1e-12)
    assert max(path.distance(w) for w in waypoints) < 1e-12


def test_a_path_needs_at_least_two_points():
    """A malformed path is refused at construction, not at the first solver step."""
    with pytest.raises(ValueError):
        from_waypoints(np.zeros((1, 2)))


def test_an_open_path_holds_its_ends():
    """Past either end of an open path, the point is that end."""
    line = straight_path()

    assert line.at(-1.0) == pytest.approx([0.0, 0.0])
    assert line.at(15.0) == pytest.approx([10.0, 0.0])


# Pure pursuit


def test_pursuit_target_is_the_point_the_steer_aims_at():
    """``target`` is one lookahead past the rear axle's projection, and the steer's arc."""
    law = PurePursuit(
        straight_path(),
        wheelbase=WHEELBASE,
        lookahead=1.0,
        lookahead_gain=0.5,
        rear_offset=0.17,
    )
    state = state_at(2.17, 0.25, 0.0, 2.0)

    target = law.target(np.zeros(0), state)
    delta = law.ctl(np.zeros(0), state)

    # the rear axle (2, 0.25) projects to (2, 0), and L_d = 1 + 0.5 * 2 = 2 m further on
    x_t, y_t = 2.0, -0.25
    assert target == pytest.approx([4.0, 0.0], abs=1e-12)
    assert delta[0] == pytest.approx(
        np.arctan(WHEELBASE * 2.0 * y_t / (x_t**2 + y_t**2)), rel=1e-12
    )


# Refusals


@pytest.mark.parametrize(
    ("build", "name"),
    [
        (lambda path: PurePursuit(path, wheelbase=0.0), "wheelbase"),
        (lambda path: PurePursuit(path, lookahead=0.0), "lookahead"),
        (lambda path: Stanley(path, gain=-1.0), "gain"),
        (lambda path: Stanley(path, softening=0.0), "softening"),
        (lambda path: LineOfSight(path, lookahead=0.0), "lookahead"),
        (lambda path: LineOfSight(path, lookahead=-1.0), "lookahead"),
        (lambda path: HeadingController(gain=0.0), "gain"),
        (lambda path: HeadingController(wheelbase=0.0), "wheelbase"),
        (lambda path: HeadingController(softening=-0.5), "softening"),
    ],
)
def test_the_laws_refuse_numbers_they_divide_by_or_read_the_sign_of(build, name):
    """A zero or negative length, speed or gain is refused at construction, by name."""
    with pytest.raises(ValueError, match=name):
        build(straight_path())


# The drawing


@pytest.mark.parametrize("rear_offset", [0.0, 0.17])
def test_the_pursuit_arc_runs_from_the_rear_axle_to_the_target(rear_offset):
    """Off the end stops, the drawn arc starts at the rear axle and ends on the target."""
    path = circle_path(3.0)
    law = PurePursuit(path, wheelbase=WHEELBASE, rear_offset=rear_offset)
    state = state_at(3.0 + 0.2, 0.0, 0.5 * np.pi + 0.1, 2.0)

    arc, aim = law.get_dynamic_geometry(np.zeros(0), state)["world"]

    rear_axle = state[0:2] - rear_offset * np.array(
        [np.cos(state[2]), np.sin(state[2])]
    )
    s, _ = path.project(rear_axle)
    target = path.at(s + LOOKAHEAD + 0.25 * 2.0)
    assert abs(law.ctl(np.zeros(0), state)[0]) < law.params["delta_max"]
    assert arc.pts[0, :2] == pytest.approx(rear_axle, abs=1e-12)
    assert arc.pts[-1, :2] == pytest.approx(target, abs=1e-9)
    assert aim.pt[:2] == pytest.approx(target)


def test_the_stanley_segment_ends_on_the_projection():
    """The drawn cross-track segment joins the front axle to its projection."""
    law = Stanley(straight_path(), front_offset=0.17)

    segment, foot = law.get_dynamic_geometry(np.zeros(0), state_at(2.0, 0.3, 0.0, 3.0))[
        "world"
    ]

    assert segment.pts[0, :2] == pytest.approx([2.17, 0.3])
    assert segment.pts[1, :2] == pytest.approx([2.17, 0.0])
    assert foot.pt[:2] == pytest.approx([2.17, 0.0])


def test_the_line_of_sight_ends_down_the_path():
    """The drawn line of sight runs from the control point to Δ down the tangent."""
    law = LineOfSight(straight_path(), lookahead=1.5)

    sight, point = law.get_dynamic_geometry(np.zeros(0), state_at(2.0, 0.4, 0.0, 3.0))[
        "world"
    ]

    assert sight.pts[0, :2] == pytest.approx([2.0, 0.4])
    assert sight.pts[1, :2] == pytest.approx([3.5, 0.0])
    assert point.pt[:2] == pytest.approx([3.5, 0.0])


# Backends


LAWS = {
    "pursuit": lambda path: PurePursuit(path, wheelbase=WHEELBASE, rear_offset=0.17),
    "stanley": lambda path: Stanley(path, front_offset=0.17),
    "line of sight": lambda path: LineOfSight(path, lookahead=1.0),
}


@pytest.mark.jax
@pytest.mark.parametrize("law", sorted(LAWS))
@pytest.mark.parametrize("where", ["corner", "seam", "off the path"])
def test_the_laws_trace_under_jax(law, where):
    """Each law runs inside a compiled loop with the same number out, the path's
    numbers traced too, and a finite gradient with respect to the waypoints."""
    jax = pytest.importorskip("jax")
    configure_jax(enable_x64=True)
    jnp = jax.numpy
    waypoints = circuit_waypoints(length=8.0, width=6.0, radius=1.5)
    block = LAWS[law](from_waypoints(waypoints, closed=True))
    poses = {
        "corner": state_at(waypoints[20, 0], waypoints[20, 1], 1.2, 3.0),
        "seam": state_at(waypoints[-1, 0], waypoints[-1, 1], 1.5708, 3.0),
        "off the path": state_at(waypoints[0, 0], waypoints[0, 1] + 0.2, 0.3, 3.0),
    }
    y = poses[where]

    def steer(y, params):
        return block.ctl(jnp.zeros(0), y, params=params)[0]

    on_numpy = block.ctl(np.zeros(0), y)
    on_jax = jax.jit(steer)(jnp.asarray(y), block.params)
    gradient = jax.grad(steer, argnums=1)(jnp.asarray(y), block.params)

    assert np.isfinite(on_numpy[0])
    assert float(on_jax) == pytest.approx(float(on_numpy[0]), rel=1e-6, abs=1e-6)
    assert np.all(np.isfinite(gradient["path"]["waypoints"]))


def test_the_tangent_of_a_loop_repeats_at_every_lap():
    square = from_waypoints([[0, 0], [1, 0], [1, 1], [0, 1]], closed=True)
    np.testing.assert_allclose(square.tangent(4.5), [1.0, 0.0], atol=1e-12)
    np.testing.assert_allclose(square.tangent(-0.5), [0.0, -1.0], atol=1e-12)
