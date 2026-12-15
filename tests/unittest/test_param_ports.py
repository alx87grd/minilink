"""A block's numbers read from input ports: ``block.param_ports({leaf: port})``."""

import copy
import pickle

import numpy as np
import pytest

from minilink import (
    PI,
    DiagramSystem,
    Gain,
    Integrator,
    Pendulum,
    PurePursuit,
    Stanley,
)
from minilink.core.geometry.paths import from_waypoints

S = np.linspace(0.0, 20.0, 41)
CURVE = np.column_stack([S, 0.1 * S**1.5])
POSE_SPEED = np.array([1.0, 0.5, 0.1, 5.0])


def limited_pi():
    """A PI whose upper limit arrives on the port ``u_max``."""
    pi = PI(Kp=2.0, Ki=1.0, ports="reference", u_min=-5.0, u_max=5.0)
    return pi.param_ports({"u_max": "u_max"})


def command_of(block, x, u):
    return np.asarray(block.outputs["u"].compute(x, u, 0.0))


# The equations


@pytest.mark.parametrize(
    "law, kw",
    [(PurePursuit, dict(wheelbase=2.0, lookahead=3.0)), (Stanley, dict(gain=2.0))],
)
def test_a_law_on_a_path_port_is_the_law_built_on_that_path(law, kw):
    bound = law(from_waypoints(CURVE), state_dim=4, **kw).param_ports(
        {"path.waypoints": "waypoints"}
    )

    assert {k: v.dim for k, v in bound.inputs.items()} == {"y": 4, "waypoints": 82}
    assert bound.outputs["u"].dependencies == ("y", "waypoints")
    for waypoints in (CURVE, CURVE + np.array([0.0, 0.7])):
        plain = law(from_waypoints(waypoints), state_dim=4, **kw)
        u = np.concatenate([POSE_SPEED, waypoints.reshape(-1)])
        assert np.array_equal(
            command_of(bound, None, u), command_of(plain, None, POSE_SPEED)
        )


def test_a_limit_on_a_port_saturates_the_command_and_holds_the_integrator():
    pi = limited_pi()
    x = np.zeros(1)

    assert command_of(pi, x, np.array([10.0, 0.0, 3.0])) == pytest.approx(3.0)
    assert command_of(pi, x, np.array([10.0, 0.0, 9.0])) == pytest.approx(9.0)
    assert pi.f(x, np.array([10.0, 0.0, 3.0]), 0.0) == pytest.approx(0.0)
    assert pi.f(x, np.array([1.0, 0.0, 3.0]), 0.0) == pytest.approx(1.0)


def test_a_plant_whose_mass_is_on_a_port_is_the_plant_at_that_mass():
    bound = Pendulum().param_ports({"m": "m_hat"})
    heavy = Pendulum()
    heavy.params["m"] = 3.0
    x = np.array([0.7, -0.2])

    assert bound.m == 2 and bound.source.m == 1
    assert np.allclose(
        bound.f(x, np.array([0.4, 3.0]), 0.0), heavy.f(x, np.array([0.4]), 0.0)
    )
    assert not np.allclose(
        bound.f(x, np.array([0.4, 1.0]), 0.0), heavy.f(x, np.array([0.4]), 0.0)
    )


def test_the_views_h_is_the_sources_at_the_ports_value():
    view = Gain(2.0 * np.eye(2)).param_ports({"K": "K"})
    u = np.array([1.0, 2.0])
    K = np.array([[3.0, 0.0], [0.0, 3.0]])

    y = view.h(np.zeros(0), np.concatenate([u, K.ravel()]), 0.0)

    np.testing.assert_allclose(y, K @ u)
    np.testing.assert_allclose(
        y, view.outputs["y"].compute(np.zeros(0), np.concatenate([u, K.ravel()]), 0.0)
    )


def test_the_command_differentiates_through_the_port():
    jax = pytest.importorskip("jax")
    jnp = jax.numpy
    pi = limited_pi()

    def command(u_max):
        u = jnp.stack([10.0, 0.0, u_max])
        return pi.outputs["u"].compute(jnp.zeros(1), u, 0.0)[0]

    assert float(jax.grad(command)(3.0)) == pytest.approx(1.0)
    assert float(jax.grad(command)(30.0)) == pytest.approx(0.0)


# The view and its source


def test_the_source_is_unchanged_and_its_numbers_are_the_views():
    source = PI(Kp=2.0, Ki=1.0, ports="reference", u_min=-5.0, u_max=5.0)
    view = source.param_ports({"u_max": "u_max"})

    assert list(source.inputs) == ["r", "y"]
    assert source.outputs["u"].dependencies == ("r", "y")
    assert view.params is source.params
    view.params["Kp"] = 0.5
    assert command_of(view, np.zeros(1), np.array([1.0, 0.0, 9.0])) == pytest.approx(
        0.5
    )


def test_an_unwired_port_reads_the_leaf_live():
    pi = limited_pi()
    assert pi.u_nominal[2] == 5.0

    pi.params["u_max"] = 1.0
    assert pi.u_nominal[2] == 1.0
    u = pi.u_nominal + np.array([10.0, 0.0, 0.0])
    assert command_of(pi, np.zeros(1), u) == pytest.approx(1.0)


def test_a_copy_reads_its_own_numbers():
    pi = limited_pi()
    twin = copy.deepcopy(pi)
    twin.params["Kp"] = 0.1
    u = np.array([1.0, 0.0, 9.0])

    assert command_of(pi, np.zeros(1), u) == pytest.approx(2.0)
    assert command_of(twin, np.zeros(1), u) == pytest.approx(0.1)
    assert twin.source is not pi.source


def test_it_pickles():
    pi = pickle.loads(pickle.dumps(limited_pi()))
    assert command_of(pi, np.zeros(1), np.array([10.0, 0.0, 3.0])) == pytest.approx(3.0)


def test_port_names_are_checked():
    pi = PI(Kp=2.0, Ki=1.0, ports="reference", u_min=-5.0, u_max=5.0)
    with pytest.raises(ValueError):
        pi.param_ports({"u_max": "r"})
    with pytest.raises(ValueError):
        pi.param_ports({"u_max": "limit", "u_min": "limit"})
    with pytest.raises(KeyError):
        pi.param_ports({"no_such_number": "p"})
    with pytest.raises(TypeError, match="on a clock"):
        (pi % 0.1).param_ports({"u_max": "u_max"})
    with pytest.raises(TypeError, match="is a diagram"):
        (pi >> Integrator()).param_ports({"Kp": "Kp"})


# In the library's tools


def test_on_a_clock_and_renamed():
    pi = limited_pi().rename_ports(u_max="F_max") % 0.1
    u = np.array([10.0, 0.0, 3.0])

    assert list(pi.inputs) == ["r", "y", "F_max"]
    assert pi.outputs["u"].dependencies == ("r", "y", "F_max")
    assert command_of(pi, np.zeros(1), u) == pytest.approx(3.0)
    assert pi.step(np.zeros(1), u, 0) == pytest.approx(0.0)
    assert pi.step(np.zeros(1), np.array([1.0, 0.0, 3.0]), 0) == pytest.approx(0.1)


@pytest.mark.parametrize("backend", ["numpy", "jax"])
def test_a_loop_runs_on_the_ports_value(backend):
    if backend == "jax":
        pytest.importorskip("jax")

    def y_end(u_max):
        loop = DiagramSystem()
        loop.add_subsystem(limited_pi(), "pi")
        loop.add_subsystem(Integrator(), "plant")
        loop.connect("pi", "u", "plant", "u")
        loop.connect("plant", "y", "pi", "y")
        loop.expose("r", "u_max")
        loop.inputs["r"].nominal_value = np.array([1.0])
        loop.inputs["u_max"].nominal_value = np.array([u_max])
        traj = loop.compute_trajectory(tf=2.0, backend=backend)
        return float(np.asarray(traj.x)[-1, -1])

    assert y_end(0.2) == pytest.approx(0.4, abs=1e-6)
    assert y_end(5.0) > 1.0


def test_the_port_is_a_direct_feedthrough():
    loop = DiagramSystem()
    loop.add_subsystem(limited_pi(), "pi")
    loop.add_subsystem(Integrator(), "plant")
    loop.connect("pi", "u", "plant", "u")
    loop.connect("plant", "y", "pi", "u_max")
    loop.check_algebraic_loops()

    from minilink import Gain

    loop = DiagramSystem()
    loop.add_subsystem(limited_pi(), "pi")
    loop.add_subsystem(Gain(np.eye(1)), "gain")
    loop.connect("pi", "u", "gain", "u")
    loop.connect("gain", "y", "pi", "u_max")
    with pytest.raises(RuntimeError):
        loop.check_algebraic_loops()
