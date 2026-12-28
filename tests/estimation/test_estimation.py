"""Observers, Kalman gains, LQG."""

import numpy as np
import pytest

from minilink.analysis.linearization import linearize
from minilink.control.design import lqg, lqr, place_gain
from minilink.core.closed_loop import closed_loop
from minilink.core.roles import roles
from minilink.core.sets import BoxSet
from minilink.core.system import DynamicSystem
from minilink.dynamics.abstraction.state_space import LinearizedSystem, LTISystem
from minilink.dynamics.catalog.pendulum.pendulum import Pendulum
from minilink.estimation.design import kalman, luenberger, luenberger_gain
from minilink.estimation.observer import StateObserver

# the double integrator, position measured
A = np.array([[0.0, 1.0], [0.0, 0.0]])
B = np.array([[0.0], [1.0]])
C = np.array([[1.0, 0.0]])
POLES = [-2.0, -3.0]
L = place_gain(A.T, C.T, POLES).T  # the dual placement, written out here


def observer():
    return StateObserver(LTISystem(A, B, C), L)


def test_the_operating_point_is_an_equilibrium_of_the_estimate():
    x_bar, u_bar = np.array([0.7, 0.0]), np.array([0.0])
    model = LinearizedSystem(
        A,
        B,
        C,
        np.zeros((1, 1)),
        x_bar=x_bar,
        u_bar=u_bar,
        y_bar=C @ x_bar + 0.1,
        dx_bar=np.zeros(2),
    )
    obs = StateObserver(model, L)
    np.testing.assert_allclose(obs.params["y_bar"], C @ x_bar + 0.1)
    np.testing.assert_allclose(obs.x0, x_bar)
    dx_hat = obs.f(x_bar, np.concatenate([u_bar, C @ x_bar + 0.1]))
    np.testing.assert_allclose(dx_hat, 0.0, atol=1e-12)
    # a gain that describes no plant is refused, and a plant: the observer runs a linear model
    with pytest.raises(ValueError, match="L must be"):
        StateObserver(LTISystem(A, B, C), np.ones((3, 1)))
    with pytest.raises(TypeError, match=r"LTISystem\(A, B, C, D\) or linearize"):
        StateObserver(Pendulum(), L)


def test_an_observer_is_continuous_and_its_gain_reads_z():
    """The observer refuses a step model; the gain on its matrices has its poles in z."""
    from minilink.control.design import place
    from minilink.dynamics.abstraction.state_space import DiscreteLTISystem

    tick_law = DiscreteLTISystem(np.eye(2) + 0.1 * A, 0.1 * B, C)
    step_linearization = linearize(Pendulum() % 0.1, x_bar=np.zeros(2))
    for model in (tick_law, step_linearization):
        with pytest.raises(TypeError, match=r"a StateObserver is continuous"):
            StateObserver(model, np.ones((2, 1)))
    with pytest.raises(TypeError, match=r"observer % dt"):
        luenberger(Pendulum() % 0.1, [0.5, 0.6])

    # A gain is fine: its poles are read in z
    z_poles = [0.5, 0.6]
    L = luenberger_gain(tick_law.A(), tick_law.C(), z_poles)
    error_poles = np.linalg.eigvals(tick_law.A() - L @ tick_law.C())
    np.testing.assert_allclose(np.sort(error_poles.real), z_poles, atol=1e-10)
    K = place(tick_law, z_poles).K
    closed = np.linalg.eigvals(tick_law.A() - tick_law.B() @ K)
    np.testing.assert_allclose(np.sort(closed.real), z_poles, atol=1e-10)


def test_print_shows_the_gain_and_the_poles():
    text = str(observer())
    assert (
        "L = " in text and "poles of A − L C" in text and "-2" in text and "-3" in text
    )


# The designs: the duals of place and lqr


def test_luenberger_gain_places_the_error_poles():
    L_design = luenberger_gain(A, C, POLES)
    np.testing.assert_allclose(np.poly(A - L_design @ C), np.poly(POLES), atol=1e-9)
    np.testing.assert_allclose(L_design, place_gain(A.T, C.T, POLES).T)
    with pytest.raises(ValueError, match="not observable"):
        luenberger_gain(
            A, np.array([[0.0, 1.0]]), POLES
        )  # velocity alone hides position


def test_luenberger_on_the_plant_and_the_hat():
    obs = luenberger(LTISystem(A, B, C), POLES)
    np.testing.assert_allclose(np.sort(obs.poles.real), np.sort(POLES))
    assert obs.name == "Luenberger Observer" and obs.state.labels == [
        "x̂[0]",
        "x̂[1]",
    ]
    one_letter = LTISystem(A, B, C)
    one_letter.state.labels = ["q", "v"]
    assert luenberger(one_letter, POLES).state.labels == ["q\u0302", "v\u0302"]


class PositionSensor(DynamicSystem):
    """The double integrator measured through a sensor port named ``z``, not ``y``."""

    def __init__(self):
        super().__init__(2)
        self.add_input_port("u", dim=1)
        self.add_output_port("z", dim=1, function=self.position, dependencies=())

    def f(self, x, u, t=0, params=None):
        dx = A @ x + B @ u

        return dx

    def position(self, x, u, t=0, params=None):
        return x[:1]


def test_an_observer_needs_a_measured_y():
    plant = PositionSensor()
    with pytest.raises(ValueError, match="no measured output 'y'"):
        kalman(plant, np.eye(2), np.eye(1))
    with pytest.raises(ValueError, match="no measured output 'y'"):
        lqg(plant, np.eye(2), np.eye(1), np.eye(2), np.eye(1))
    # another output is designed on its linear model, picked by hand
    obs = luenberger(linearize(plant, of="z"), POLES)
    np.testing.assert_allclose(np.sort(obs.poles.real), np.sort(POLES))
    assert obs.inputs["y"].dim == 1
    # a state feedback reads no output
    assert lqr(plant, np.eye(2), np.eye(1)).params["K"].shape == (1, 2)


# closed_loop(observer=): the gain and the filter wired by role


def test_closed_loop_wires_the_observer_by_role():
    Q, R = np.diag([1.0, 0.1]), np.array([[0.5]])
    Q_n, R_n = np.diag([0.1, 0.3]), np.array([[0.2]])
    plant = LTISystem(A, B, C)  # measures the position only: no state to read
    gain, filter_ = lqr(plant, Q, R), kalman(plant, Q_n, R_n)
    loop = closed_loop(gain, plant, observer=filter_)
    assert list(loop.subsystems) == ["controller", "plant", "observer"]
    assert loop.connections["observer"]["y"] == ("plant", "y")
    assert loop.connections["observer"]["u"] == ("controller", "u")
    assert loop.connections["controller"]["x"] == ("observer", "x")
    who = roles(loop)
    assert who.controller is gain and who.observer is filter_
    # the same loop as the lqg box: the gain's poles and the filter's
    boxed = lqg(plant, Q, R, Q_n, R_n) @ plant
    np.testing.assert_allclose(
        np.sort_complex(np.linalg.eigvals(loop.linearize().A())),
        np.sort_complex(np.linalg.eigvals(boxed.linearize().A())),
        atol=1e-8,
    )


def test_the_filter_sits_before_the_observer():
    plant = LTISystem(A, B, C)
    loop = closed_loop(
        lqr(plant, np.eye(2), np.eye(1)),
        plant,
        observer=observer(),
        filter=2.0,
        noise=True,
    )
    assert loop.connections["noise_sum"]["in0"] == ("plant", "y")
    assert loop.connections["filter"]["u"] == ("noise_sum", "y")
    assert loop.connections["observer"]["y"] == ("filter", "y")


def test_what_closed_loop_refuses_with_an_observer():
    from minilink import PID, LowPassFilter

    plant = LTISystem(A, B, C)
    with pytest.raises(ValueError, match="reads 'x' alone"):
        closed_loop(PID(4.0, 2.0, 0.5, ports="reference"), plant, observer=observer())
    with pytest.raises(ValueError, match="must read 'u' and 'y'"):
        closed_loop(lqr(plant, np.eye(2), np.eye(1)), plant, observer=LowPassFilter())
    with pytest.raises(ValueError, match="pass it as observer="):
        closed_loop(lqr(plant, np.eye(2), np.eye(1)), plant, filter=observer())


@pytest.mark.parametrize("design", ["lqr", "lqr_finite_horizon", "kalman", "lqg"])
def test_a_riccati_design_refuses_a_discrete_time_model(design):
    """The continuous Riccati equation on a discretized plant gives an unstable gain: each design refuses it."""
    from minilink.analysis.discretization import discretize
    from minilink.control.design import lqr_finite_horizon, place

    plant = discretize(Pendulum(), 0.1)
    I2 = np.eye(2)
    I1 = np.eye(1)
    calls = {
        "lqr": lambda: lqr(plant, I2, I1),
        "lqr_finite_horizon": lambda: lqr_finite_horizon(plant, I2, I1, I2, 1.0),
        "kalman": lambda: kalman(plant, I2, I2),
        "lqg": lambda: lqg(plant, I2, I1, I2, I2),
    }

    with pytest.raises(ValueError, match="discrete-time model"):
        calls[design]()

    # The poles of a discrete-time model are placed in z, as before
    assert place(plant, [0.5, 0.6]) is not None


def test_refusals_name_what_to_pass():
    """A wrong weight, solver, plant or shaping is refused in the caller's words, with the valid choices."""
    from minilink import Optimizer
    from minilink.control.robotic import TaskImpedance
    from minilink.optimization.mathematical_program import MathematicalProgram

    plant = Pendulum()
    upright = [np.pi, 0.0]

    with pytest.raises(ValueError, match=r"Q must have shape \(n, n\) = \(2, 2\)"):
        lqr(plant, [1.0, 1.0], [1.0], x_bar=upright)
    with pytest.raises(ValueError, match=r"Q_n must have shape \(n, n\)"):
        kalman(plant, 0.1, 0.1, x_bar=upright)
    with pytest.raises(ValueError, match="expected one of.*rk4"):
        plant.compute_trajectory(1.0, solver="rk45")
    with pytest.raises(ValueError, match="wrt must be 'x' or 'u' or 't' or 'params';"):
        plant.jacobian("f", "z", np.zeros(2))
    with pytest.raises(TypeError, match="requires a Manipulator plant"):
        TaskImpedance(plant)
    with pytest.raises(TypeError, match="shaping is a function"):
        BoxSet([-1.0], [1.0]).as_cost(shaping="quadratic_hinge")
    with pytest.raises(ValueError, match="needs the objective's gradient"):
        Optimizer(
            MathematicalProgram(n_z=2, J=lambda z: z @ z), np.zeros(2), method="gd"
        )


def test_core_objects_print_one_line_in_a_list():
    """``repr`` is the head of the summary, so a list, a record or an error names its objects."""
    from minilink.core.roles import roles

    plant = Pendulum()
    gain = lqr(plant, np.eye(2), np.eye(1), x_bar=[np.pi, 0.0])

    assert repr(plant) == "<Pendulum, n=2>"
    assert repr(BoxSet([-1.0], [1.0])).startswith("<BoxSet, dim=1")
    assert "plant=<Pendulum, n=2>" in repr(roles(gain @ plant))


def test_an_observer_moves_as_the_model_corrected_by_the_innovation():
    A, B = np.array([[0.3, 1.1], [-1.7, -0.6]]), np.array([[0.4], [1.3]])
    C, D = np.array([[1.2, -0.5]]), np.array([[0.7]])
    x_bar, u_bar, y_bar = np.array([0.2, -0.3]), np.array([0.5]), np.array([0.1])
    drift = np.array([0.15, -0.25])
    model = LinearizedSystem(
        A, B, C, D, x_bar=x_bar, u_bar=u_bar, y_bar=y_bar, dx_bar=drift
    )
    L = np.array([[2.1], [-1.7]])
    observer = StateObserver(model, L)
    y = np.array([0.35])

    predicted = y_bar + C @ [0.9, 1.2] + D @ [-1.3]
    expected = drift + A @ [0.9, 1.2] + B @ [-1.3] + L @ (y - predicted)

    np.testing.assert_allclose(
        observer.f(x_bar + [0.9, 1.2], np.concatenate([u_bar - 1.3, y])), expected
    )


def test_the_observer_hints_its_own_fastest_pole():
    observer = StateObserver(LTISystem([[-1.0]], [[1.0]], [[1.0]], [[0.0]]), [[9.0]])
    assert observer.solver_info["smallest_time_constant"] == pytest.approx(0.1)
