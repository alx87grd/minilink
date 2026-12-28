"""Control laws, observers and models at one general point, against the textbook's equation.

Every gain, offset, error and rate is nonzero, so that each term of an equation counts.
"""

import numpy as np
import pytest

from minilink import DoublePendulum
from minilink.analysis.linear import step_response
from minilink.blocks import NoiseSource
from minilink.control import (
    PID,
    ComputedTorque,
    HeadingController,
    IntegralImpedance,
    JointImpedance,
    LineOfSight,
    OutputReference,
    SlidingMode,
    Stanley,
    TimeVaryingFeedback,
)
from minilink.core.costs import CostFunction, SampledCost, quadratic_max
from minilink.core.distributions import Gaussian
from minilink.core.geometry import from_waypoints
from minilink.core.kinematics import inv, pose
from minilink.core.sets import BoxSet
from minilink.dynamics import DiscreteLTISystem, LinearizedStepSystem, LinearizedSystem

A = np.array([[0.2, 1.1], [-0.7, 0.3]])
B = np.array([[0.4], [1.3]])
C = np.array([[1.2, -0.6]])
D = np.array([[0.8]])
X_BAR = np.array([0.5, -0.3])
U_BAR = np.array([0.7])
Y_BAR = np.array([-1.1])
X = np.array([1.4, 0.9])
U = np.array([-0.6])


# Models about an operating point


def test_a_linearized_model_is_affine_about_its_point():
    drift = np.array([0.15, -0.25])
    point = {"x_bar": X_BAR, "u_bar": U_BAR, "y_bar": Y_BAR}
    ahead = drift + A @ [0.9, 1.2] + B @ [-1.3]
    y = Y_BAR + C @ [0.9, 1.2] + D @ [-1.3]

    model = LinearizedSystem(A, B, C, D, dx_bar=drift, **point)
    step = LinearizedStepSystem(A, B, C, D, x_next_bar=drift, **point)
    tick = DiscreteLTISystem(A, B, C, D)

    np.testing.assert_allclose(model.f(X, U), ahead)
    np.testing.assert_allclose(model.h(X, U), y)
    np.testing.assert_allclose(step.step(X, U), ahead)
    np.testing.assert_allclose(step.h(X, U), y)
    np.testing.assert_allclose(tick.h(X, U), C @ X + D @ U)


def test_the_inverse_of_a_pose_undoes_it():
    T = pose(np.array([0.4, -1.2, 0.7]), np.array([0.3, -0.5, 1.1]))

    np.testing.assert_allclose(inv(T) @ T, np.eye(4), atol=1e-15)


# Feedback laws


def test_state_feedback_with_an_output_reference():
    K, N, r = np.array([[1.7, -0.4]]), np.array([[2.3]]), np.array([0.6])
    law = OutputReference(K, N, x_bar=X_BAR, u_bar=U_BAR)

    u = law.ctl(None, np.concatenate([X, r]))

    np.testing.assert_allclose(u, 0.7 - (1.7 * 0.9 - 0.4 * 1.2) + 2.3 * 0.6)


def test_feedback_with_a_gain_schedule():
    law = TimeVaryingFeedback([0.0, 2.0], [[[1.0, 2.0]], [[3.0, 6.0]]], u_bar=U_BAR)

    # Halfway through the schedule, K = [2, 4]
    u = law.ctl(None, np.concatenate([X, X_BAR]), t=1.0)

    np.testing.assert_allclose(u, 0.7 - (2.0 * 0.9 + 4.0 * 1.2))


# e = 0.3, ∫e = 0.5 and a filtered error 0.1 behind: u = Kp e + Ki ∫e + Kd (e − e_f) / τ
# is 2·0.3 + 3·0.5 + 0.4·(0.3 − 0.1)/0.05 = 3.7
@pytest.mark.parametrize("sign", [1.0, -1.0], ids=["upper limit", "lower limit"])
@pytest.mark.parametrize("beyond, held", [(0.01, False), (-0.01, True)])
def test_a_pid_integral_stops_at_the_limit_of_the_whole_command(sign, beyond, held):
    limit = 3.7 + beyond
    pid = PID(2.0, 3.0, 0.4, 0.05, u_min=-limit, u_max=limit)

    # The filter holds the measurement −e
    rate = pid.f(sign * np.array([0.5, -0.1]), sign * np.array([0.3]))

    np.testing.assert_allclose(rate[0], 0.0 if held else sign * 0.3)
    np.testing.assert_allclose(rate[1], sign * (-0.3 + 0.1) / 0.05)


# u = Kp e + Ki ∫e + Kd ė = 2·0.3 + 3·0.5 + 0.4·0.7 = 2.38
@pytest.mark.parametrize("sign", [1.0, -1.0], ids=["upper limit", "lower limit"])
@pytest.mark.parametrize("beyond, held", [(0.01, False), (-0.01, True)])
def test_an_impedance_integral_stops_at_the_limit_of_the_whole_command(
    sign, beyond, held
):
    limit = 2.38 + beyond
    law = IntegralImpedance(2.0, 3.0, 0.4, u_min=-limit, u_max=limit)
    r, q, dq = 0.8, 0.5, -0.7

    rate = law.f(sign * np.array([0.5]), sign * np.array([r, q, dq]))

    np.testing.assert_allclose(rate, 0.0 if held else sign * 0.3)


# Laws on a mechanical plant: H q̈ = τ − (C q̇ + g), so the closed loop's acceleration is known


Q = np.array([0.7, -1.1])
V = np.array([1.3, -0.8])
Q_D = np.array([0.2, 0.4])
V_D = np.array([-0.3, 0.6])
A_D = np.array([0.9, -0.5])


@pytest.mark.parametrize("tracking", [False, True])
def test_computed_torque_gives_the_error_a_linear_second_order_equation(tracking):
    plant = DoublePendulum()
    law = ComputedTorque(
        plant,
        tracking_ref=tracking,
        acceleration=tracking,
        Kp=[9.0, 4.0],
        Kd=[2.0, 5.0],
    )
    r = np.concatenate([Q_D, V_D, A_D]) if tracking else Q_D
    v_d, a_d = (V_D, A_D) if tracking else (np.zeros(2), np.zeros(2))

    tau = law.ctl(None, np.concatenate([r, Q, V]))
    acceleration = plant.f(np.concatenate([Q, V]), tau)[2:]

    # q̈ = q̈_d + Kd (q̇_d − q̇) + Kp (q_d − q)
    expected = a_d + [2.0, 5.0] * (v_d - V) + [9.0, 4.0] * (Q_D - Q)
    np.testing.assert_allclose(acceleration, expected)


@pytest.mark.parametrize("tracking", [False, True])
@pytest.mark.parametrize("side", [1.0, -1.0])
def test_sliding_mode_drives_the_surface_to_zero(tracking, side):
    """``H ṡ = −(gain + H nab) sign(s)`` on ``s = ė + λ e``, from both sides."""
    plant = DoublePendulum()
    lam, gain, nab = np.array([1.5, 0.7]), np.array([2.0, 3.0]), np.array([0.4, 0.6])
    law = SlidingMode(
        plant, tracking_ref=tracking, acceleration=tracking, lam=lam, gain=gain, nab=nab
    )
    r = np.concatenate([Q_D, V_D, A_D]) if tracking else Q_D
    v_d, a_d = (V_D, A_D) if tracking else (np.zeros(2), np.zeros(2))
    e = side * np.array([0.5, -1.5])
    de = side * np.array([-0.4, 0.9])
    q, v = Q_D + e, v_d + de

    tau = law.ctl(None, np.concatenate([r, q, v]))
    acceleration = plant.f(np.concatenate([q, v]), tau)[2:]

    # Here ė and λ e pull s apart: the surface, not the error, sets the sign
    s = de + lam * e
    ds = (acceleration - a_d) + lam * de
    H = plant.H(q)
    np.testing.assert_allclose(H @ ds, -(gain * np.sign(s) + H @ (nab * np.sign(s))))


def test_a_joint_impedance_is_a_spring_and_a_damper():
    law = JointImpedance(
        DoublePendulum(),
        tracking_ref=True,
        gravity_comp=False,
        Kp=[9.0, 4.0],
        Kd=[2.0, 5.0],
    )

    tau = law.ctl(None, np.concatenate([Q_D, V_D, Q, V]))

    np.testing.assert_allclose(tau, [9.0, 4.0] * (Q_D - Q) + [2.0, 5.0] * (V_D - V))


# Path-tracking laws, on a straight line of heading 0.6 that misses the origin


HEADING = 0.6
T = np.array([np.cos(HEADING), np.sin(HEADING)])
N = np.array([-T[1], T[0]])
START = np.array([2.0, -3.0])
LINE = from_waypoints(START + np.linspace(0.0, 20.0, 41)[:, None] * T)


def car_beside_the_line(offset, heading, ahead, speed):
    """The state of a car whose point ``ahead`` of its origin is ``offset`` to the left of the line."""
    y = np.zeros(9)
    y[:2] = START + 8.0 * T + offset * N
    y[:2] -= ahead * np.array([np.cos(heading), np.sin(heading)])
    y[2:4] = heading, speed

    return y


# The heading a turn away: the error is wrapped
@pytest.mark.parametrize("turns", [0, 1])
@pytest.mark.parametrize("speed", [3.0, -3.0])
def test_stanley_steers_the_front_axle_to_the_line(turns, speed):
    law = Stanley(LINE, gain=2.0, softening=0.5, delta_max=1.5, front_offset=1.2)
    y = car_beside_the_line(0.4, HEADING - 0.3 + 2.0 * np.pi * turns, 1.2, speed)

    # δ = ψ_e − atan(k e / (v_s + |v|))
    np.testing.assert_allclose(law.ctl(None, y), 0.3 - np.arctan(2.0 * 0.4 / 3.5))


def test_the_line_of_sight_points_at_the_line_one_lookahead_on():
    law = LineOfSight(LINE, lookahead=1.5, control_point=0.7)
    y = car_beside_the_line(0.4, 0.2, 0.7, 3.0)

    np.testing.assert_allclose(law.ctl(None, y), HEADING - np.arctan(0.4 / 1.5))


@pytest.mark.parametrize("turns", [0, 1])
def test_the_heading_loop_asks_for_a_yaw_rate(turns):
    law = HeadingController(gain=4.0, wheelbase=0.5, softening=0.5, delta_max=1.5)
    heading = 1.1 + 2.0 * np.pi * turns
    y = car_beside_the_line(0.0, heading, 0.0, 3.0)

    delta = law.ctl(None, np.concatenate([[1.4], y]))

    # v tan(δ) / L = k (ψ_ref − ψ), with the softened speed
    np.testing.assert_allclose(3.5 * np.tan(delta) / 0.5, 4.0 * 0.3)


# Costs


def test_the_largest_quadratic_cost_of_a_box_is_at_its_far_corner():
    box = BoxSet([-1.0, 0.5], [2.0, 3.0])

    # Offsets from the center in [−2, 1] × [1.5, 4]: 2·2² + 0.5·4²
    assert quadratic_max(np.diag([2.0, 0.5]), [1.0, -1.0], box) == pytest.approx(16.0)


def test_a_sampled_cost_reads_the_time_of_its_period():
    """The integral of ``g = t`` over the period that starts at ``t_k = t0 + k dt``."""

    class Clock(CostFunction):
        def g(self, x, u, t=0.0, params=None):
            return t

        def h(self, x, t=0.0, params=None):
            return t

    sampled = SampledCost(Clock(), DoublePendulum(), 0.2, t0=1.0)

    x, u = np.zeros(4), np.zeros(2)
    np.testing.assert_allclose(sampled.c(x, u, k=3), 0.5 * (1.8**2 - 1.6**2))
    np.testing.assert_allclose(sampled.h(x, k=3), 1.6)


def test_a_noise_held_linearly_joins_its_samples():
    law = Gaussian(np.array([0.4]), cov=np.array([[0.3]]))
    held = NoiseSource(law, sample_period=0.5, seed=2)
    joined = NoiseSource(law, sample_period=0.5, seed=2, hold="linear")

    # 30 % of the way from the sample at t = 1.5 to the sample at t = 2
    samples = held.h(None, None, 1.5), held.h(None, None, 2.0)

    assert samples[0] != samples[1]
    np.testing.assert_allclose(
        joined.h(None, None, 1.65), 0.7 * samples[0] + 0.3 * samples[1]
    )


def test_the_step_response_of_a_model_with_a_direct_term():
    """``G(s) = 3 / (s + 2) + 0.5`` gives ``y = 1.5 (1 − e^{−2t}) + 0.5``."""
    t = np.linspace(0.0, 2.0, 21)

    y = step_response([[-2.0]], [[1.0]], [[3.0]], [[0.5]], t)

    np.testing.assert_allclose(y, 1.5 * (1.0 - np.exp(-2.0 * t)) + 0.5)


def test_the_integral_stops_at_its_own_end_stop():
    pid = PID(1.0, 1.0, e_int_max=0.5)
    assert pid.f(np.array([0.5, 0.0]), np.array([0.3]))[0] == 0.0
    assert pid.f(np.array([0.5, 0.0]), np.array([-0.3]))[0] == -0.3


def test_a_reference_step_does_not_kick_the_derivative():
    # Kp = 2, Kd/τ = 10, y = y_filt = 0.4: u = 2 (r − 0.4), the derivative term zero
    pid = PID(2.0, 0.0, 1.0, tau=0.1, ports="reference")
    u = pid.ctl(np.array([0.0, 0.4]), np.array([1.0, 0.4]))
    np.testing.assert_allclose(u, [1.2])


def test_the_integral_impedance_saturates():
    law = IntegralImpedance(10.0, 1.0, 1.0, u_min=-2.0, u_max=3.0)
    np.testing.assert_allclose(law.ctl(np.zeros(1), np.array([1.0, 0.0, 0.0])), 3.0)
    np.testing.assert_allclose(law.ctl(np.zeros(1), np.array([-1.0, 0.0, 0.0])), -2.0)


def test_the_stationary_gain_applies_past_the_schedule():
    law = TimeVaryingFeedback([0.0, 2.0], [[[1.0]], [[3.0]]], K_after=[[7.0]])
    x = np.array([1.0, 0.0])
    np.testing.assert_allclose(law.ctl(None, x, t=2.0), [-3.0])
    np.testing.assert_allclose(law.ctl(None, x, t=2.1), [-7.0])
