"""Simulation: each solver against the exponential of a linear system and a tight reference."""

import warnings

import numpy as np
import pytest
from scipy.integrate import solve_ivp
from scipy.linalg import expm

from minilink import DoublePendulum, LTISystem, Simulator, StateFeedback

# A lightly damped oscillator, ẋ = A x, and its start
A = np.array([[0.0, 1.0], [-4.0, -0.4]])
B = np.array([[0.0], [1.0]])
X0 = np.array([1.0, 0.0])
TF = 2.0  # [s]


@pytest.fixture
def oscillator():
    plant = LTISystem(A, B)
    plant.x0 = X0.copy()
    return plant


def final_state(system, backend, solver, dt):
    with warnings.catch_warnings():
        warnings.simplefilter("ignore")
        run = Simulator(system, tf=TF, dt=dt, solver=solver, backend=backend).solve()
    return run.x[:, -1]


@pytest.mark.parametrize("solver, order", [("euler", 1), ("rk4", 4)])
def test_a_fixed_step_solver_converges_at_its_order(oscillator, backend, solver, order):
    # x(t) = e^{At} x₀; a method of order p: e(h) ≈ C hᵖ, so e(h) / e(h/2) ≈ 2ᵖ
    x_exact = expm(A * TF) @ X0

    e_h = np.max(np.abs(final_state(oscillator, backend, solver, 0.01) - x_exact))
    e_half = np.max(np.abs(final_state(oscillator, backend, solver, 0.005) - x_exact))

    assert e_h / e_half == pytest.approx(2.0**order, rel=0.1)


@pytest.mark.parametrize(
    "solver, rtol",
    [
        ("scipy", 1e-4),
        ("scipy_stiff", 1e-4),
        ("scipy_max", 1e-6),
        ("scipy_ultra", 1e-8),
        ("scipy_lsoda", 3e-7),
    ],
)
def test_an_adaptive_solver_holds_its_tolerance(oscillator, solver, rtol):
    # A step error under rtol |x| keeps the error over a few periods within ten times it
    x_exact = expm(A * TF) @ X0

    x_tf = final_state(oscillator, "numpy", solver, 0.01)

    np.testing.assert_allclose(x_tf, x_exact, rtol=0.0, atol=10.0 * rtol)


def test_a_state_feedback_loop_follows_the_closed_loop_exponential(oscillator, backend):
    # u = −K x: ẋ = (A − BK) x, x(t) = e^{(A − BK)t} x₀
    K = np.array([[2.0, 1.5]])
    loop = StateFeedback(K) @ oscillator

    x_exact = expm((A - B @ K) * TF) @ X0

    np.testing.assert_allclose(
        final_state(loop, backend, "rk4", 0.001), x_exact, rtol=0.0, atol=1e-11
    )


def test_a_sampled_loop_follows_the_exact_discretization(oscillator, backend):
    # u held over each period T: x_{k+1} = A_d x_k + B_d u_k, with
    # exp([[A, B], [0, 0]] T) = [[A_d, B_d], [0, I]]; u_k = −K x_k gives
    # x_k = (A_d − B_d K)ᵏ x₀
    K = np.array([[2.0, 1.5]])
    T = 0.1  # [s]
    loop = (StateFeedback(K) % T) @ oscillator

    M = expm(np.block([[A, B], [np.zeros((1, 3))]]) * T)
    A_d = M[:2, :2]
    B_d = M[:2, 2:]
    x_exact = np.linalg.matrix_power(A_d - B_d @ K, round(TF / T)) @ X0

    run = loop.compute_trajectory(tf=TF, dt=T / 20, backend=backend)
    np.testing.assert_allclose(run.of("plant").x[:, -1], x_exact, rtol=0.0, atol=1e-9)


def test_the_double_pendulum_meets_a_tight_reference(backend):
    # RK4 against an eighth-order adaptive solve at a tolerance of 10⁻¹³: the global
    # error of RK4, C h⁴, is under 10⁻⁶ at h = 2 ms over 3 s
    pendulum = DoublePendulum()
    pendulum.x0 = np.array([1.0, -0.5, 0.0, 0.3])
    tf = 3.0  # [s]
    u = np.zeros(pendulum.m)

    reference = solve_ivp(
        lambda t, x: pendulum.f(x, u, t),
        (0.0, tf),
        pendulum.x0,
        method="DOP853",
        rtol=1e-13,
        atol=1e-13,
    )
    x_reference = reference.y[:, -1]

    run = Simulator(pendulum, tf=tf, dt=0.002, solver="rk4", backend=backend).solve()
    np.testing.assert_allclose(run.x[:, -1], x_reference, rtol=0.0, atol=1e-6)
