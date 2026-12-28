"""Trajectory optimization: the minimum-energy transfer of a double integrator against its closed form."""

import numpy as np
import pytest
from scipy.integrate import trapezoid

from minilink import (
    DoubleIntegrator,
    PlanningProblem,
    QuadraticCost,
    SingletonSet,
    TrajectoryOptimizationPlanner,
)
from minilink.core.backends import array_module
from minilink.core.costs import CostFunction
from minilink.optimization import LeastSquaresProgram, MathematicalProgram, Optimizer

T = 2.0  # [s]
OPTIONS = {"ftol": 1e-12, "maxiter": 1000}


def minimum_energy_problem():
    """p̈ = u from rest at 0 to rest at 1 in T, min ∫ u² dt."""
    plant = DoubleIntegrator()
    cost = QuadraticCost.from_system(plant, Q=np.zeros((2, 2)), R=np.eye(1))
    return PlanningProblem(
        plant,
        x0=np.zeros(2),
        cost=cost,
        Xf=SingletonSet(np.array([1.0, 0.0])),
        horizon=T,
    )


def optimal_cost(transcription, n_steps, backend="numpy"):
    planner = TrajectoryOptimizationPlanner(
        minimum_energy_problem(),
        transcription=transcription,
        n_steps=n_steps,
        backend=backend,
        options=OPTIONS,
    )
    solution = planner.solve()
    assert solution.success
    np.testing.assert_allclose(solution.trajectory.x[:, -1], [1.0, 0.0], atol=1e-8)
    return solution.record.J


@pytest.mark.parametrize(
    "transcription", ["direct_collocation", "multiple_shooting", "single_shooting"]
)
def test_the_optimal_cost_converges_to_the_closed_form_at_second_order(
    transcription, backend
):
    # u*(t) = 6/T² − 12 t/T³, J* = ∫₀ᵀ u*² dt = 12/T³; the trapezoid rule's error is
    # O(h²): e(h) / e(h/2) ≈ 4
    J_star = 12.0 / T**3

    e_h = optimal_cost(transcription, 10, backend) - J_star
    e_half = optimal_cost(transcription, 20, backend) - J_star

    assert e_h > 0.0 and e_half > 0.0
    assert e_h / e_half == pytest.approx(4.0, rel=0.1)


@pytest.mark.parametrize(
    "transcription", ["direct_collocation", "multiple_shooting", "single_shooting"]
)
def test_a_plan_reads_the_absolute_time_and_discounts_from_its_start(transcription):
    """``min ∫ e^{−ρ(t − t0)} w(t) u² dt + 3 e^{−ρT}`` from ``t0 = 1``, with ``w(t) = e^{σ(t − 1)}`` and ``ρ = 2σ``."""
    sigma = 0.8

    class GrowingEffort(CostFunction):
        def g(self, x, u, t=0.0, params=None):
            return array_module(u).exp(sigma * (t - 1.0)) * u[0] ** 2

        def h(self, x, t=0.0, params=None):
            return 3.0

    problem = minimum_energy_problem().replace(
        cost=GrowingEffort(), t0=1.0, discount_rate=2.0 * sigma
    )
    planner = TrajectoryOptimizationPlanner(
        problem, transcription=transcription, n_steps=20, options=OPTIONS
    )
    J = planner.solve().record.J

    # With s = t − t0 and φ = [1, T − s], the transfer asks ∫ φ u ds = [0, 1]; under the
    # weight e^{−σs} the optimum is u = e^{σs} λᵀφ, and J* = [0, 1] G⁻¹ [0, 1]ᵀ
    s = np.linspace(0.0, T, 2001)
    phi = np.stack([np.ones_like(s), T - s])
    G = trapezoid(np.exp(sigma * s) * phi[:, None] * phi[None, :], s)
    J_star = np.linalg.inv(G)[1, 1] + 3.0 * np.exp(-2.0 * sigma * T)
    assert J == pytest.approx(J_star, rel=0.02)


def test_multiple_and_single_shooting_solve_the_same_discrete_program():
    # The same inputs held over the same intervals, the same quadrature: one optimum
    J_multiple = optimal_cost("multiple_shooting", 10)
    J_single = optimal_cost("single_shooting", 10)

    assert J_multiple == pytest.approx(J_single, rel=1e-9)


SIZES = np.array([1.0, 6.0e4])  # two decisions of very different sizes


def valley(units=np.ones(2), unit_J=1.0, backend="numpy", **fields):
    """Rosenbrock's valley over ``z = SIZES · units · [a, b]``, its cost in ``unit_J``: the minimum at ``a = b = 1``."""
    size = SIZES * units

    def J(z):
        a, b = z[0] / size[0], z[1] / size[1]
        return unit_J * (100.0 * (b - a**2) ** 2 + (1.0 - a) ** 2)

    def grad_J(z):
        a, b = z[0] / size[0], z[1] / size[1]
        xp = array_module(z)
        dJ = [-400.0 * a * (b - a**2) - 2.0 * (1.0 - a), 200.0 * (b - a**2)]
        return unit_J * xp.stack(dJ) / size

    fields = {"grad_J": grad_J, "z0": np.array([-1.5, 2.0]) * size, **fields}
    return MathematicalProgram(n_z=2, J=J, backend=backend, **fields)


@pytest.mark.parametrize("method", ["slsqp", "trust-constr"])
def test_the_constraints_the_callback_and_the_result_keep_their_units(method):
    # On b = 0.25 the minimum is at a = 0.5, up to the pull of (1 − a)²
    def h(z):
        return z[1:] - 0.25 * SIZES[1]

    def jac_h(z):
        return np.array([[0.0, 1.0]])

    iterates = []
    program = valley(h=h, jac_h=jac_h, z0=[1.0, SIZES[1]])
    result = Optimizer(program, method=method, scale="auto").solve(
        callback=lambda z, J, t: iterates.append((z, J))
    )
    assert result.success
    assert result.z[1] == pytest.approx(0.25 * SIZES[1])
    assert result.z[0] == pytest.approx(0.505, abs=2e-3)
    z, J = iterates[-1]
    np.testing.assert_allclose(z, result.z, rtol=1e-3)
    assert J == program.J(z)


def test_the_scaled_derivatives_follow_the_chain_rule():
    A = np.array([[2.0, 1.0e-4], [0.5, 3.0e-5], [1.0, 0.0]])
    program = LeastSquaresProgram(
        n_z=2,
        residual=lambda z: A @ z - 1.0,
        jac_residual=lambda z: A,
        grad_J=lambda z: A.T @ (A @ z - 1.0),
        hess_J=lambda z: A.T @ A,
        g=lambda z: z * z,
        jac_g=lambda z: np.diag(2.0 * z),
        z0=[2.0, 5.0e4],
    )
    optimizer = Optimizer(program, method="slsqp", scale="auto")
    scaled = optimizer.evaluator
    w = optimizer.z0 / optimizer.s
    eps = 1e-6

    def differences(function):
        steps = eps * np.eye(2)
        return np.stack(
            [(function(w + d) - function(w - d)) / (2 * eps) for d in steps], axis=-1
        )

    np.testing.assert_allclose(scaled.grad_J(w), differences(scaled.objective), 1e-5)
    np.testing.assert_allclose(scaled.hess_J(w), differences(scaled.grad_J), 1e-5)
    np.testing.assert_allclose(
        scaled.jac_residual(w), differences(scaled.residual), 1e-5
    )
    np.testing.assert_allclose(
        scaled.jac_g(w), differences(scaled.inequality_margin), 1e-5, atol=1e-3
    )
    r = scaled.residual(w)
    assert scaled.objective(w) == pytest.approx(0.5 * r @ r)
    assert 50.0 <= np.max(np.abs(scaled.grad_J(w))) <= 200.0


@pytest.mark.parametrize(
    "backend", ["numpy", pytest.param("jax", marks=pytest.mark.jax)]
)
def test_a_fixed_count_solve_is_the_solve_of_the_program_written_in_w(backend):
    program = valley(backend=backend)
    numbers = {"method": "adam", "learning_rate": 0.05, "n_iterations": 30}
    optimizer = Optimizer(program, scale="auto", **numbers)
    s, c = optimizer.s, optimizer.c

    by_hand = MathematicalProgram(
        n_z=2,
        J=lambda w: c * program.J(s * w),
        grad_J=lambda w: c * s * program.grad_J(s * w),
        backend=backend,
        z0=program.z0 / s,
    )
    w = Optimizer(by_hand, **numbers).solve().z

    result = optimizer.solve()
    np.testing.assert_allclose(result.z, s * w, rtol=1e-12)
    assert result.J == pytest.approx(float(program.J(result.z)))
    law = optimizer.as_step_system()
    x = law.compute_rollout(30).x[:, -1]
    np.testing.assert_allclose(law.h(x, None), result.z, rtol=1e-9)


def test_a_start_without_a_slope_and_a_wrong_scale():
    flat = MathematicalProgram(n_z=2, J=lambda z: z @ z, grad_J=lambda z: 2.0 * z)
    optimizer = Optimizer(flat, z0=np.zeros(2), scale="auto")
    assert optimizer.c == 1.0
    np.testing.assert_array_equal(optimizer.s, 1.0)

    for scale in ("box", [1.0], [1.0, 0.0], [1.0, np.inf]):
        with pytest.raises(ValueError):
            Optimizer(flat, z0=np.ones(2), scale=scale)


@pytest.mark.jax
@pytest.mark.parametrize("y0", [8.0 * np.sin(np.pi), 1e-9, 1e-5])
def test_a_plan_from_a_start_close_to_zero(y0):
    from minilink import PlanningProblem, QuadraticCost, TrajectoryOptimizationPlanner
    from minilink.catalog import Boat2D

    plant = Boat2D()
    thrust = np.array([1.0e4, 1.0e3])  # [N]
    W = np.diag([0.01, 0.01, 1.0, 0.1, 0.1, 0.5])
    cost = QuadraticCost(Q=W, R=np.diag(0.1 / thrust**2), S=10.0 * W, x_bar=np.zeros(6))

    def plan(y0):
        problem = PlanningProblem(
            plant,
            x0=np.array([-8.0, y0, 0.5, 0.0, 0.0, 0.0]),
            cost=cost,
            horizon=10.0,
            U=plant.input_box,
        )
        planner = TrajectoryOptimizationPlanner(
            problem, n_steps=10, backend="jax", scale="auto"
        )
        return planner.solve().record

    close, at_zero = plan(y0), plan(0.0)
    assert close.success and close.optimizer_success
    assert close.J == pytest.approx(at_zero.J, rel=1e-3)
