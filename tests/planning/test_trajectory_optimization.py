"""Trajectory optimization: the minimum-energy transfer of a double integrator against its closed form."""

import numpy as np
import pytest
from scipy.integrate import trapezoid

from minilink import (
    DoubleIntegrator,
    LTISystem,
    PlanningProblem,
    QuadraticCost,
    RRTPlanner,
    SingletonSet,
    TimeCost,
    TrajectoryOptimizationPlanner,
)
from minilink.core.backends import array_module
from minilink.core.costs import CostFunction
from minilink.core.sets import BallSet, BoxSet, InputSet, IntersectionSet
from minilink.dynamics.catalog.pendulum.cartpole import CartPole
from minilink.optimization.evaluators.compiler import compile_program_evaluator
from minilink.optimization.mathematical_program import OptimizationResult
from minilink.planning.trajectory_optimization.direct_collocation import (
    DirectCollocationTranscription,
)
from minilink.planning.trajectory_optimization.hermite_simpson import (
    HermiteSimpsonTranscription,
)
from minilink.planning.trajectory_optimization.multiple_shooting import (
    MultipleShootingTranscription,
)
from tests.helpers import Clock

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
    "transcription",
    ["direct_collocation", "hermite_simpson", "multiple_shooting", "single_shooting"],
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


def test_hermite_simpson_holds_the_closed_form_on_a_few_knots(backend):
    # u* is linear in t and x* a cubic: both are in the transcription, whatever its step
    J = optimal_cost("hermite_simpson", 4, backend)

    assert J == pytest.approx(12.0 / T**3, rel=1e-8)


def test_the_hermite_simpson_defect_is_of_fifth_order():
    # ẋ = −x³ with x(t) = (1 + 2 t)^(−1/2): one step's defect on the true trajectory is O(h⁵)
    defect = HermiteSimpsonTranscription(n_steps=1).defect

    def one_step(h):
        t = np.array([0.0, h])
        x = (1.0 + 2.0 * t)[None] ** -0.5
        d = defect(lambda x, u, t, plant: -(x**3), x, np.zeros((1, 2)), t, h, None)
        return d[0, 0]

    assert one_step(0.02) / one_step(0.01) == pytest.approx(32.0, rel=0.1)


@pytest.mark.jax
@pytest.mark.parametrize("horizon_set", [None, BoxSet(0.5, 2.0)])
@pytest.mark.parametrize(
    "transcription",
    [
        DirectCollocationTranscription,
        HermiteSimpsonTranscription,
        MultipleShootingTranscription,
    ],
)
def test_the_declared_sparsity_holds_every_derivative(transcription, horizon_set):
    # A nonlinear plant, coupled weights, and a constraint in every role
    pytest.importorskip("jax")
    plant = CartPole()
    ball = BallSet(np.zeros(4), 5.0)
    problem = PlanningProblem(
        plant,
        x0=np.zeros(4),
        X0=BallSet(np.zeros(4), 0.1),
        Xf=SingletonSet(np.ones(4)),
        X=IntersectionSet([ball, BoxSet(-9.0 * np.ones(4), 9.0 * np.ones(4))]),
        cost=QuadraticCost.from_system(plant, Q=np.ones((4, 4)), R=np.eye(1)),
        horizon=1.0,
        horizon_set=horizon_set,
    )
    program = transcription(n_steps=5).transcribe(problem, backend="jax")
    full, sparse = (
        compile_program_evaluator(program, "jax", use_hessian=True, sparse=sparse)
        for sparse in (False, True)
    )
    rng = np.random.default_rng(0)
    z = rng.normal(size=program.n_z)
    lam_h, lam_g = rng.normal(size=full.n_h), rng.normal(size=full.n_g)

    # The same matrices, from fewer places
    for name, lam in (
        ("jac_h", ()),
        ("jac_g", ()),
        ("hess_J", ()),
        ("hess_h", (lam_h,)),
        ("hess_g", (lam_g,)),
    ):
        expected = getattr(full, name)(z, *lam)
        entries = getattr(sparse, name)(z, *lam)
        assert entries.nnz < expected.size
        np.testing.assert_allclose(entries.toarray(), expected, atol=1e-9)


def minimum_time_problem():
    """ÿ = u, |u| ≤ 1, from rest at 1 to rest at 0: T* = 2."""
    return PlanningProblem(
        DoubleIntegrator(),
        x0=np.array([1.0, 0.0]),
        Xf=np.zeros(2),
        U=BoxSet([-1.0], [1.0]),
        cost=TimeCost(np.zeros(2), radius=0.0),
        horizon=3.0,
        horizon_set=BoxSet(0.5, 4.0),
        t0=5.0,
    )


@pytest.mark.parametrize(
    "transcription", ["direct_collocation", "hermite_simpson", "multiple_shooting"]
)
def test_a_free_final_time_finds_the_minimum_time(transcription):
    solution = TrajectoryOptimizationPlanner(
        minimum_time_problem(), transcription=transcription, n_steps=10
    ).solve()

    assert solution.success
    assert solution.trajectory.tf == pytest.approx(5.0 + 2.0, abs=0.03)
    assert solution.record.J == pytest.approx(solution.trajectory.tf - 5.0)


def test_a_free_plan_is_read_on_one_duration():
    # Copies of T that differ (a solve stopped early) still give increasing times
    problem = minimum_time_problem()
    transcription = DirectCollocationTranscription(n_steps=4)
    z = np.concatenate([np.zeros(15), np.linspace(4.0, 1.0, 5)])

    trajectory = transcription.reconstruct_result(
        OptimizationResult(z=z, success=False), problem=problem
    )

    np.testing.assert_allclose(trajectory.t, 5.0 + np.linspace(0.0, 2.5, 5))


def test_a_free_final_time_is_refused_where_the_horizon_is_fixed():
    problem = minimum_time_problem()

    with pytest.raises(NotImplementedError, match="fixed horizon"):
        TrajectoryOptimizationPlanner(
            problem, transcription="single_shooting", n_steps=4
        ).solve()
    with pytest.raises(NotImplementedError, match="fixed horizon"):
        TrajectoryOptimizationPlanner(problem, n_steps=4).compile()
    with pytest.warns(UserWarning, match="not horizon_set"):
        RRTPlanner(problem)


def test_the_horizon_stays_in_its_set():
    problem = minimum_time_problem()

    for horizon in (9.0, None, np.inf):
        with pytest.raises(ValueError, match="must be in horizon_set"):
            problem.horizon = horizon
    for bounds in ((0.0, 4.0), (3.0, 3.0)):
        with pytest.raises(ValueError, match="0 < T_min < T_max"):
            problem.horizon_set = BoxSet(*bounds)
    assert problem.horizon == 3.0 and problem.horizon_set.upper[0] == 4.0


def test_multiple_and_single_shooting_solve_the_same_discrete_program():
    # The same inputs held over the same intervals, the same quadrature: one optimum
    J_multiple = optimal_cost("multiple_shooting", 10)
    J_single = optimal_cost("single_shooting", 10)

    assert J_multiple == pytest.approx(J_single, rel=1e-9)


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


def test_success_is_the_plans_feasibility_not_the_solvers_flag():
    # A stop at the first iteration leaves the solver's flag down on a feasible plan
    plant = LTISystem([[0.0]], [[1.0]])
    problem = PlanningProblem(
        plant,
        x0=[0.0],
        Xf=SingletonSet([1.0]),
        horizon=1.0,
        cost=QuadraticCost(np.eye(1), np.eye(1)),
    )
    record = (
        TrajectoryOptimizationPlanner(problem, n_steps=5, options={"maxiter": 1})
        .solve()
        .record
    )
    assert record.max_equality_violation < 1e-6
    assert record.success and not record.optimizer_success


def test_an_input_limit_reads_the_state_of_its_own_knot():
    class Slowing(InputSet):  # u ≤ 2 − x
        def margin(self, u, x=None, t=0.0, params=None):
            return 2.0 - x - u

    # x from 0 to 1: the bound falls from 2 to 1 on the way
    plant = LTISystem([[0.0]], [[1.0]])
    problem = PlanningProblem(
        plant,
        x0=[0.0],
        Xf=SingletonSet([1.0]),
        U=Slowing(),
        horizon=0.8,
        cost=QuadraticCost(np.zeros((1, 1)), np.eye(1)),
    )
    plan = TrajectoryOptimizationPlanner(problem, n_steps=8).solve().trajectory
    assert np.max(plan.u[0] + plan.x[0]) <= 2.0 + 1e-6


def test_the_collocated_plant_reads_the_absolute_time():
    problem = PlanningProblem(
        Clock(),
        cost=QuadraticCost(Q=[[1.0]], R=[[1.0]], S=[[0.0]], x_bar=[0.0], u_bar=[0.0]),
        horizon=1.0,
        t0=2.0,
        x0=[0.0],
    )
    law = DirectCollocationTranscription(n_steps=4)
    program = law.transcribe(problem)
    # x = (t² − t0²) / 2 under u = 0: the trapezoid is exact on a rate linear in t
    t = 2.0 + np.linspace(0.0, 1.0, 5)
    z = np.concatenate([(t**2 - 4.0) / 2, np.zeros(5)])
    np.testing.assert_allclose(program.h(z, program.params), 0.0, atol=1e-12)
