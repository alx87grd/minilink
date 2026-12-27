"""The scaled solve: ``Optimizer(scale=)`` and the planner's, in the program's units outside."""

import numpy as np
import pytest

from minilink.core.backends import array_module
from minilink.optimization import LeastSquaresProgram, MathematicalProgram, Optimizer
from tests.unittest.planning_helpers import edited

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


def test_decisions_of_different_sizes_are_solved():
    # Unscaled, L-BFGS stops far from the minimum
    raw = Optimizer(valley()).solve()
    assert abs(raw.z[1] / SIZES[1] - 1.0) > 0.1

    result = Optimizer(valley(), scale="auto").solve()
    np.testing.assert_allclose(result.z / SIZES, 1.0, rtol=1e-4)
    assert result.J == pytest.approx(valley().J(result.z), abs=1e-15)

    # The sizes given, and a program without a gradient
    given = Optimizer(valley(), scale=SIZES).solve()
    np.testing.assert_allclose(given.z / SIZES, 1.0, rtol=1e-4)
    differences = Optimizer(valley(grad_J=None), scale="auto").solve()
    np.testing.assert_allclose(differences.z / SIZES, 1.0, rtol=1e-2)


@pytest.mark.parametrize("bounded", [False, True])
def test_the_solve_does_not_depend_on_the_units(bounded):
    def solve(units, unit_J):
        size = SIZES * units
        box = {"lower": -2.0 * size, "upper": np.array([0.5, 4.0]) * size}
        program = valley(units, unit_J, **(box if bounded else {}))
        return Optimizer(program, scale="auto").solve()

    # Units that are powers of two: the same iterates to the last bit
    units, unit_J = np.array([2.0**-20, 2.0**10]), 2.0**30
    reference = solve(np.ones(2), 1.0)
    other = solve(units, unit_J)
    np.testing.assert_array_equal(other.z / units, reference.z)
    assert other.J / unit_J == reference.J
    assert other.n_iterations == reference.n_iterations
    if bounded:
        assert reference.z[0] == 0.5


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


@pytest.mark.jax
def test_a_scaled_solve_reuses_the_compiled_program_and_traces():
    jax = pytest.importorskip("jax")
    traces = []

    def J(z, params):
        traces.append(1)
        return ((z[0] - params["a"]) ** 2 + (z[1] / 6.0e4 - 1.0) ** 2) ** 2

    program = MathematicalProgram(
        n_z=2, J=J, params={"a": 2.0}, backend="jax", z0=[1.0, 3.0e4]
    )
    host = Optimizer(program, scale="auto")
    host.solve(params=edited(host.params, {"a": 2.5}))
    n_traces = len(traces)
    result = host.solve(params=edited(host.params, {"a": 3.0}))
    assert len(traces) == n_traces
    np.testing.assert_allclose(result.z, [3.0, 6.0e4], rtol=2e-2)

    native = Optimizer(
        program, scale="auto", method="gd", learning_rate=0.002, n_iterations=50
    )

    def z_of(a):
        return native.solve(params=edited(native.params, {"a": a})).z[0]

    slope = jax.jit(jax.grad(z_of))(2.0)
    eps = 1e-5
    assert float(slope) == pytest.approx(
        float(z_of(2.0 + eps) - z_of(2.0 - eps)) / (2 * eps), rel=1e-5
    )


def test_a_start_without_a_slope_and_a_wrong_scale():
    flat = MathematicalProgram(n_z=2, J=lambda z: z @ z, grad_J=lambda z: 2.0 * z)
    optimizer = Optimizer(flat, z0=np.zeros(2), scale="auto")
    assert optimizer.c == 1.0
    np.testing.assert_array_equal(optimizer.s, 1.0)

    for scale in ("box", [1.0], [1.0, 0.0], [1.0, np.inf]):
        with pytest.raises(ValueError):
            Optimizer(flat, z0=np.ones(2), scale=scale)


@pytest.mark.jax
@pytest.mark.parametrize("box", [True, False])
def test_a_plan_of_a_plant_in_newtons_and_radians(box):
    from minilink import PlanningProblem, QuadraticCost, TrajectoryOptimizationPlanner
    from minilink.catalog import Boat2D

    plant = Boat2D()
    thrust = np.array([1.0e4, 1.0e3])  # [N]
    W = np.diag([0.01, 0.01, 1.0, 0.1, 0.1, 0.5])
    cost = QuadraticCost(Q=W, R=np.diag(0.1 / thrust**2), S=10.0 * W, x_bar=np.zeros(6))
    problem = PlanningProblem(
        plant,
        x0=np.array([-8.0, -5.0, 0.5, 0.0, 0.0, 0.0]),
        cost=cost,
        horizon=10.0,
        U=plant.input_box,
        X=plant.state.box if box else None,
    )

    def solve(scale):
        planner = TrajectoryOptimizationPlanner(
            problem, n_steps=10, backend="jax", scale=scale
        )
        return planner, planner.solve().record

    planner, scaled = solve("auto")
    _, raw = solve(None)
    assert scaled.success and scaled.J <= raw.J * (1.0 + 1e-6)
    assert scaled.n_iterations < 0.5 * raw.n_iterations

    # One size per state and input, the same at every knot
    s = planner.last_optimizer.s.reshape(8, 11)
    assert np.all(s == s[:, :1])

    # The compiled face solves the same program
    pv = planner.compile()
    _, status = pv.solve()
    assert status["J"] == pytest.approx(scaled.J, rel=1e-6)


@pytest.mark.parametrize("offset", [0.0, 1e-14, 1e-9])
def test_a_start_at_a_minimum_does_not_blow_up_the_objective(offset):
    # At a = 1 the start is the minimum, to rounding; the solve is asked at a = 3
    def J(z, params):
        a = params["a"]
        return (z[0] - a) ** 2 + 3.0 * (z[1] - 1.0) ** 2 + 0.1 * (z[0] * z[1] - a) ** 2

    program = MathematicalProgram(
        n_z=2,
        J=J,
        h=lambda z, params: z[:1] + z[1:] - params["a"] - 1.0,
        params={"a": 1.0},
        z0=[1.0 + offset, 1.0],
    )
    optimizer = Optimizer(program, scale="auto")
    assert optimizer.c == 1.0
    result = optimizer.solve(params=edited(optimizer.params, {"a": 3.0}))
    np.testing.assert_allclose(result.z, [3.0, 1.0], atol=1e-4)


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
