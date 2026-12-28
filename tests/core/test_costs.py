"""Costs and the optimizer."""

import copy

import numpy as np
import pytest

from minilink.core.costs import (
    QuadraticCost,
    SumCost,
    TimeCost,
)
from minilink.optimization.mathematical_program import MathematicalProgram
from minilink.optimization.optimizer import Optimizer
from tests.helpers import edited


def test_time_cost_from_system_targets_the_nominal_state():
    from minilink.core.system import DynamicSystem

    sys = DynamicSystem(state_dim=2, input_dim=1)
    sys.state.nominal_value = np.array([np.pi, 0.0])
    cost = TimeCost.from_system(sys, radius=0.1)
    np.testing.assert_array_equal(cost.x_bar, [np.pi, 0.0])
    assert cost.g(np.array([np.pi, 0.0]), np.zeros(1)) == 0.0
    assert cost.g(np.zeros(2), np.zeros(1)) == 1.0
    target = TimeCost.from_system(sys, x_bar=[1.0, 2.0])
    np.testing.assert_array_equal(target.x_bar, [1.0, 2.0])


def make_quadratic(n: int = 2, m: int = 1) -> QuadraticCost:
    return QuadraticCost(
        Q=np.eye(n),
        R=np.eye(m),
        S=np.zeros((n, n)),
        x_bar=np.zeros(n),
        u_bar=np.zeros(m),
    )


def test_a_sum_holding_one_cost_object_twice_is_refused():
    q = make_quadratic()
    for twice in (lambda: q + 10 * q, lambda: q + q, lambda: 2 * q + 3 * q):
        with pytest.raises(ValueError, match="11 \\* q"):
            twice()
    with pytest.raises(ValueError, match="twice"):
        SumCost.of(q, obstacle=q)
    with pytest.raises(ValueError, match="twice"):
        (q + make_quadratic()) + q

    # One weighted term, or a copy, is the same cost
    x = np.array([1.0, 2.0])
    u = np.array([3.0])
    assert (11 * q).g(x, u) == pytest.approx(11.0 * q.g(x, u))
    assert (q + 10 * copy.deepcopy(q)).g(x, u) == pytest.approx(11.0 * q.g(x, u))


def test_the_quadratic_bound_holds_for_an_indefinite_weight():
    from minilink.core.costs import quadratic_max
    from minilink.core.sets import BoxSet

    box = BoxSet([-1.0, -1.0], [1.0, 1.0])
    grid = np.stack(np.meshgrid(*[np.linspace(-1.0, 1.0, 41)] * 2), -1).reshape(-1, 2)
    for W in (np.diag([1.0, -1.0]), np.array([[1.0, 2.0], [2.0, -1.0]])):
        largest = np.max(np.einsum("ki,ij,kj->k", grid, W, grid))
        assert quadratic_max(W, [0.0, 0.0], box) >= largest - 1e-12


def total(cost, traj, discount_rate=0.0):
    """J = ∫ e^{−ρt} g dt + h(x(t_N)) along ``traj``."""
    _, running = cost.integrate(traj, discount_rate=discount_rate)
    return float(running[-1]) + float(cost.h(traj.x[:, -1], traj.t[-1]))


def test_compute_cost_scores_a_system_or_a_block_inside_a_diagram():
    import matplotlib

    matplotlib.use("Agg", force=True)
    from minilink import Pendulum
    from minilink.control import StateFeedback

    plant = Pendulum()
    plant.x0 = np.array([0.5, 0.0])
    cost = QuadraticCost.from_system(plant, S=np.eye(2))

    # Open loop: the plant's own trajectory
    traj = plant.compute_trajectory(tf=1.0, dt=0.05, verbose=False)
    assert plant.compute_cost(cost) == pytest.approx(total(cost, traj))

    # Closed loop: the plant as it ran inside the loop, last or given trajectory
    loop = StateFeedback(K=[[5.0, 1.0]]) @ plant
    loop_traj = loop.compute_trajectory(
        tf=1.0, dt=0.05, record=("plant:u",), verbose=False
    )
    J = total(cost, loop_traj.of("plant"))
    assert loop.compute_cost(cost, of=plant) == pytest.approx(J)
    assert loop.compute_cost(cost, of="plant", traj=loop_traj) == pytest.approx(J)

    # A run without the plant's input recorded: the cost rebuilds it from the states
    bare = loop.compute_trajectory(tf=1.0, dt=0.05, verbose=False)
    assert loop.compute_cost(cost, of="plant", traj=bare) == pytest.approx(J)

    # of=None scores the loop in its own (x, u): here x = plant state, u = r
    loop_cost = QuadraticCost.from_system(loop, S=np.eye(2))
    assert loop.compute_cost(loop_cost) == pytest.approx(total(loop_cost, loop_traj))

    result = loop.plot_cost(cost, of=plant, show=False)
    assert result is not None
    assert plant.plot_cost(cost, show=False) is not None


def test_a_quadratic_cost_of_two_weights_on_jax():
    pytest.importorskip("jax")
    import jax.numpy as jnp

    cost = QuadraticCost(np.diag([2.0, 1.0]), np.array([[0.5]]))
    g = cost.g(jnp.array([1.0, -2.0]), jnp.array([3.0]))
    assert isinstance(g, jnp.ndarray)
    assert float(g) == 10.5


def test_compute_cost_needs_a_trajectory_and_a_diagram_for_of():
    from minilink import Pendulum

    plant = Pendulum()
    cost = QuadraticCost.from_system(plant)
    with pytest.raises(ValueError, match="compute_trajectory"):
        plant.compute_cost(cost)
    plant.compute_trajectory(tf=0.1, dt=0.05, verbose=False)
    with pytest.raises(ValueError, match="not a diagram"):
        plant.compute_cost(cost, of=plant)


def _quadratic_program() -> MathematicalProgram:

    def J(z: np.ndarray):
        return z[0] ** 2

    def grad_J(z: np.ndarray) -> np.ndarray:
        return np.array([2.0 * z[0]])

    return MathematicalProgram(n_z=1, J=J, grad_J=grad_J)


def test_a_solve_always_records_the_backend_solves_wall_time():
    prog = _quadratic_program()
    opt = Optimizer(
        prog,
        z0=np.array([1.0]),
        method="slsqp",
        options={"disp": False, "maxiter": 50},
    )
    out = opt.solve()
    assert isinstance(out.solve_time_s, float)
    assert out.solve_time_s >= 0.0
    assert out.success


def test_scipy_minimize_disp_prints_report(capsys):
    prog = _quadratic_program()
    opt = Optimizer(
        prog,
        z0=np.array([1.0]),
        method="slsqp",
        options={"disp": False, "maxiter": 50},
    )
    out = opt.solve(verbose=True)
    captured = capsys.readouterr()
    assert "Optimization Program" in captured.out
    assert "method=" in captured.out
    assert "Running solver" in captured.out
    assert "OptimizationResult, success=" in captured.out
    assert "solve_time_s:" in captured.out
    assert out.solve_time_s is not None
    assert out.success


def test_the_optimizer_takes_a_list_of_callbacks():
    opt = Optimizer(
        _quadratic_program(),
        z0=np.array([1.0]),
        method="slsqp",
        options={"disp": False, "maxiter": 50},
    )
    first, second = [], []
    opt.solve(
        callback=[lambda z, J, t: first.append(J), lambda z, J, t: second.append(J)]
    )
    assert len(first) >= 1
    assert first == second


def test_ipopt_without_cyipopt_names_the_install(monkeypatch):
    import sys

    monkeypatch.setitem(sys.modules, "cyipopt", None)  # import cyipopt fails
    prog = MathematicalProgram(n_z=1, J=lambda z: float(z[0] ** 2))
    with pytest.raises(
        ImportError, match=r"conda install -c conda-forge cyipopt"
    ) as refusal:
        Optimizer(prog, z0=np.zeros(1), method="ipopt")
    assert isinstance(refusal.value.__cause__, ImportError)


# --- the method table: the program's class, "auto", and the first-order backend ---


def quadratic_program(**fields):
    from minilink.optimization.mathematical_program import MathematicalProgram

    target = np.array([1.0, -2.0])
    return MathematicalProgram(
        n_z=2,
        J=lambda z: (z - target) @ (z - target),
        grad_J=lambda z: 2.0 * (z - target),
        **fields,
    )


def test_auto_picks_by_class_and_a_method_the_class_refuses_is_refused():
    from minilink.optimization.optimizer import Optimizer

    assert (
        Optimizer(quadratic_program(), z0=np.zeros(2), method="auto").method == "l-bfgs"
    )
    constrained = quadratic_program(g=lambda z: z)
    assert Optimizer(constrained, z0=np.zeros(2), method="auto").method == "slsqp"
    with pytest.raises(ValueError, match="constrained"):
        Optimizer(constrained, z0=np.zeros(2), method="gd")
    with pytest.raises(ValueError, match="Unknown optimizer method"):
        Optimizer(quadratic_program(), z0=np.zeros(2), method="newton")


@pytest.mark.parametrize(
    "method", ["gd", "l-bfgs", pytest.param("adam", marks=pytest.mark.jax)]
)
def test_each_method_reaches_the_minimum(method):
    from minilink.optimization.optimizer import Optimizer

    native = method in ("gd", "adam")
    numbers = {"max_iterations": 2000, "learning_rate": 0.1} if native else {}
    result = Optimizer(
        quadratic_program(), z0=np.zeros(2), method=method, **numbers
    ).solve()
    np.testing.assert_allclose(result.z, [1.0, -2.0], atol=1e-4)


def test_gradient_descent_out_of_steps_is_not_a_success():
    from minilink.optimization.optimizer import Optimizer

    result = Optimizer(
        quadratic_program(),
        z0=np.zeros(2),
        method="gd",
        max_iterations=5,
        learning_rate=0.1,
    ).solve()
    assert not result.success
    np.testing.assert_allclose(
        result.stats["grad_norm"], np.linalg.norm(2.0 * (result.z - [1.0, -2.0]))
    )


def test_one_method_table_builds_every_solve_paths_adapter():
    from minilink.optimization.optimizer import make_optimizer_backend
    from minilink.optimization.optimizers.first_order import FirstOrderOptimizer
    from minilink.optimization.optimizers.scipy_minimize import ScipyMinimizeOptimizer

    slsqp = make_optimizer_backend("slsqp", options={"maxiter": 7})
    assert isinstance(slsqp, ScipyMinimizeOptimizer)
    assert slsqp.options == {
        "disp": False,
        "maxiter": 7,
    }  # the preset's, the caller's over it
    assert isinstance(make_optimizer_backend("adam"), FirstOrderOptimizer)

    with pytest.raises(ValueError, match="Unknown optimizer method"):
        make_optimizer_backend("newton")
    with pytest.raises(ValueError, match="name the method"):
        make_optimizer_backend("auto")


def test_a_program_without_parameters_refuses_values():
    from minilink.optimization.mathematical_program import MathematicalProgram

    program = MathematicalProgram(n_z=1, J=lambda z: z @ z)
    opt = Optimizer(program, z0=[1.0], method="l-bfgs")
    assert abs(opt.solve(params=opt.params).z[0]) < 1e-6
    with pytest.raises(ValueError, match="declares no parameters"):
        opt.solve(params={"c": 1.0})
    with pytest.raises(TypeError, match="must be a dict"):
        MathematicalProgram(n_z=1, J=lambda z, p: z @ z, params=[1.0])


def parametric_quadratic(backend):
    """``J(z; c, a) = ½ a ‖z − c‖² + ¼ ‖z‖⁴`` on a box: its minimizer a smooth function of ``c`` and ``a``."""
    from minilink.core.backends import array_module
    from minilink.optimization.mathematical_program import MathematicalProgram

    def J(z, params):
        xp = array_module(z)
        c = params["c"]
        a = params["a"]
        return 0.5 * a * xp.sum((z - c) ** 2) + 0.25 * xp.sum(z**2) ** 2

    return MathematicalProgram(
        n_z=2,
        J=J,
        backend=backend,
        lower=np.array([-3.0, -3.0]),
        upper=np.array([3.0, 3.0]),
        params={"c": np.array([1.0, -0.5]), "a": 2.0},
    )


@pytest.mark.parametrize("method", ["gd", "adam"])
def test_a_fixed_count_solve_on_numpy_takes_the_same_steps(method):
    def grad(z, params):
        a = params["a"]
        return a * (z - params["c"]) + np.sum(z**2) * z

    program = parametric_quadratic("numpy")
    program = type(program)(**{**program.__dict__, "grad_J": grad})
    fixed = Optimizer(
        program,
        z0=[0.0, 0.0],
        method=method,
        max_iterations=25,
        learning_rate=0.05,
        n_iterations=25,
    )
    loop = Optimizer(
        program, z0=[0.0, 0.0], method=method, max_iterations=25, learning_rate=0.05
    )
    np.testing.assert_allclose(fixed.solve().z, loop.solve().z, rtol=1e-12)

    # A count is for the native methods, and a whole number
    with pytest.raises(ValueError, match="native methods"):
        Optimizer(program, z0=[0.0, 0.0], method="l-bfgs", n_iterations=10)
    with pytest.raises(ValueError, match="positive whole number"):
        Optimizer(program, z0=[0.0, 0.0], method=method, n_iterations=0)


def exponential_fit(backend="numpy", params=None, **fields):
    """``y = a e^{−b t}`` sampled at ``a = 2000``, ``b = 0.5``: two decisions of very different sizes."""
    from minilink.core.backends import array_module
    from minilink.optimization import LeastSquaresProgram

    t = np.linspace(0.0, 4.0, 30)
    y = 2000.0 * np.exp(-0.5 * t)

    def residual(z, params=None):
        gain = 1.0 if params is None else params["gain"]
        return gain * z[0] * array_module(z).exp(-z[1] * t) - y

    return LeastSquaresProgram(
        n_z=2,
        residual=residual,
        backend=backend,
        params=params,
        z0=[100.0, 2.0],
        **fields,
    )


@pytest.mark.parametrize(
    "backend", ["numpy", pytest.param("jax", marks=pytest.mark.jax)]
)
def test_a_least_squares_program_is_solved_on_its_residual(backend):
    program = exponential_fit(backend)
    r = np.asarray(program.residual(program.z0))
    assert program.J(program.z0) == pytest.approx(0.5 * r @ r)

    optimizer = Optimizer(program)
    assert optimizer.method == "least-squares"
    result = optimizer.solve()
    np.testing.assert_allclose(result.z, [2000.0, 0.5], rtol=1e-6)
    assert result.success and result.J == pytest.approx(0.0, abs=1e-6)

    # The box, and the program's numbers rebound
    bounded = Optimizer(exponential_fit(backend, lower=[0.0, 0.6])).solve()
    assert bounded.z[1] == pytest.approx(0.6)
    parametric = Optimizer(exponential_fit(backend, params={"gain": 1.0}))
    halved = parametric.solve(params=edited(parametric.params, {"gain": 2.0}))
    np.testing.assert_allclose(halved.z, [1000.0, 0.5], rtol=1e-6)


def test_the_least_squares_method_needs_a_residual():
    from minilink.optimization import LeastSquaresProgram

    with pytest.raises(ValueError, match="does not take a unconstrained"):
        Optimizer(quadratic_program(), z0=np.zeros(2), method="least-squares")
    with pytest.raises(ValueError, match="needs its residual"):
        LeastSquaresProgram(n_z=2)
    with pytest.raises(NotImplementedError, match="callback"):
        Optimizer(exponential_fit()).solve(callback=lambda z, J, t: None)
