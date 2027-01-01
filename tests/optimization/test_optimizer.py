"""The optimizers: the method table, the first-order methods, the refusals."""

import numpy as np
import pytest

from minilink.core.backends import array_module
from minilink.optimization import LeastSquaresProgram
from minilink.optimization.evaluators.compiler import compile_program_evaluator
from minilink.optimization.evaluators.scaled_evaluator import ScaledProgramEvaluator
from minilink.optimization.mathematical_program import MathematicalProgram
from minilink.optimization.optimizer import Optimizer
from minilink.optimization.optimizers.first_order import GradientDescentLaw
from tests.helpers import edited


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


def test_gradient_descent_starts_on_the_box():
    law = GradientDescentLaw(0.1, np.array([-1.0]), np.array([1.0]))
    state = law.init(np.array([5.0]))
    # z0 = 5 projected on 1, then 1 − 0.1 · 1 for ∇J = z
    np.testing.assert_allclose(law.update(state["z"], state)["z"], [0.9])


def test_a_mathematical_program_without_a_start_has_none():

    def J(z: np.ndarray):
        return z @ z

    program = MathematicalProgram(n_z=2, J=J, metadata={"source": "test"})
    assert program.backend == "numpy"
    assert program.n_z == 2
    assert program.z0 is None
    assert program.metadata == {"source": "test"}
    with pytest.raises(ValueError, match=r"z0 must have shape \(2,\)"):
        MathematicalProgram(n_z=2, J=J, z0=np.zeros(3))


def test_mathematical_program_validates_bounds_order():
    with pytest.raises(ValueError, match="lower bounds must be less"):
        MathematicalProgram(
            n_z=1, J=lambda z: z[0] * z[0], lower=np.array([2.0]), upper=np.array([1.0])
        )


@pytest.mark.jax
def test_a_declared_sparsity_gives_the_same_derivatives():
    # h_i = z_i z_{i+1} − 1: each row reads two neighbours, and ∂h/∂z is the program's own
    jnp = pytest.importorskip("jax.numpy")
    program = MathematicalProgram(
        n_z=3,
        J=lambda z: (z**4).sum(),
        h=lambda z: z[:-1] * z[1:] - 1.0,
        jac_h=lambda z: jnp.array([[z[1], z[0], 0.0], [0.0, z[2], z[1]]]),
        sparsity={
            "hess_J": (np.arange(3), np.arange(3)),
            "jac_h": (np.array([0, 0, 1, 1]), np.array([0, 1, 1, 2])),
        },
        backend="jax",
    )
    full, sparse = (
        ScaledProgramEvaluator(
            compile_program_evaluator(program, "jax", use_hessian=True, sparse=sparse),
            np.array([2.0, 0.5, 4.0]),
            3.0,
        )
        for sparse in (False, True)
    )
    z, lam = np.array([1.0, 2.0, -0.5]), np.array([3.0, -2.0])

    np.testing.assert_allclose(sparse.jac_h(z).toarray(), full.jac_h(z))
    np.testing.assert_allclose(sparse.hess_J(z).toarray(), full.hess_J(z))
    np.testing.assert_allclose(sparse.hess_h(z, lam).toarray(), full.hess_h(z, lam))


def test_a_sparsity_without_a_derivative_of_the_program_is_refused():
    places = (np.arange(2), np.arange(2))
    with pytest.raises(ValueError, match="jac_h"):
        MathematicalProgram(
            n_z=2, J=lambda z: z @ z, h=lambda z: z - 1.0, sparsity={"hess_J": places}
        )


@pytest.mark.ipopt
@pytest.mark.jax
def test_ipopt_takes_the_exact_second_derivatives_unless_told_not_to():
    pytest.importorskip("cyipopt")
    pytest.importorskip("jax")
    program = MathematicalProgram(
        n_z=2, J=lambda z: (z**4).sum(), h=lambda z: z[:1] * z[1:] - 1.0, backend="jax"
    )

    def takes_them(**settings):
        compiled = Optimizer(program, z0=np.ones(2), **settings).compiled
        return compiled.has_hessian and compiled.has_constraint_hessians

    assert takes_them(method="ipopt")
    assert not takes_them(method="ipopt", use_hessian=False)
    assert not takes_them(method="slsqp")
