"""Optimization: each method against the known optimum of a textbook program."""

import numpy as np
import pytest

from minilink import MathematicalProgram, Optimizer

# Tight stops, so the distance to the optimum is the method's, not its default tolerance
OPTIONS = {
    "l-bfgs": {"gtol": 1e-12, "ftol": 1e-15},
    "slsqp": {"ftol": 1e-12},
    "trust-constr": {"gtol": 1e-12, "xtol": 1e-12, "maxiter": 5000},
}


def quadratic():
    """min ½ ‖z − c‖²: z* = c."""
    c = np.array([1.0, 2.0, 3.0])
    program = MathematicalProgram(
        n_z=3, J=lambda z: 0.5 * (z - c) @ (z - c), grad_J=lambda z: z - c
    )
    return program, np.zeros(3), c


def rosenbrock():
    """min Σ 100 (z_{i+1} − z_i²)² + (1 − z_i)²: z* = (1, …, 1)."""

    def J(z):
        return np.sum(100.0 * (z[1:] - z[:-1] ** 2) ** 2 + (1.0 - z[:-1]) ** 2)

    def grad_J(z):
        dJ = np.zeros_like(z)
        dJ[:-1] = -400.0 * z[:-1] * (z[1:] - z[:-1] ** 2) - 2.0 * (1.0 - z[:-1])
        dJ[1:] += 200.0 * (z[1:] - z[:-1] ** 2)
        return dJ

    program = MathematicalProgram(n_z=5, J=J, grad_J=grad_J)
    return program, np.array([-1.2, 1.0, -1.2, 1.0, -1.2]), np.ones(5)


def bounded_quadratic():
    """min ½ ‖z‖² subject to z ≥ 1: z* = (1, …, 1), on the bound."""
    program = MathematicalProgram(
        n_z=4,
        J=lambda z: 0.5 * z @ z,
        grad_J=lambda z: z,
        lower=np.ones(4),
        upper=np.full(4, np.inf),
    )
    return program, 2.0 * np.ones(4), np.ones(4)


def circle():
    """min z₁ + z₂ subject to z₁² + z₂² = 1: z* = −(1, 1)/√2."""
    program = MathematicalProgram(
        n_z=2,
        J=lambda z: z[0] + z[1],
        grad_J=lambda z: np.array([1.0, 1.0]),
        h=lambda z: np.array([z[0] ** 2 + z[1] ** 2 - 1.0]),
        jac_h=lambda z: np.array([[2.0 * z[0], 2.0 * z[1]]]),
    )
    return program, np.array([-0.5, -0.5]), -np.ones(2) / np.sqrt(2.0)


def inequality_quadratic():
    """min (z₁ − 2)² + (z₂ − 1)² subject to z₁ + z₂ ≤ 1, z ≥ 0: z* = (1, 0)."""
    program = MathematicalProgram(
        n_z=2,
        J=lambda z: (z[0] - 2.0) ** 2 + (z[1] - 1.0) ** 2,
        grad_J=lambda z: np.array([2.0 * (z[0] - 2.0), 2.0 * (z[1] - 1.0)]),
        g=lambda z: np.array([1.0 - z[0] - z[1]]),
        jac_g=lambda z: np.array([[-1.0, -1.0]]),
        lower=np.zeros(2),
        upper=np.full(2, np.inf),
    )
    return program, np.array([0.5, 0.5]), np.array([1.0, 0.0])


# (program, method, distance to z*): an interior-point method approaches an active
# bound or inequality as its barrier vanishes, so its distance there is wider
CASES = [
    (quadratic, "l-bfgs", 1e-10),
    (quadratic, "slsqp", 1e-10),
    (quadratic, "trust-constr", 1e-10),
    (rosenbrock, "l-bfgs", 1e-8),
    (rosenbrock, "slsqp", 1e-7),
    (rosenbrock, "trust-constr", 1e-10),
    (bounded_quadratic, "l-bfgs", 1e-10),
    (bounded_quadratic, "slsqp", 1e-10),
    (bounded_quadratic, "trust-constr", 1e-4),
    (circle, "slsqp", 1e-10),
    (circle, "trust-constr", 1e-10),
    (inequality_quadratic, "slsqp", 1e-10),
    (inequality_quadratic, "trust-constr", 1e-4),
]


@pytest.mark.parametrize(
    "build, method, distance",
    CASES,
    ids=[f"{build.__name__}-{method}" for build, method, _ in CASES],
)
def test_each_method_reaches_the_known_optimum(build, method, distance):
    program, z0, z_star = build()

    result = Optimizer(program, z0=z0, method=method, options=OPTIONS[method]).solve()

    assert result.success
    np.testing.assert_allclose(result.z, z_star, rtol=0.0, atol=distance)


def test_gradient_descent_on_a_quadratic_contracts_by_its_closed_form(backend):
    # J = ½ zᵀAz − bᵀz, A ≻ 0: z_{k+1} − z* = (I − αA)(z_k − z*), so after K steps
    # z_K = z* + (I − αA)^K (z₀ − z*)
    A = np.array([[3.0, 1.0], [1.0, 2.0]])
    b = np.array([1.0, -1.0])
    z0 = np.array([2.0, -3.0])
    alpha = 0.1
    K = 25
    program = MathematicalProgram(
        n_z=2, J=lambda z: 0.5 * z @ A @ z - b @ z, grad_J=lambda z: A @ z - b
    )

    z_star = np.linalg.solve(A, b)
    z_K = z_star + np.linalg.matrix_power(np.eye(2) - alpha * A, K) @ (z0 - z_star)

    result = Optimizer(
        program,
        z0=z0,
        method="gd",
        backend=backend,
        n_iterations=K,
        learning_rate=alpha,
    ).solve()
    np.testing.assert_allclose(result.z, z_K, rtol=0.0, atol=1e-14)


def test_the_first_adam_step_is_the_normalized_gradient(backend):
    # m₁ = (1 − β₁) g, v₁ = (1 − β₂) g², α₁ = α √(1 − β₂) / (1 − β₁):
    # z₁ = z₀ − α₁ m₁ / (√v₁ + ε) = z₀ − α g / (|g| + ε / √(1 − β₂))
    A = np.array([[3.0, 1.0], [1.0, 2.0]])
    b = np.array([1.0, -1.0])
    z0 = np.array([2.0, -3.0])
    alpha = 0.1
    beta2 = 0.999
    eps = 1e-8
    program = MathematicalProgram(
        n_z=2, J=lambda z: 0.5 * z @ A @ z - b @ z, grad_J=lambda z: A @ z - b
    )

    g = A @ z0 - b
    z1 = z0 - alpha * g / (np.abs(g) + eps / np.sqrt(1.0 - beta2))

    result = Optimizer(
        program,
        z0=z0,
        method="adam",
        backend=backend,
        n_iterations=1,
        learning_rate=alpha,
        b2=beta2,
        eps=eps,
    ).solve()
    np.testing.assert_allclose(result.z, z1, rtol=0.0, atol=1e-15)
