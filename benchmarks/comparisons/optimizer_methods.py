"""Every ``Optimizer`` method on textbook programs, each with a known optimum.

Each program runs every method its class admits; one not installed shows its error.
"""

import numpy as np

from benchmarks.harness import REPO_ROOT, table, timed
from minilink.optimization.mathematical_program import (
    MathematicalProgram,
    program_class,
)
from minilink.optimization.optimizer import PROGRAM_CLASSES, Optimizer


def quadratic():
    """min ½ ‖z - c‖²: the optimum is c."""
    c = np.array([1.0, 2.0, 3.0])
    program = MathematicalProgram(
        n_z=3, J=lambda z: 0.5 * np.sum((z - c) ** 2), grad_J=lambda z: z - c
    )
    return program, np.zeros(3), c


def rosenbrock(n=5):
    """min Σ 100 (z_{i+1} - z_i²)² + (1 - z_i)²: the optimum is all ones."""

    def J(z):
        return np.sum(100.0 * (z[1:] - z[:-1] ** 2) ** 2 + (1.0 - z[:-1]) ** 2)

    def grad_J(z):
        dJ = np.zeros_like(z)
        dJ[:-1] = -400.0 * z[:-1] * (z[1:] - z[:-1] ** 2) - 2.0 * (1.0 - z[:-1])
        dJ[1:] += 200.0 * (z[1:] - z[:-1] ** 2)
        return dJ

    program = MathematicalProgram(n_z=n, J=J, grad_J=grad_J)
    return program, np.tile([-1.2, 1.0], n)[:n], np.ones(n)


def box_quadratic(n=4):
    """min ½ ‖z‖² subject to z ≥ 1: the optimum is on the bound, all ones."""
    program = MathematicalProgram(
        n_z=n,
        J=lambda z: 0.5 * np.sum(z**2),
        grad_J=lambda z: z,
        lower=np.ones(n),
        upper=np.full(n, np.inf),
    )
    return program, 2.0 * np.ones(n), np.ones(n)


def circle():
    """min z₁ + z₂ subject to z₁² + z₂² = 1: the optimum is -(1, 1)/√2."""
    program = MathematicalProgram(
        n_z=2,
        J=lambda z: z[0] + z[1],
        grad_J=lambda z: np.array([1.0, 1.0]),
        h=lambda z: np.array([z[0] ** 2 + z[1] ** 2 - 1.0]),
        jac_h=lambda z: np.array([[2.0 * z[0], 2.0 * z[1]]]),
    )
    return program, np.array([-0.5, -0.5]), -np.ones(2) / np.sqrt(2.0)


def inequality_quadratic():
    """min (z₁ - 2)² + (z₂ - 1)² subject to z₁ + z₂ ≤ 1, z ≥ 0: the optimum is (1, 0)."""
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


PROGRAMS = {
    "quadratic": quadratic,
    "Rosenbrock": rosenbrock,
    "box quadratic": box_quadratic,
    "circle": circle,
    "inequality quadratic": inequality_quadratic,
}


def main():
    def run(options):
        build, method = options
        program, z0, z_star = build()
        optimizer = Optimizer(program, z0=z0, method=method)
        result, cold_s, warm_s = timed(optimizer.solve)
        return {
            "success": result.success,
            "distance to optimum": float(np.linalg.norm(np.asarray(result.z) - z_star)),
            "iterations": result.stats.get("nit", ""),
            "cold [s]": cold_s,
            "warm [s]": warm_s,
        }

    rows = {
        f"{name}, {method}": (build, method)
        for name, build in PROGRAMS.items()
        for method in PROGRAM_CLASSES[program_class(build()[0])]
    }
    table(
        rows,
        run,
        title="Optimizer methods on textbook programs",
        save=REPO_ROOT / "benchmarks" / "reports" / "comparisons" / "optimizer_methods",
    )


if __name__ == "__main__":
    main()
