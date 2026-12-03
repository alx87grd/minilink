"""The mathematical program and the optimizer that solves it."""

from __future__ import annotations

import time
from dataclasses import dataclass

import numpy as np
from scipy.optimize import minimize


@dataclass(frozen=True)
class MathematicalProgram:
    """
    min_z J(z; p)  s.t.  h(z; p) = 0,  g(z; p) ≥ 0,  lower ≤ z ≤ upper.

    A frozen record of pure functions of ``(z, params)``. ``unpack`` reads a ``z``
    back as the caller's own object (a parameter tree, a plan); ``z0`` is the
    caller's start.
    """

    n_z: int
    J: object
    h: object = None
    g: object = None
    lower: object = None
    upper: object = None
    params: object = None
    backend: str = "numpy"
    z0: object = None
    unpack: object = None


@dataclass(frozen=True)
class OptimizationResult:
    """One solve's account: the minimizer, its objective, the solver's verdict."""

    z: np.ndarray
    J: float
    success: bool
    n_iterations: int
    solve_time_s: float | None
    message: str = ""

    def __str__(self):
        return f"OptimizationResult(J={float(self.J):.6g}, success={self.success}, n_iterations={self.n_iterations})"


class Optimizer:
    """
    Solve a ``MathematicalProgram`` by one method.

    ``method``: ``"slsqp"``, ``"l-bfgs"`` (SciPy), ``"ipopt"`` (``cyipopt``),
    ``"gd"``, ``"adam"`` (native, ``n_iterations`` steps projected on the box),
    ``"auto"`` (``l-bfgs`` without constraint rows, else ``slsqp``). ``options`` is
    an external solver's dict; ``**method_numbers`` a native method's numbers.
    """

    def __init__(self, program, z0=None, *, method="auto", options=None, n_iterations=None, **method_numbers):
        self.program = program
        self.z0 = program.z0 if z0 is None else z0
        self.method = method_of(program, method)
        self.options = {} if options is None else dict(options)
        self.n_iterations = n_iterations
        self.method_numbers = method_numbers
        self.functions = functions_of(program)

    def solve(self, *, params=None, z0=None, verbose=False):
        params = self.program.params if params is None else params
        z0 = self.z0 if z0 is None else z0

        start = time.perf_counter()
        if self.method in ("gd", "adam"):
            z, J = native_descent(self.functions, z0, params, self.program, self.method, self.n_iterations, self.method_numbers)
            result = OptimizationResult(z, J, True, self.n_iterations, None)
            return result
        if self.method == "ipopt":
            z, J, success, n_it, msg = ipopt_solve(self.functions, z0, params, self.program, self.options)
        else:
            z, J, success, n_it, msg = scipy_solve(self.functions, z0, params, self.program, self.method, self.options)
        solve_time_s = time.perf_counter() - start

        result = OptimizationResult(z, J, success, n_it, solve_time_s, msg)
        if verbose:
            print(result)

        return result


###############################################################################
# Internal machinery
###############################################################################


def method_of(program, method):
    """Resolve ``"auto"``: L-BFGS-B without constraint rows, SLSQP with them."""
    if method != "auto":
        return method
    return "l-bfgs" if program.h is None and program.g is None else "slsqp"


def functions_of(program):
    """The program's functions and their derivatives: autodiff on JAX, none on NumPy (the solver differences)."""
    fns = {"J": program.J, "h": program.h, "g": program.g}
    if program.backend != "jax":
        return fns | {"dJ": None, "dh": None, "dg": None}

    import jax

    fns = {key: (None if fn is None else jax.jit(fn)) for key, fn in fns.items()}
    fns["dJ"] = jax.jit(jax.grad(program.J))
    fns["dh"] = None if program.h is None else jax.jit(jax.jacfwd(program.h))
    fns["dg"] = None if program.g is None else jax.jit(jax.jacfwd(program.g))
    return fns


def host(fn, params):
    """A function of ``z`` alone on NumPy floats, for an external solver."""
    if fn is None:
        return None
    return lambda z: np.asarray(fn(z, params), dtype=float)


def bounds_of(program):
    if program.lower is None and program.upper is None:
        return None
    n = program.n_z
    lower = np.full(n, -np.inf) if program.lower is None else np.asarray(program.lower, float)
    upper = np.full(n, np.inf) if program.upper is None else np.asarray(program.upper, float)
    return list(zip(np.where(np.isfinite(lower), lower, None), np.where(np.isfinite(upper), upper, None)))


def scipy_solve(fns, z0, params, program, method, options):
    J, dJ = host(fns["J"], params), host(fns["dJ"], params)
    constraints = []
    if fns["h"] is not None:
        constraints.append({"type": "eq", "fun": host(fns["h"], params), "jac": host(fns["dh"], params)})
    if fns["g"] is not None:
        constraints.append({"type": "ineq", "fun": host(fns["g"], params), "jac": host(fns["dg"], params)})
    constraints = [{k: v for k, v in c.items() if v is not None} for c in constraints]
    scipy_method = {"slsqp": "SLSQP", "l-bfgs": "L-BFGS-B", "trust-constr": "trust-constr"}[method]
    kwargs = {"constraints": constraints} if constraints else {}

    res = minimize(J, np.asarray(z0, float), jac=dJ, method=scipy_method, bounds=bounds_of(program), options=options, **kwargs)

    return res.x, float(res.fun), bool(res.success), int(res.get("nit", 0)), str(res.message)


def ipopt_solve(fns, z0, params, program, options):
    import cyipopt

    J, dJ = host(fns["J"], params), host(fns["dJ"], params)
    constraints = []
    if fns["h"] is not None:
        constraints.append({"type": "eq", "fun": host(fns["h"], params), "jac": host(fns["dh"], params)})
    if fns["g"] is not None:
        constraints.append({"type": "ineq", "fun": host(fns["g"], params), "jac": host(fns["dg"], params)})
    res = cyipopt.minimize_ipopt(J, np.asarray(z0, float), jac=dJ, bounds=bounds_of(program), constraints=constraints, options=options)
    return res.x, float(res.fun), bool(res.success), int(res.get("nit", 0)), str(res.message)


def native_descent(fns, z0, params, program, method, n_iterations, numbers):
    """``n_iterations`` steps of gradient descent or Adam, projected on the box; one ``lax.scan`` on JAX."""
    import jax
    import jax.numpy as jnp

    alpha = numbers.get("learning_rate", 1e-2)
    b1 = numbers.get("b1", 0.9)
    b2 = numbers.get("b2", 0.999)
    eps = numbers.get("eps", 1e-8)
    lower = -jnp.inf if program.lower is None else jnp.asarray(program.lower)
    upper = jnp.inf if program.upper is None else jnp.asarray(program.upper)
    grad = jax.grad(program.J)

    def gd_step(z, k):
        # z ← Π(z − α ∇J)
        z_next = jnp.clip(z - alpha * grad(z, params), lower, upper)
        return z_next, None

    def adam_step(state, k):
        z, m, v = state
        d = grad(z, params)
        # m ← β₁ m + (1 − β₁) ∇J,  v ← β₂ v + (1 − β₂) ∇J²
        m = b1 * m + (1 - b1) * d
        v = b2 * v + (1 - b2) * d**2
        m_hat = m / (1 - b1 ** (k + 1))
        v_hat = v / (1 - b2 ** (k + 1))
        z_next = jnp.clip(z - alpha * m_hat / (jnp.sqrt(v_hat) + eps), lower, upper)
        return (z_next, m, v), None

    z0 = jnp.asarray(z0, dtype=float)
    ks = jnp.arange(n_iterations)
    if method == "gd":
        z, _ = jax.lax.scan(gd_step, z0, ks)
    else:
        (z, _, _), _ = jax.lax.scan(adam_step, (z0, jnp.zeros_like(z0), jnp.zeros_like(z0)), ks)
    J = program.J(z, params)

    return z, J
