"""The mathematical program and the optimizer that solves it.

The trajectory-optimization prototype (round 1) with round 2's amendments (trajopt 8): the methods
``slsqp``, ``l-bfgs``, ``ipopt``, ``gd``, ``adam`` and ``auto``, ``n_iterations`` and ``callback=``
kept; ``trust-constr``, ``use_hessian`` and the program-evaluator layer gone. The program binds
its derivatives once (``jax.grad`` and ``jax.jacfwd`` on JAX; SciPy's differences on NumPy).
"""

import time
from dataclasses import dataclass

import numpy as np

###############################################################################
# Public API
###############################################################################


@dataclass(frozen=True)
class MathematicalProgram:
    """
    min_z J(z; p)  s.t.  h(z; p) = 0,  g(z; p) ≥ 0,  lower ≤ z ≤ upper.

    A frozen record of pure functions of ``(z, p)``; ``params`` is the ``p`` they read by
    default. A program without ``params`` has functions of ``z`` alone. ``unpack(z)`` reads a ``z`` back as the caller's own object (a parameter tree, a
    plan); ``z0`` is the caller's start.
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
        return (f"OptimizationResult(J={float(self.J):.6g}, success={bool(self.success)}, "
                f"n_iterations={self.n_iterations})")


class Optimizer:
    """
    Solve a ``MathematicalProgram`` by one method.

    ``method``: ``"slsqp"``, ``"l-bfgs"`` (SciPy), ``"ipopt"`` (``cyipopt``), ``"gd"``,
    ``"adam"`` (native, ``n_iterations`` steps projected on the box, one ``lax.scan``),
    ``"auto"`` (``l-bfgs`` without constraint rows, else ``slsqp``). ``options`` is an external
    solver's dict; ``**method_numbers`` a native method's numbers (``learning_rate`` …).
    """

    def __init__(self, program, z0=None, *, method="auto", options=None, n_iterations=None,
                 **method_numbers):
        self.program = program if program.params is not None else of_z_and_p(program)
        self.z0 = program.z0 if z0 is None else z0
        self.method = method_of(program, method)
        self.options = {} if options is None else dict(options)
        self.n_iterations = 100 if n_iterations is None else int(n_iterations)
        self.method_numbers = method_numbers
        self.functions = functions_of(self.program)

    def solve(self, *, params=None, z0=None, callback=None, verbose=False):
        """``z* = argmin J(z; p)`` from ``z0``; ``callback(z)`` after each iteration of an external solver."""
        params = self.program.params if params is None else params
        z0 = self.z0 if z0 is None else z0

        start = time.perf_counter()
        if self.method in ("gd", "adam"):
            z, J = native_descent(self.program, z0, params, self.method, self.n_iterations, self.method_numbers)
            return OptimizationResult(z, J, True, self.n_iterations, None)
        if self.method == "ipopt":
            z, J, success, n_it, msg = ipopt_solve(self.functions, z0, params, self.program, self.options)
        else:
            z, J, success, n_it, msg = scipy_solve(self.functions, z0, params, self.program, self.method,
                                                   self.options, callback)
        result = OptimizationResult(z, J, success, n_it, time.perf_counter() - start, msg)
        if verbose:
            print(result)

        return result


###############################################################################
# Internal machinery
###############################################################################


def of_z_and_p(program):
    """The program with ``J``, ``h``, ``g`` of ``(z, p)``: a program without ``params`` writes them of ``z`` alone."""
    from dataclasses import replace

    def lifted(fn):
        return None if fn is None else (lambda z, p=None: fn(z))

    return replace(program, J=lifted(program.J), h=lifted(program.h), g=lifted(program.g))


def method_of(program, method):
    """Resolve ``"auto"``: L-BFGS-B without constraint rows, SLSQP with them."""
    if method not in ("auto", "slsqp", "l-bfgs", "ipopt", "gd", "adam"):
        raise ValueError(f"Unknown method {method!r}: 'slsqp', 'l-bfgs', 'ipopt', 'gd', 'adam' or 'auto'")
    if method != "auto":
        return method
    return "l-bfgs" if program.h is None and program.g is None else "slsqp"


def functions_of(program):
    """The program's functions and their derivatives: autodiff on JAX, none on NumPy (the solver differences)."""
    functions = {"J": program.J, "h": program.h, "g": program.g}
    if program.backend != "jax":
        return functions | {"dJ": None, "dh": None, "dg": None}

    import jax

    functions = {key: (None if fn is None else jax.jit(fn)) for key, fn in functions.items()}
    functions["dJ"] = jax.jit(jax.grad(program.J))
    functions["dh"] = None if program.h is None else jax.jit(jax.jacfwd(program.h))
    functions["dg"] = None if program.g is None else jax.jit(jax.jacfwd(program.g))
    return functions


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


def constraints_of(functions, params):
    rows = []
    if functions["h"] is not None:
        rows.append({"type": "eq", "fun": host(functions["h"], params), "jac": host(functions["dh"], params)})
    if functions["g"] is not None:
        rows.append({"type": "ineq", "fun": host(functions["g"], params), "jac": host(functions["dg"], params)})
    return [{k: v for k, v in row.items() if v is not None} for row in rows]


def scipy_solve(functions, z0, params, program, method, options, callback):
    from scipy.optimize import minimize

    J, dJ = host(functions["J"], params), host(functions["dJ"], params)
    constraints = constraints_of(functions, params)
    kwargs = {"constraints": constraints} if constraints else {}
    scipy_method = {"slsqp": "SLSQP", "l-bfgs": "L-BFGS-B"}[method]

    res = minimize(J, np.asarray(z0, float), jac=dJ, method=scipy_method, bounds=bounds_of(program),
                   options=options, callback=callback, **kwargs)

    return res.x, float(res.fun), bool(res.success), int(res.get("nit", 0)), str(res.message)


def ipopt_solve(functions, z0, params, program, options):
    import cyipopt

    J, dJ = host(functions["J"], params), host(functions["dJ"], params)
    res = cyipopt.minimize_ipopt(J, np.asarray(z0, float), jac=dJ, bounds=bounds_of(program),
                                 constraints=constraints_of(functions, params), options=options)
    return res.x, float(res.fun), bool(res.success), int(res.get("nit", 0)), str(res.message)


def native_descent(program, z0, params, method, n_iterations, numbers):
    """``n_iterations`` steps of gradient descent or Adam, projected on the box; one ``lax.scan``, traceable."""
    import jax
    import jax.numpy as jnp

    alpha = numbers.get("learning_rate", 1e-2)
    b1, b2, eps = numbers.get("b1", 0.9), numbers.get("b2", 0.999), numbers.get("eps", 1e-8)
    lower = -jnp.inf if program.lower is None else jnp.asarray(program.lower)
    upper = jnp.inf if program.upper is None else jnp.asarray(program.upper)
    grad = jax.grad(program.J)

    def gd_step(z, k):
        # z ← Π(z − α ∇J)
        return jnp.clip(z - alpha * grad(z, params), lower, upper), None

    def adam_step(state, k):
        z, m, v = state
        d = grad(z, params)
        # m ← β₁ m + (1 − β₁) ∇J,  v ← β₂ v + (1 − β₂) ∇J²,  z ← Π(z − α m̂ / (√v̂ + ε))
        m = b1 * m + (1 - b1) * d
        v = b2 * v + (1 - b2) * d**2
        m_hat = m / (1 - b1 ** (k + 1))
        v_hat = v / (1 - b2 ** (k + 1))
        return (jnp.clip(z - alpha * m_hat / (jnp.sqrt(v_hat) + eps), lower, upper), m, v), None

    z0 = jnp.asarray(z0, dtype=float)
    ks = jnp.arange(n_iterations)
    if method == "gd":
        z, _ = jax.lax.scan(gd_step, z0, ks)
    else:
        (z, _, _), _ = jax.lax.scan(adam_step, (z0, jnp.zeros_like(z0), jnp.zeros_like(z0)), ks)

    return z, program.J(z, params)
