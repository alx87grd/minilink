"""The scaled program: a compiled program in a solver's units, its variables and its objective of order one."""

import numpy as np
from scipy.optimize import approx_fprime
from scipy.sparse import coo_array, issparse

# The largest entry of the scaled gradient at the start: the solvers' absolute
# tolerances (a gradient of 1e-5, a decrease of 1e-6) then sit far below it
GRADIENT_SIZE = 100.0

# The start is a stationary point when the gradient there is under this fraction of the
# gradient one typical size away: what is left of it is no measure of the objective
STATIONARY_TOL = 1e-6

###############################################################################
# Public API
###############################################################################


class ScaledProgramEvaluator:
    """
    A compiled program as a solver sees it in the scaled variable ``w``: ``z = s w`` and ``J̃(w) = c J(s w)``.

    ``s`` holds the typical size of each decision variable and ``c`` is the factor of
    the objective. The derivatives follow by the chain rule: ``∇J̃ = c s ∇J``,
    ``∂h/∂w = (∂h/∂z) diag(s)``, ``∇²J̃ = c diag(s) ∇²J diag(s)``, and the constraints'
    Hessians as ``∇²J̃`` without ``c``. The constraint rows
    keep their units, so a solver's constraint tolerance is on ``h`` and ``g``
    themselves.

    It has the methods of the
    :class:`~minilink.optimization.evaluators.program_evaluator.MathematicalProgramEvaluator`
    it reads, :attr:`compiled`, which stays in the program's own units: nothing is
    compiled again, and the parameters bound there are the ones evaluated here.
    """

    def __init__(self, compiled, s, c):
        self.compiled = compiled
        self.s = s
        self.c = c

        # The sizes, the backend and the derivatives are the compiled program's
        self.program = compiled.program
        self.backend = compiled.backend
        self.n_z = compiled.n_z
        self.n_h = compiled.n_h
        self.n_g = compiled.n_g
        self.has_gradient = compiled.has_gradient
        self.has_hessian = compiled.has_hessian
        self.has_constraint_hessians = compiled.has_constraint_hessians
        self.has_jacobian_h = compiled.has_jacobian_h
        self.has_jacobian_g = compiled.has_jacobian_g
        self.has_residual = compiled.has_residual
        self.has_jacobian_residual = compiled.has_jacobian_residual

        # The forms a solver compiles on this scaling
        self.compiled_forms = {}

    @property
    def box(self):
        """The box of ``w``: ``lower / s ≤ w ≤ upper / s``."""
        lower, upper = self.compiled.box

        return lower / self.s, upper / self.s

    def scipy_bounds(self):
        """The box of ``w`` as SciPy ``minimize`` bounds, or ``None``."""
        if self.compiled.scipy_bounds() is None:
            return None
        lower, upper = self.box

        return list(zip(lower, upper))

    # The objective, J̃(w) = c J(s w)

    def objective(self, w) -> float:
        """``J̃ = c J(s w)``."""
        s = self.s
        c = self.c

        # J̃ = c J(s w)
        J = c * self.compiled.objective(s * w)

        return J

    def grad_J(self, w) -> np.ndarray:
        """``∇J̃ = c s ∇J(s w)``."""
        s = self.s
        c = self.c

        # ∇J̃ = c s ∇J(s w)
        grad = c * s * self.compiled.grad_J(s * w)

        return grad

    def hess_J(self, w) -> np.ndarray:
        """``∇²J̃ = c diag(s) ∇²J(s w) diag(s)``."""
        s = self.s
        c = self.c

        # ∇²J̃ = c diag(s) ∇²J(s w) diag(s)
        hess = scaled_matrix(c * s, self.compiled.hess_J(s * w), s)

        return hess

    # The constraints, their rows in the program's units

    def equality_residual(self, w) -> np.ndarray:
        """``h(s w)``."""
        return self.compiled.equality_residual(self.s * w)

    def inequality_margin(self, w) -> np.ndarray:
        """``g(s w)``."""
        return self.compiled.inequality_margin(self.s * w)

    def jac_h(self, w) -> np.ndarray:
        """``∂h/∂w = (∂h/∂z) diag(s)``."""
        s = self.s

        # ∂h/∂w = (∂h/∂z) diag(s)
        jac = scaled_matrix(np.ones(self.n_h), self.compiled.jac_h(s * w), s)

        return jac

    def jac_g(self, w) -> np.ndarray:
        """``∂g/∂w = (∂g/∂z) diag(s)``."""
        s = self.s

        # ∂g/∂w = (∂g/∂z) diag(s)
        jac = scaled_matrix(np.ones(self.n_g), self.compiled.jac_g(s * w), s)

        return jac

    def hess_h(self, w, lam) -> np.ndarray:
        """``Σᵢ λᵢ ∇²hᵢ`` in ``w``: ``diag(s) (Σᵢ λᵢ ∇²hᵢ(s w)) diag(s)``."""
        s = self.s

        # H̃ = diag(s) H diag(s)
        hess = scaled_matrix(s, self.compiled.hess_h(s * w, lam), s)

        return hess

    def hess_g(self, w, lam) -> np.ndarray:
        """``Σᵢ λᵢ ∇²gᵢ`` in ``w``: ``diag(s) (Σᵢ λᵢ ∇²gᵢ(s w)) diag(s)``."""
        s = self.s

        # H̃ = diag(s) H diag(s)
        hess = scaled_matrix(s, self.compiled.hess_g(s * w, lam), s)

        return hess

    # The residual of a least-squares program, J̃ = ½ ‖√c r‖²

    def residual(self, w) -> np.ndarray:
        """``r̃ = √c r(s w)``."""
        s = self.s
        c = self.c

        # r̃ = √c r(s w)
        r = np.sqrt(c) * self.compiled.residual(s * w)

        return r

    def jac_residual(self, w) -> np.ndarray:
        """``∂r̃/∂w = √c (∂r/∂z) diag(s)``."""
        s = self.s
        c = self.c

        # ∂r̃/∂w = √c (∂r/∂z) diag(s)
        R = np.sqrt(c) * self.compiled.jac_residual(s * w) * s

        return R

    # The oracle of a traced solve, on the backend's arrays

    def native_objective(self, w, params):
        """``J̃(w; params)`` on the backend's arrays, no conversion."""
        s = self.s
        c = self.c

        # J̃ = c J(s w; p)
        J = c * self.compiled.native_objective(s * w, params)

        return J

    def native_gradient(self, w, params):
        """``∇J̃(w; params)`` on the backend's arrays, no conversion."""
        s = self.s
        c = self.c

        # ∇J̃ = c s ∇J(s w; p)
        grad = c * s * self.compiled.native_gradient(s * w, params)

        return grad


def scaled_evaluator(compiled, z0, scale):
    """The view of ``compiled`` scaled at the start ``z0``: ``scale`` is ``"auto"`` (:func:`typical_sizes`) or the sizes of the decision variables."""
    s = power_of_two(sizes_of(scale, compiled.program, z0))
    c = objective_factor(compiled, s, z0)

    return ScaledProgramEvaluator(compiled, s, c)


def typical_sizes(program, z0, n_knots=1):
    """
    The typical size ``s_i > 0`` of each decision variable: half its box, else its size at the start, else 1.

    A variable with two finite bounds takes ``(upper − lower) / 2``. Another takes
    ``|z0_i|``; ``z`` is read as rows of ``n_knots`` samples of one quantity, and a row
    takes one size, its largest. A variable that starts at zero, with an open side,
    takes 1; one that starts close to zero takes that small size, so give the sizes
    when the solution is much larger.
    """
    n_z = program.n_z
    lower = np.full(n_z, -np.inf) if program.lower is None else program.lower
    upper = np.full(n_z, np.inf) if program.upper is None else program.upper

    # The largest |z0| of each row, on every sample of the row
    rows = np.abs(z0).reshape(-1, n_knots)
    start = np.repeat(rows.max(axis=1), n_knots)

    half = 0.5 * (upper - lower)
    s = np.where(np.isfinite(half) & (half > 0.0), half, start)
    s = np.where(s > 0.0, s, 1.0)

    return s


###############################################################################
# Internal machinery
###############################################################################


def scaled_matrix(left, A, right):
    """``diag(left) A diag(right)``, on the same places when ``A`` is a sparse array."""
    if issparse(A):
        rows, columns = A.coords
        values = left[rows] * A.data * right[columns]
        return coo_array((values, (rows, columns)), shape=A.shape)

    return left[:, None] * A * right


def sizes_of(scale, program, z0):
    """The typical sizes ``s`` of the decision variables: ``"auto"`` reads them from the program, an array gives them."""
    if isinstance(scale, str):
        if scale != "auto":
            raise ValueError(f'scale must be None, "auto" or an array, got {scale!r}')
        return typical_sizes(program, z0)

    s = np.asarray(scale, dtype=float).reshape(-1)
    if s.shape != (program.n_z,) or not np.all(np.isfinite(s) & (s > 0.0)):
        raise ValueError(
            "scale must hold finite positive sizes, one per decision variable, "
            f"got {scale!r}"
        )

    return s


def objective_factor(compiled, s, z0):
    """The factor ``c`` of the objective: ``‖c s ∇J(z0)‖∞ = 100``, 1 when the start is a stationary point or the gradient is not finite."""
    lower, upper = compiled.box

    # ‖s ∇J‖∞ at the start, and one typical size away inside the box
    size = scaled_gradient_size(compiled, s, z0)
    with np.errstate(all="ignore"):
        size_away = scaled_gradient_size(compiled, s, np.clip(z0 + s, lower, upper))

    stationary = size == 0.0 or size < STATIONARY_TOL * size_away
    if stationary or not np.isfinite(size):
        return 1.0

    c = float(power_of_two(GRADIENT_SIZE / size))

    return c


def scaled_gradient_size(compiled, s, z):
    """``‖s ∇J(z)‖∞``, the gradient from the residual when there is one, else supplied, else by differences in ``w``."""
    if compiled.has_jacobian_residual:
        grad = compiled.jac_residual(z).T @ compiled.residual(z)
    elif compiled.has_gradient:
        grad = compiled.grad_J(z)
    else:
        grad = approx_fprime(z / s, lambda w: compiled.objective(s * w)) / s

    size = np.max(np.abs(s * grad))

    return size


def power_of_two(value):
    """The power of two nearest ``value`` (in ratio): multiplying and dividing by it is exact."""
    exponent = np.round(np.log2(value))

    return 2.0**exponent
