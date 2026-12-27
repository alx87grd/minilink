"""The least-squares backend: a program's residual driven down by Gauss–Newton steps in a trust region."""

import numpy as np
from scipy.optimize import least_squares

from minilink.optimization.evaluators.program_evaluator import (
    MathematicalProgramEvaluator,
)
from minilink.optimization.mathematical_program import OptimizationResult
from minilink.optimization.optimizers.optimizer_backend import (
    BackendIterateCallback,
    OptimizerBackend,
)

###############################################################################
# Public API
###############################################################################


class LeastSquaresOptimizer(OptimizerBackend):
    """
    Optimizer adapter for :func:`scipy.optimize.least_squares`.

    ``min ½ ‖r(z)‖²`` inside the box: each step solves the linearized problem
    ``min ½ ‖r + R δ‖²``, ``R = ∂r/∂z``, in a trust region. The step is scaled by the
    columns of ``R``, so decisions of very different sizes need no scaling by hand.
    Without a Jacobian (a NumPy program that gives none), ``R`` is taken by finite
    differences. Per-iterate callbacks are not supported.
    """

    def __init__(self, options=None):
        # The solver's options, copied
        self.options = {} if options is None else dict(options)

    def solve(
        self,
        program_evaluator: MathematicalProgramEvaluator,
        z0: np.ndarray,
        *,
        callback: BackendIterateCallback | None = None,
    ) -> OptimizationResult:
        """Solve ``program_evaluator`` from ``z0`` and return a backend-neutral result."""
        require_no_callback(callback)
        program = program_evaluator.program
        n_z = program_evaluator.n_z

        # The box, an open side at ∓∞, and the start inside it
        lower = np.full(n_z, -np.inf) if program.lower is None else program.lower
        upper = np.full(n_z, np.inf) if program.upper is None else program.upper
        z_start = np.clip(np.asarray(z0, dtype=float).reshape(n_z), lower, upper)

        # The solve; SciPy's options over the scaling by the Jacobian's columns
        raw_result = least_squares(
            program_evaluator.residual,
            z_start,
            jac=(
                program_evaluator.jac_residual
                if program_evaluator.has_jacobian_residual
                else "2-point"
            ),
            bounds=(lower, upper),
            **{"x_scale": "jac", **self.options},
        )

        # The counters and the status the solver reports
        stats = {name: raw_result[name] for name in ("nfev", "njev", "status")}

        return OptimizationResult(
            z=np.asarray(raw_result.x, dtype=float),
            success=bool(raw_result.success),
            J=float(raw_result.cost),
            message=str(raw_result.message),
            stats=stats,
            raw_result=raw_result,
        )


###############################################################################
# Internal machinery
###############################################################################


def require_no_callback(callback):
    """Refuse a per-iterate callback: the least-squares solver runs none."""
    if callback is not None:
        raise NotImplementedError(
            "the 'least-squares' method does not support solve(callback=...): use "
            "another method (e.g. 'l-bfgs') or omit callback."
        )
