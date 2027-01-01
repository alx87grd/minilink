"""The program compiler: a mathematical program bound to its NumPy or JAX evaluation."""

import numpy as np

from minilink.core.backends import (
    BACKEND_JAX,
    BACKEND_NUMPY,
    normalize_backend,
)
from minilink.optimization.evaluators.program_evaluator import (
    MathematicalProgramEvaluator,
)
from minilink.optimization.mathematical_program import MathematicalProgram

###############################################################################
# Public API
###############################################################################


def compile_program_evaluator(
    program: MathematicalProgram,
    backend: str = BACKEND_NUMPY,
    *,
    sample_z: np.ndarray | None = None,
    use_hessian: bool = False,
    sparse: bool = False,
    verbose: bool = False,
):
    """
    Compile ``program`` on a backend: its :class:`MathematicalProgramEvaluator`.

    Parameters
    ----------
    program : MathematicalProgram
        Pure NLP description to evaluate.
    backend : {"numpy", "jax"}, optional
        Program-evaluator backend. ``"numpy"`` is always available; ``"jax"``
        requires the optional JAX dependency.
    sample_z : array_like, optional
        Representative decision vector used for shape validation and JAX
        warm-start. If omitted, evaluators use ``zeros(n_z)``.
    use_hessian : bool, optional
        On JAX, generate the exact second derivatives: of the objective when no
        ``hess_J`` was supplied, and of the constraints.
    sparse : bool, optional
        Give the constraint Jacobians and the Hessians of a program that declares its
        ``sparsity`` as SciPy sparse arrays.
    verbose : bool, optional
        If True, print backend compilation diagnostics where supported.
    """
    key = normalize_backend(backend)
    require_program_backend(key, backend)

    return MathematicalProgramEvaluator(
        program,
        key,
        sample_z=sample_z,
        use_hessian=use_hessian,
        sparse=sparse,
        verbose=verbose,
    )


###############################################################################
# Internal machinery
###############################################################################


def require_program_backend(key, backend):
    """Refuse a backend that has no program evaluator."""
    if key not in (BACKEND_NUMPY, BACKEND_JAX):
        raise ValueError(f"Unknown mathematical-program backend {backend!r}.")
