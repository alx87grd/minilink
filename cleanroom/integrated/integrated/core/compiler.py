"""The compile's entry points under the names borrowed modules call (BORROWED.md): one compile behind them."""

from integrated.core.compile import compile_system

###############################################################################
# Public API
###############################################################################


def compile(sys, *, backend="numpy", verbose=False, flatten=False):  # noqa: A001 - the name callers import
    """``sys`` compiled on ``backend``."""
    return compile_system(sys, backend=backend)


def compile_diagram(diagram, *, backend="numpy", verbose=False, flatten=False):
    return compile_system(diagram, backend=backend)


def compile_auto(sys, **options):
    """JAX when the system traces, else NumPy: ``(backend, compiled)``."""
    try:
        compiled = compile_system(sys, backend="jax")
        compiled.f(compiled.x0, compiled.u_nominal, 0.0) if compiled.n else compiled.h(compiled.x0)
        return "jax", compiled
    except Exception:  # noqa: BLE001 - a system that does not trace runs on NumPy
        return "numpy", compile_system(sys, backend="numpy")


def build_on_auto(build, backend="auto"):
    if backend != "auto":
        return backend, build(backend)
    try:
        return "jax", build("jax")
    except Exception:  # noqa: BLE001 - a system that does not trace runs on NumPy
        return "numpy", build("numpy")
