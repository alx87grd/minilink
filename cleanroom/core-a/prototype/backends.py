"""The array module of a computation: NumPy, or JAX when an argument is a JAX array."""

import numpy as np

###############################################################################
# Public API
###############################################################################


def array_module(*arrays):
    """``jax.numpy`` when any argument is a JAX array or tracer, else ``numpy``."""
    if any(type(a).__module__.startswith("jax") for a in arrays):
        return require_jax_numpy()
    return np


def require_jax():
    """Refuse when JAX is not installed; JAX in double precision otherwise."""
    try:
        import jax
    except ImportError as error:
        raise ImportError("this needs JAX: pip install jax") from error
    jax.config.update("jax_enable_x64", True)
    return jax


def require_jax_numpy():
    require_jax()
    import jax.numpy as jnp

    return jnp
