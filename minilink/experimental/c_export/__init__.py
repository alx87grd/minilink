"""JAX-to-C export of a system: its jaxpr transpiled to C, compiled and loaded back (prototype).

``pid.py`` and ``proportional.py`` beside it are its demos.

Experimental tier: out of the wheel, off the docs site, nightly smoke at most, no stability
promise (DESIGN §2, "Two lanes").
"""

from minilink.experimental.c_export.transpiler import (
    compile_c_shared,
    export_system_to_c,
    load_exported_c,
    transpile_jaxpr_to_c,
)

__all__ = [
    "compile_c_shared",
    "export_system_to_c",
    "load_exported_c",
    "transpile_jaxpr_to_c",
]
