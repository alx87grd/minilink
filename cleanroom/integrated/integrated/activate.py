"""Bind minilink's spine modules to the integrated prototype, so a script runs on it unchanged.

``install()`` puts a finder first on ``sys.meta_path``: an import of a module named in
``ALIASES`` returns the integrated module instead. Every other minilink module (the catalog
plants, the laws, the blocks, the math objects, graphics, the planners) is today's,
borrowed, and is built on the integrated base classes because the names it imports resolve
here. ``PATCHES`` replaces a few functions inside borrowed modules where a round-2 pick
changes what they do. BORROWED.md lists both, with the agent stage that is to replace them.

Use it before the first minilink import:

    import integrated.activate
    integrated.activate.install()
    import minilink  # the spine is the prototype's
"""

import importlib
import importlib.abc
import importlib.util
import sys

# Today's module -> the integrated module that replaces it
ALIASES = {
    "minilink.core.system": "integrated.core.system",
    "minilink.core.diagram": "integrated.core.diagram",
    "minilink.core.discrete.step_system": "integrated.core.system",
    "minilink.core.discrete.step_diagram": "integrated.core.diagram",
    "minilink.core.discrete.sampled_system": "integrated.core.discrete",
    "minilink.core.discrete.sampled_diagram": "integrated.core.discrete",
    "minilink.core.compile.compiler": "integrated.core.compiler",
    "minilink.dynamics.abstraction.state_space": "integrated.core.linear",
    "minilink.analysis.linearization": "integrated.core.linear",
    "minilink.analysis.discretization": "integrated.core.discrete",
    "minilink.simulation.simulator": "integrated.simulation.simulator",
    "minilink.simulation.realtime": "integrated.simulation.realtime",
    "minilink.planning.evaluator": "integrated.judge",
}

###############################################################################
# Public API
###############################################################################


def install():
    """The finder first on the import path, then the patches in the borrowed modules."""
    if any(isinstance(finder, AliasFinder) for finder in sys.meta_path):
        return
    loaded = [name for name in ALIASES if name in sys.modules]
    if loaded:
        raise RuntimeError(f"install() must run before minilink is imported; already loaded: {loaded}")
    sys.meta_path.insert(0, AliasFinder())
    for module, name, replacement in PATCHES:
        setattr(importlib.import_module(module), name, replacement())


class AliasFinder(importlib.abc.MetaPathFinder, importlib.abc.Loader):
    """An import of a name in ``ALIASES`` returns the integrated module."""

    def find_spec(self, fullname, path, target=None):
        if fullname in ALIASES:
            return importlib.util.spec_from_loader(fullname, self)
        return None

    def create_module(self, spec):
        return importlib.import_module(ALIASES[spec.name])

    def exec_module(self, module):
        pass


###############################################################################
# Internal machinery: the patches
###############################################################################


def plant_on_no_clock():
    """A continuous plant in a sampled loop is left as it is: the compile integrates it inside each tick."""

    def on_the_loop_clock(blocks, plant):
        return plant

    return on_the_loop_clock


# (borrowed module, function, the integrated replacement's factory)
PATCHES = [
    ("minilink.core.closed_loop", "on_the_loop_clock", plant_on_no_clock),
]
