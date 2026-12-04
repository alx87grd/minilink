"""JAX absent, as on a machine without it: no finder finds ``jax``, so ``import jax`` raises
ModuleNotFoundError, ``importlib.util.find_spec("jax")`` is ``None``, and ``"jax"`` stays out of
``sys.modules``.

``blocked/sitecustomize.py`` sets ``sys.modules["jax"] = None`` (the brief's form). SciPy's array
API helpers read a ``None`` entry as an imported JAX and fail on it, so that form also breaks
code paths a machine without JAX runs; here the path finder simply does not see JAX.
"""

import sys

BLOCKED = ("jax", "jaxlib")


def hidden(fullname):
    return fullname.split(".")[0] in BLOCKED


def blind(finder):
    """A path finder that does not see the blocked packages."""
    find_spec = finder.find_spec

    def find_spec_without(fullname, path=None, target=None):
        if hidden(fullname):
            return None
        return find_spec(fullname, path, target)

    finder.find_spec = find_spec_without
    return finder


for index, finder in enumerate(sys.meta_path):
    if getattr(finder, "__name__", "") == "PathFinder" or type(finder).__name__ == "PathFinder":
        try:
            blind(finder)
        except (AttributeError, TypeError):
            class Blind:
                @staticmethod
                def find_spec(fullname, path=None, target=None, _finder=finder):
                    return None if hidden(fullname) else _finder.find_spec(fullname, path, target)

            sys.meta_path[index] = Blind()
