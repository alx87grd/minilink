"""The decision vector of a tuning program: the named leaves of a parameter tree, read from ``z``."""

import numpy as np

from minilink.core.backends import array_module
from minilink.core.params import lookup, number_of, split_path, with_leaf

###############################################################################
# Public API
###############################################################################


def paths_of(wrt):
    """``wrt`` as a tuple of paths (one path given as a string)."""
    return (wrt,) if isinstance(wrt, str) else tuple(wrt)


def require_no_seed(wrt):
    """Refuse a seed among the tuned leaves: an integer leaf, never a decision."""
    seeds = [path for path in wrt if split_path(path)[-1] == "seed"]
    if seeds:
        raise ValueError(
            f"cannot put {seeds} in wrt: a seed is an integer leaf, a parameter of the "
            "program, never a decision; fix it, or average over seeds with n_trials"
        )


def packed(params, wrt):
    """The leaves of ``params`` named by ``wrt``, flattened into one vector ``z``."""
    xp = array_module(*(lookup(params, path) for path in wrt))

    leaves = [xp.reshape(lookup(params, path), (-1,)) for path in wrt]

    return xp.concatenate(leaves)


def unpacked(z, wrt, params):
    """``params`` with the leaves named by ``wrt`` read from ``z``."""
    tree = params

    # Each leaf takes the next size(leaf) entries of z, in the leaf's shape
    start = 0
    for path in wrt:
        shape = np.shape(lookup(tree, path))
        size = int(np.prod(shape))
        tree = with_leaf(tree, path, z[start : start + size].reshape(shape))
        start += size

    return tree


def box_of(bounds, wrt, base):
    """The program's box on ``z`` from ``{path: (lower, upper)}``; ``None`` sides open."""
    if not bounds:
        return None, None

    require_bounds_in_wrt(bounds, wrt, base)

    lower, upper = [], []
    for path in wrt:
        size = int(np.size(lookup(base, path)))
        lo, hi = bounds.get(path, (None, None))
        lower.append(
            np.full(size, -np.inf) if lo is None else np.broadcast_to(lo, size)
        )
        upper.append(np.full(size, np.inf) if hi is None else np.broadcast_to(hi, size))

    return np.concatenate(lower).astype(float), np.concatenate(upper).astype(float)


def require_bounds_in_wrt(bounds, wrt, base):
    """Refuse a bound on a path ``wrt`` does not name, naming the ``wrt`` path of the same number when it reaches one."""
    unknown = sorted(set(bounds) - set(wrt))
    if not unknown:
        return
    tuned = {number_of(base, path): path for path in wrt}
    for path in unknown:
        same = tuned.get(number_of(base, path))
        if same is not None:
            raise ValueError(
                f"bounds name {path!r}, the number wrt names {same!r}: bound it as "
                f"{same!r}"
            )

    raise ValueError(f"bounds name {unknown}, which are not in wrt={list(wrt)}")
