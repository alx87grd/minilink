"""Sparse derivatives: the entries of a Jacobian that can differ from zero, from a few directional derivatives."""

import numpy as np
from scipy.sparse import coo_array, csr_array

from minilink.core.backends import require_jax, require_jax_numpy

###############################################################################
# Public API
###############################################################################


def compressed_jacobian(function, pattern):
    """
    The function ``(z, *args) -> (n_entries,)``: the entries of ``∂c/∂z`` at the places of ``pattern``, for ``c = function(z, *args)``.

    Two columns that share no row are read from one directional derivative: with
    ``s = e_1 + e_5``, the product ``(∂c/∂z) s`` holds column 1 on its own rows and column 5
    on the others. The columns of a trajectory's constraints fall into a few such groups,
    whatever its number of steps, so the cost of the Jacobian is that of a few
    evaluations of ``c``.
    """
    jax, jnp = require_jax(), require_jax_numpy()

    rows, columns = pattern.coords
    group = column_groups(pattern)
    n_groups = int(group.max(initial=-1)) + 1

    # S[l, j] = 1 for the columns j of the group l
    S = jnp.asarray(np.arange(n_groups)[:, None] == group, dtype=float)

    def entries(z, *args):
        _, directional = jax.linearize(lambda z: function(z, *args), z)

        # (∂c/∂z) s_l for each group l, then ∂c_i/∂z_j read in the group of j
        products = jax.vmap(directional)(S)
        values = products[group[columns], rows]

        return values

    return entries


def patterns_of(program, n_h, n_g):
    """
    The patterns of a program's derivatives, by name, from its ``sparsity``.

    Two unknowns appear together in ``Σᵢ λᵢ ∇²hᵢ`` only when one row of ``h`` reads both, so
    the pattern of that Hessian is ``Pᵀ P``, with ``P`` the pattern of ``∂h/∂z``.
    """
    n_z = program.n_z
    shapes = {"jac_h": (n_h, n_z), "jac_g": (n_g, n_z), "hess_J": (n_z, n_z)}

    P = {
        name: pattern_of(name, places, shapes[name])
        for name, places in program.sparsity.items()
    }
    for hessian, jacobian in (("hess_h", "jac_h"), ("hess_g", "jac_g")):
        if jacobian in P:
            P_c = csr_array(P[jacobian])
            P[hessian] = coo_array(P_c.T @ P_c)

    return P


###############################################################################
# Internal machinery
###############################################################################


def pattern_of(name, places, shape):
    """The places ``(rows, columns)`` as a sparse matrix of ones, each place once; refuse one outside ``shape``."""
    rows, columns = (np.asarray(index).reshape(-1) for index in places)
    if rows.size and (rows.max() >= shape[0] or columns.max() >= shape[1]):
        raise ValueError(f"sparsity[{name!r}] has places outside its shape {shape}")

    pattern = csr_array((np.ones(rows.size), (rows, columns)), shape=shape)
    pattern.data[:] = 1.0

    return coo_array(pattern)


def column_groups(pattern):
    """The group of each column, ``(n_columns,)``: two columns of one group share no row. Each column takes the first group open to it."""
    P = csr_array(pattern)
    neighbours = csr_array(P.T @ P)
    n_columns = P.shape[1]

    group = np.full(n_columns, -1)
    for j in range(n_columns):
        beside = neighbours.indices[neighbours.indptr[j] : neighbours.indptr[j + 1]]
        taken = set(group[beside].tolist())
        group[j] = next(l for l in range(len(taken) + 1) if l not in taken)

    return group
