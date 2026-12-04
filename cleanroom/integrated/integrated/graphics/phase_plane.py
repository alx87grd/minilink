"""The phase plane: a vector field on two state axes, runs drawn over it."""

import numpy as np

from .figures import axes_of, finish


def draw_phase_plane(X, Y, U, V, *, runs=(), labels=("", ""), streamplot=False, ax=None,
                     title=None, figsize=None, show=True):
    """The field ``(U, V)`` on the grid ``(X, Y)``, each run a path ``(x, y)`` over it."""
    fig, ax = axes_of(ax, figsize=figsize)

    if streamplot:
        ax.streamplot(X, Y, U, V, color="0.6", density=1.2)
    else:
        ax.quiver(X, Y, U, V, color="#1f77b4")
    for x, y in runs:
        # The run's path, its start and its end
        ax.plot(x, y, color="black", linewidth=2.0, label="trajectory")
        ax.plot(x[:1], y[:1], "o", color="green", label="start")
        ax.plot(x[-1:], y[-1:], "*", color="red", markersize=12, label="end")

    ax.set_xlabel(labels[0])
    ax.set_ylabel(labels[1])
    ax.set_xlim(X.min(), X.max())
    ax.set_ylim(Y.min(), Y.max())

    return finish(fig, ax, title=title, show=show)


def field_on_grid(f, x_bar, x_axis, y_axis, bounds, grid_shape):
    """``f(x)`` sampled on a grid of two state axes, the others at ``x_bar``."""
    xs = np.linspace(*bounds[0], grid_shape[0])
    ys = np.linspace(*bounds[1], grid_shape[1])
    X, Y = np.meshgrid(xs, ys)
    U = np.zeros_like(X)
    V = np.zeros_like(Y)
    for i in range(X.shape[0]):
        for j in range(X.shape[1]):
            x = np.array(x_bar, dtype=float)
            x[x_axis], x[y_axis] = X[i, j], Y[i, j]
            dx = np.asarray(f(x))
            U[i, j], V[i, j] = dx[x_axis], dx[y_axis]

    return X, Y, U, V
