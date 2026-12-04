"""A scalar on a 2-D grid: a heatmap or a surface, its level sets, its sweeps animated."""

import numpy as np

from .figures import Figure, axes_of, display, finish


def draw_heatmap(x_levels, y_levels, Z, *, vmin=None, vmax=None, cmap="viridis", labels=("", ""),
                 colorbar="", runs=(), is_3d=False, ax=None, title=None, figsize=None, show=True):
    """``Z[i, j]`` at ``(x_levels[i], y_levels[j])``; a surface when ``is_3d``; runs ``(x, y)`` over it."""
    fig, ax = axes_of(ax, is_3d=is_3d, figsize=figsize)
    Zc = np.clip(Z, vmin, vmax) if (vmin is not None or vmax is not None) else Z

    if is_3d:
        X, Y = np.meshgrid(x_levels, y_levels, indexing="ij")
        surface = ax.plot_surface(X, Y, Zc, cmap=cmap, vmin=vmin, vmax=vmax)
        fig.colorbar(surface, ax=ax, shrink=0.6)
        ax.set_zlabel(colorbar)
    else:
        mesh = ax.pcolormesh(x_levels, y_levels, Zc.T, cmap=cmap, vmin=vmin, vmax=vmax,
                             shading="auto")
        fig.colorbar(mesh, ax=ax, label=colorbar)
        for x, y in runs:
            # The run's path, its start and its end
            ax.plot(x, y, color="black", linewidth=2.0, label="trajectory")
            ax.plot(x[:1], y[:1], "o", color="green", label="start")
            ax.plot(x[-1:], y[-1:], "*", color="red", markersize=12, label="end")

    ax.set_xlabel(labels[0])
    ax.set_ylabel(labels[1])

    return finish(fig, ax, title=title, show=show, grid=False)


def draw_level_set(ax, X, Y, Z, level, *, color="black", label=None):
    """The curve ``Z = level`` on axes already drawn."""
    contour = ax.contour(X, Y, Z, levels=[level], colors=color)
    if label:
        ax.plot([], [], color=color, label=label)
    return contour


def animate_grid(x_levels, y_levels, Zs, *, vmin=None, vmax=None, cmap="viridis", labels=("", ""),
                 colorbar="", titles=None, interval=60, ax=None, figsize=None, show=True):
    """The sequence of grids ``Zs`` played as an animation, one colour scale for all."""
    # Lazy import: the animation module loads with the first animation
    from matplotlib.animation import FuncAnimation

    fig, ax = axes_of(ax, figsize=figsize)
    if vmax is None:
        vmax = float(np.nanmax(Zs[-1]))
    mesh = ax.pcolormesh(x_levels, y_levels, np.clip(Zs[0], vmin, vmax).T, cmap=cmap, vmin=vmin,
                         vmax=vmax, shading="auto")
    fig.colorbar(mesh, ax=ax, label=colorbar)
    ax.set_xlabel(labels[0])
    ax.set_ylabel(labels[1])

    def frame(k):
        mesh.set_array(np.clip(Zs[k], vmin, vmax).T.ravel())
        if titles:
            ax.set_title(titles[k])
        return (mesh,)

    anim = FuncAnimation(fig, frame, frames=len(Zs), interval=interval, blit=False)
    record = Figure(anim, ax, renderer="animation")
    if show:
        display(record)

    return record
