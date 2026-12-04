"""Time plots: one axes per component, on one time axis."""

import numpy as np

from .figures import axes_of, finish, in_ipython

# A stack's width and row height [in]; a window is held to the screen, a notebook's cell scrolls
WIDTH, ROW, WINDOW_HEIGHT = 6.0, 1.35, 8.0


def draw_signals(t, rows, *, ax=None, title=None, figsize=None, show=True):
    """Each row ``(values, label, style)`` against ``t`` on its own axes, the time axis shared.

    ``ax`` draws on given axes: one per row, or one for all.
    """
    k = len(rows)
    if ax is None:
        fig, axes = axes_of(rows=k, figsize=figsize or stack_size(k))
    else:
        fig = np.atleast_1d(ax)[0].figure
        axes = ax
    axes = np.atleast_1d(axes)
    if len(axes) == 1 and k > 1:
        axes = np.repeat(axes, k)

    for a, (values, label, style) in zip(axes, rows):
        a.plot(t, values, color=style.color, alpha=style.alpha, linewidth=style.linewidth, label=label)
        if not a.get_ylabel():
            a.set_ylabel(label)
    axes[-1].set_xlabel("Time [s]")

    return finish(fig, axes if k > 1 else axes[0], title=title, show=show and ax is None)


def stack_size(k):
    """The size of a stack of ``k`` axes: a row each, at most a window's height outside a notebook."""
    height = max(2.0, ROW * k)
    return (WIDTH, height if in_ipython() else min(height, WINDOW_HEIGHT))


def label_of(name, unit):
    """A component's label with its unit in brackets."""
    return f"{name} [{unit}]" if unit else name
