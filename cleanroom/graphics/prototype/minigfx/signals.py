"""Time plots: one axes per component, on one time axis."""

import numpy as np

from .figures import axes_of, finish


def draw_signals(t, rows, labels, *, ax=None, title=None, figsize=None, show=True):
    """The components ``rows`` (k×N) against ``t``, each on its axes, labelled.

    ``rows`` may also be a list of (k×N) arrays, one per run, drawn over each other
    on the same axes (a comparison of runs).
    """
    runs = rows if isinstance(rows, list) else [rows]
    k = runs[0].shape[0]
    if figsize is None:
        figsize = (8.0, max(2.0, 1.6 * k))

    fig, axes = axes_of(ax, rows=k, figsize=figsize)
    axes = np.atleast_1d(axes)

    for i, label in enumerate(labels):
        for run in runs:
            axes[i].plot(t, run[i])
        axes[i].set_ylabel(label)
    axes[-1].set_xlabel("Time [s]")

    return finish(fig, axes if k > 1 else axes[0], title=title, show=show)


def label_of(name, unit):
    """A component's label with its unit in brackets."""
    return f"{name} [{unit}]" if unit else name
