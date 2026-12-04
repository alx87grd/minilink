"""The record every drawing verb returns, where it shows, and the axes a plot draws on."""

import os
from dataclasses import dataclass

import numpy as np


@dataclass
class Figure:
    """A drawn figure: a matplotlib figure, an animation, a Meshcat scene or a Graphviz graph."""

    figure: object
    axes: object = None
    renderer: str = "matplotlib"

    def show(self):
        """Display it where the code runs: nowhere headless, inline in IPython, else a window."""
        display(self)
        return self

    def save(self, file_name):
        """Write it to ``file_name``, in the format of the extension."""
        save(self, str(file_name))
        return self

    def __iter__(self):
        # fig, ax = plot(...)
        return iter((self.figure, self.axes))

    @property
    def animation(self):
        """The matplotlib animation of a clip."""
        return self.figure if self.renderer == "animation" else None


def axes_of(ax=None, *, rows=1, is_3d=False, figsize=None, sharex=True):
    """The figure and axes to draw on: the given axes' own, or a new figure's."""
    # Lazy import: pyplot loads with the first figure
    import matplotlib.pyplot as plt

    if ax is not None:
        return ax.figure, ax

    if is_3d:
        fig = plt.figure(figsize=figsize)
        return fig, fig.add_subplot(projection="3d")

    fig, axes = plt.subplots(rows, 1, sharex=sharex, figsize=figsize, squeeze=False)
    axes = axes[:, 0]

    return fig, axes[0] if rows == 1 else axes


def finish(fig, axes, *, title=None, show=True, grid=True):
    """Grid, title and layout, the record, shown when asked."""
    for ax in np.atleast_1d(axes):
        if grid and not hasattr(ax, "zaxis"):
            ax.grid(True)
    if title:
        fig.suptitle(title)
    fig.tight_layout()

    record = Figure(fig, axes)
    if show:
        record.show()

    return record


def display(record):
    """Headless: nothing. IPython: its display, the matplotlib figure then closed. A script: its window."""
    if os.environ.get("MINILINK_HEADLESS") == "1":
        return
    if in_ipython():
        # Lazy import: IPython is optional
        from IPython.display import HTML
        from IPython.display import display as ipython_display

        if record.renderer == "animation":
            ipython_display(HTML(record.figure.to_jshtml()))
        elif record.renderer == "meshcat":
            # The scene as a page of its own: plays where no server is reachable (Colab)
            ipython_display(record.figure.render_static())
        else:
            ipython_display(record.figure)
        close_matplotlib(record)
        return
    if record.renderer in ("matplotlib", "animation"):
        import matplotlib.pyplot as plt

        plt.show()
    elif record.renderer == "meshcat":
        record.figure.open()
    elif record.renderer == "graphviz":
        record.figure.view(cleanup=True)


def save(record, file_name):
    """One writer per kind of figure."""
    if record.renderer == "matplotlib":
        record.figure.savefig(file_name)
    elif record.renderer == "animation":
        record.figure.save(file_name)
    elif record.renderer == "meshcat":
        with open(file_name, "w") as f:
            f.write(record.figure.static_html())
    elif record.renderer == "graphviz":
        stem, fmt = os.path.splitext(file_name)
        record.figure.render(stem, format=fmt[1:], cleanup=True)


def in_ipython():
    try:
        from IPython import get_ipython
    except ImportError:
        return False
    shell = get_ipython()
    return shell is not None and type(shell).__name__ != "TerminalInteractiveShell"


def close_matplotlib(record):
    if record.renderer in ("matplotlib", "animation"):
        import matplotlib.pyplot as plt

        fig = getattr(record.figure, "_fig", record.figure)
        plt.close(fig)
