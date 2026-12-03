"""Matplotlib: a flat view, played offline as a ``FuncAnimation`` or drawn live."""

import numpy as np

from ..figures import Figure, axes_of, display
from .flat import projected


class View:
    def __init__(self, static, camera, *, ax=None, figsize=None, title=None):
        # Lazy import: the drawing library loads with the first view
        import matplotlib.pyplot as plt

        self.plt = plt
        self.fig, self.ax = axes_of(ax, figsize=figsize or (6.0, 4.5))
        if ax is None:
            # The player embeds every frame as an image: its pixel count sets its size
            self.fig.set_dpi(150)
        self.camera = camera
        self.static = [(shape, frame, artist_of(self.ax, shape)) for shape, frame in static]
        self.dynamic = []
        self.time = self.ax.text(0.02, 0.96, "", transform=self.ax.transAxes)
        self.ax.set_aspect("equal")
        self.ax.grid(True)
        if title:
            self.ax.set_title(title)
        self.frame_on(camera.target)

    def draw(self, inst):
        """One instant: the static shapes moved, the per-instant ones redrawn."""
        axes = self.camera.plot_axes
        for shape, frame, artist in self.static:
            set_points(artist, projected(shape, inst.poses[frame], axes))
        for artist in self.dynamic:
            artist.remove()
        self.dynamic = []
        for shape, pose in inst.dynamic:
            artist = artist_of(self.ax, shape)
            set_points(artist, projected(shape, pose, axes))
            self.dynamic.append(artist)
        if self.camera.follow is not None:
            self.frame_on(inst.poses[self.camera.follow][:3, 3])
        self.time.set_text(f"t = {inst.t:.2f} s")

        return [a for *_, a in self.static] + self.dynamic + [self.time]

    def frame_on(self, centre):
        i, j = self.camera.plot_axes
        s = self.camera.scale
        self.ax.set_xlim(centre[i] - s, centre[i] + s)
        self.ax.set_ylim(centre[j] - s, centre[j] + s)

    def live(self, inst):
        self.draw(inst)
        self.plt.pause(1e-3)
        return {"quit": not self.plt.fignum_exists(self.fig.number)}

    def close(self):
        return Figure(self.fig, self.ax)


def play(view, frames, *, interval, show=True):
    """The instants played as a clip: one ``draw`` per animation frame."""
    from matplotlib.animation import FuncAnimation

    anim = FuncAnimation(view.fig, lambda k: view.draw(frames[k]), frames=len(frames),
                         interval=interval, blit=False)
    record = Figure(anim, view.ax, renderer="animation")
    if show:
        display(record)

    return record


def artist_of(ax, shape):
    """The artist a shape is drawn as: a line, a filled polygon, a marker."""
    from matplotlib.patches import Polygon

    if shape.kind == "line":
        (artist,) = ax.plot([], [], color=shape.color, alpha=shape.alpha,
                            linewidth=getattr(shape, "width", 1.0),
                            linestyle=getattr(shape, "style", "-"))
    elif shape.kind == "point":
        (artist,) = ax.plot([], [], "o", color=shape.color, markersize=shape.size)
    else:
        artist = Polygon(np.zeros((3, 2)), closed=True, facecolor=shape.color, alpha=shape.alpha,
                         edgecolor="black", linewidth=0.5)
        ax.add_patch(artist)
    return artist


def set_points(artist, p):
    if hasattr(artist, "set_xy"):
        artist.set_xy(p if len(p) >= 3 else np.zeros((3, 2)))
    else:
        artist.set_data(p[:, 0], p[:, 1])
