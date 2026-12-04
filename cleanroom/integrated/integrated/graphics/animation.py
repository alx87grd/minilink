"""``animate``: a run played back; ``render``: one instant drawn; ``live_view``: the view a live run draws into."""

from importlib import import_module

import numpy as np

from .scene import camera_of, frames_of, instant_of, static_with_overlays

RENDERERS = {"matplotlib": "mpl", "meshcat": "meshcat", "pygame": "pygame"}


def renderer_module(renderer):
    """The renderer's module, picked by name from the three there are."""
    if renderer not in RENDERERS:
        raise ValueError(f"renderer={renderer!r}: pass one of {sorted(RENDERERS)}")
    return import_module(f".renderers.{RENDERERS[renderer]}", __package__)


def animate(sys, traj, *, renderer="matplotlib", overlays=(), speed=1.0, camera=None, show=True,
            title=None):
    """The run ``traj`` of ``sys`` played at ``speed`` simulated seconds per wall second."""
    module = renderer_module(renderer)
    if not hasattr(module, "play"):
        raise ValueError(f"renderer={renderer!r} draws live runs only; animate with 'matplotlib' "
                         "or 'meshcat'")

    overlays = list(overlays or ())
    static = static_with_overlays(sys, overlays)
    frames, interval = frames_of(sys, traj, overlays=overlays, speed=speed)
    view = module.View(static, camera_of(sys, static, frames, camera), title=title or sys.name)

    if renderer == "matplotlib":
        return module.play(view, frames, interval=interval, show=show)
    return module.play(view, frames, show=show)


def render(sys, x, u, t, *, renderer="matplotlib", overlays=(), camera=None, show=True):
    """The system drawn at ``(x, u, t)``: an animation of one instant."""
    # Lazy import: the trajectory is a core object, read only here
    from minilink.core.trajectory import Trajectory

    x = np.asarray(x, float).reshape(-1, 1)
    u = np.asarray(u, float).reshape(-1, 1)
    run = Trajectory(t=np.array([float(t)]), x=x, u=u)

    return animate(sys, run, renderer=renderer, overlays=overlays, camera=camera, show=show)


def live_view(sys, x, u, t, *, renderer="pygame", title=None):
    """The view a live run draws into, framed on the first instant."""
    module = renderer_module(renderer)
    static = static_with_overlays(sys)
    first = [instant_of(sys, x, u, t)]

    return module.View(static, camera_of(sys, static, first), title=title)
