"""The 3-D matplotlib animation: what it draws today, and what round 1's prototype draws instead.

Round 1 (graphics decision 6) drops the matplotlib 3-D scene animation: "nothing anywhere
uses it", every ``is_3d=True`` animation in the examples, teaching and workbench passes
``renderer="meshcat"``. Round 2 finds two users the search did not cover:

- the catalog's own page: ``dynamics/catalog/pendulum/cartpole.py``'s ``__main__`` animates the
  ``RotatingCartPole`` with ``animate(is_3d=True)`` on matplotlib;
- pyro, the predecessor: every 3-D animation there is matplotlib's (``animate_simulation(is_3d=
  True)``): the rotating cart-pole, the three-link arm demos and the GRO640 robot scripts, whose
  ports are open rows of ``docs/plans/pyro-port-remaining.md``.

The script animates the rotating cart-pole and the three-link arm with ``is_3d=True`` on
matplotlib, today and on the prototype, and saves the last frame of each to
``out_3d/<plant>_<side>.png``: what each axes is (3-D or flat), and how many frames.
Run from the worktree root with PYTHONPATH=$PWD.
"""

import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
sys.path.insert(0, str(ROOT / "cleanroom/graphics/prototype"))
OUT = HERE / "out_3d"


def plants():
    from minilink.dynamics.catalog.manipulators.arms import ThreeLinkManipulator
    from minilink.dynamics.catalog.pendulum.cartpole import RotatingCartPole

    cartpole = RotatingCartPole()
    cartpole.x0 = np.array([1.0, 0.25, 0.0, 0.0])
    arm = ThreeLinkManipulator()
    arm.x0 = np.r_[0.5, 1.0, -1.0, np.zeros(arm.n - 3)]
    return {"rotating_cartpole": cartpole, "three_link_arm": arm}


def last_frame(record, path):
    """Draw the clip's last frame and save it (today: figure and animation; prototype: the
    animation in ``figure``, its axes in ``axes``)."""
    figure, animation = record.figure, getattr(record, "animation", None)
    if animation is None and hasattr(figure, "new_frame_seq"):
        figure, animation = record.axes.figure, figure
    if animation is not None:
        frames = list(animation.new_frame_seq())
        animation._func(frames[-1])  # the frame function of a FuncAnimation
        n = len(frames)
    else:
        n = None
    figure.savefig(path, dpi=60)
    return n


def main():
    import verbs

    OUT.mkdir(exist_ok=True)
    for name, plant in plants().items():
        traj = plant.compute_trajectory(tf=3.0)
        today = plant.animate(traj, is_3d=True, show=False)
        n_today = last_frame(today, OUT / f"{name}_today.png")
        axes_today = today.figure.axes[0].name
        try:
            proto = verbs.animate(plant, traj, is_3d=True, show=False)
            axes_proto = proto.axes.name
            n_proto = last_frame(proto, OUT / f"{name}_prototype.png")
        except Exception as error:
            axes_proto, n_proto = f"{type(error).__name__}: {error}", None
        print(f"{name}: today {axes_today!r} axes, {n_today} frames; prototype {axes_proto!r} axes, "
              f"{n_proto} frames")


if __name__ == "__main__":
    main()
