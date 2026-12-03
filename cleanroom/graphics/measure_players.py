"""Time the notebook player and the GIF of a 2-D animation: today's layered frames against a plain ``FuncAnimation``.

Today draws a clip's frames "in layers" (the background kept, the moving shapes drawn over it)
when it writes the notebook's HTML player or a GIF; the prototype hands its ``FuncAnimation``
to matplotlib's own writers. Same run, same frames; median of three, warm (one run discarded).

    python cleanroom/graphics/measure_players.py
"""

import statistics
import sys
import tempfile
import time
from pathlib import Path
from unittest import mock

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE / "prototype"))


def median_time(f, n=3):
    f()
    times = []
    for _ in range(n):
        t0 = time.perf_counter()
        f()
        times.append(time.perf_counter() - t0)
    return statistics.median(times)


def runs():
    from minilink import CartPole, InvertedPendulum, lqr

    plant = InvertedPendulum()
    loop = lqr(plant, Q=np.diag([1.0, 0.01]), R=np.diag([0.01])) @ plant
    plant.x0 = np.array([0.35, 0.2])
    yield "pendulum, 6 s", loop, loop.compute_trajectory(tf=6.0)

    cart = CartPole()
    loop = lqr(cart, Q=np.eye(4), R=np.eye(1)) @ cart
    cart.x0 = np.array([0.0, 0.3, 0.0, 0.0])
    yield "cart-pole, 10 s", loop, loop.compute_trajectory(tf=10.0)


def main():
    import matplotlib
    import matplotlib.pyplot as plt
    import verbs

    # Above matplotlib's 20 MB default the player drops frames: lifted so both sides are whole
    matplotlib.rcParams["animation.embed_limit"] = 200

    rows = []
    for name, sys_, traj in runs():
        today = sys_.animate(traj, show=False)
        mine = verbs.animate(sys_, traj, show=False)
        anim = mine.figure

        shown = {}

        def today_inline():
            with mock.patch("IPython.display.display", lambda h: shown.update(html=h.data)):
                today.clip.show("inline")

        t_today = median_time(today_inline)
        html_today = len(shown["html"])
        # A fresh animation each time: matplotlib caches the player it wrote
        t_mine = median_time(
            lambda: shown.update(html=verbs.animate(sys_, traj, show=False).figure.to_jshtml())
        )
        html_mine = len(shown["html"])

        with tempfile.TemporaryDirectory() as folder:
            gif_today = Path(folder, "today.gif")
            gif_mine = Path(folder, "mine.gif")
            g_today = median_time(lambda: today.save(gif_today), n=1)
            g_mine = median_time(lambda: anim.save(gif_mine, writer="pillow", dpi=100), n=1)
            size_today, size_mine = gif_today.stat().st_size, gif_mine.stat().st_size

        frames = len(list(anim.new_frame_seq()))
        rows.append((name, frames, t_today, t_mine, html_today, html_mine, g_today, g_mine,
                     size_today, size_mine))
        plt.close("all")

    print("| Run | Frames | Player today [s] | Player prototype [s] | Player today [MB] | "
          "Player prototype [MB] | GIF today [s] | GIF prototype [s] | GIF today [MB] | "
          "GIF prototype [MB] |")
    print("| --- " * 10 + "|")
    for r in rows:
        print(f"| {r[0]} | {r[1]} | {r[2]:.2f} | {r[3]:.2f} | {r[4] / 1e6:.1f} | {r[5] / 1e6:.1f} "
              f"| {r[6]:.2f} | {r[7]:.2f} | {r[8] / 1e6:.2f} | {r[9] / 1e6:.2f} |")


if __name__ == "__main__":
    main()
