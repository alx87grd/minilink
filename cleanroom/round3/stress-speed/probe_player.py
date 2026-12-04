"""Why the integrated notebook player and GIF are slower than today's: the frame's pixel count, or the drawing.

    MINILINK_HEADLESS=1 MPLBACKEND=Agg PYTHONPATH=$PWD taskset -c 2,3 python cleanroom/round3/stress-speed/probe_player.py

The 10 s cart-pole run of bench_hot.py's ``player`` and ``gif``, each in a fresh process, alternated,
twice: today; the integrated graphics as it is (its matplotlib view sets 150 dpi, "the player embeds
every frame as an image: its pixel count sets its size"); the integrated graphics at today's
100 dpi. For each: the player's time and HTML size, the GIF's time and size, and the time of the
frames alone (``FuncAnimation`` drawn into an Agg canvas, no encoding), median of 3 warm.
"""

import json
import statistics
import subprocess
import sys
import tempfile
import time
from pathlib import Path
from unittest import mock

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]


def median_s(fn, n=3):
    fn()
    times = []
    for _ in range(n):
        start = time.perf_counter()
        fn()
        times.append(time.perf_counter() - start)
    return statistics.median(times)


def run(which):
    sys.path.insert(0, str(ROOT))
    if which != "today":
        sys.path.insert(0, str(ROOT / "cleanroom" / "integrated"))
        import integrated.activate

        integrated.activate.install()
        if which == "integrated at 100 dpi":
            from integrated.graphics.renderers import mpl

            init = mpl.View.__init__

            def at_100(self, *args, **kwargs):
                init(self, *args, **kwargs)
                self.fig.set_dpi(100)

            mpl.View.__init__ = at_100
    import matplotlib
    import matplotlib.pyplot as plt

    matplotlib.rcParams["animation.embed_limit"] = 200
    sys.path.insert(0, str(HERE))
    import bench_hot

    loop = bench_hot.cartpole_lqr_loop()
    traj = loop.compute_trajectory(tf=10.0)
    folder = Path(tempfile.mkdtemp())
    out = {}

    def player():
        clip = loop.animate(traj, show=False)
        if which == "today":
            shown = {}
            with mock.patch("IPython.display.display", lambda h: shown.update(html=h.data)):
                clip.clip.show("inline")
            out["player_bytes"] = len(shown["html"])
        else:
            out["player_bytes"] = len(clip.figure.to_jshtml())
        plt.close("all")

    def gif():
        clip = loop.animate(traj, show=False)
        path = folder / "clip.gif"
        if which == "today":
            clip.save(path)
        else:
            clip.figure.save(path, writer="pillow", dpi=100)
        out["gif_bytes"] = path.stat().st_size
        plt.close("all")

    def frames():
        clip = loop.animate(traj, show=False)
        if which == "today":
            # Today's layered frames: the clip draws its frames once into images
            anim = getattr(clip, "animation", None) or getattr(clip.clip, "animation", None)
        else:
            anim = clip.figure
        if anim is None:
            out["frames_note"] = "no FuncAnimation exposed"
            return
        fig = anim._fig
        n = 0
        for frame in anim.new_frame_seq():
            anim._draw_next_frame(frame, blit=False)
            fig.canvas.draw()
            n += 1
        out["frames"] = n
        out["dpi"] = fig.dpi
        out["pixels"] = [int(v) for v in fig.get_size_inches() * fig.dpi]
        plt.close("all")

    out["player_s"] = median_s(player)
    out["gif_s"] = median_s(gif, n=1)
    out["frames_s"] = median_s(frames, n=1)
    return out


def main():
    if "--which" in sys.argv:
        print(json.dumps(run(sys.argv[sys.argv.index("--which") + 1])))
        return
    results = {}
    sides = ("today", "integrated", "integrated at 100 dpi")
    for rep in range(2):
        for which in sides if rep % 2 == 0 else reversed(sides):
            out = subprocess.run([sys.executable, __file__, "--which", which], capture_output=True, text=True)
            line = out.stdout.strip().splitlines()[-1] if out.stdout.strip() else out.stderr[-500:]
            results.setdefault(which, []).append(json.loads(line) if line.startswith("{") else line)
            print(which, line[:400], flush=True)
    (HERE / "probe_player.json").write_text(json.dumps(results, indent=1))


if __name__ == "__main__":
    main()
