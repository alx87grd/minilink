"""The live view of two games, drawn: today's renderer against the integrated graphics.

The sweep runs every live session with ``renderer=None``. This script draws them: the
cart-pole game on pygame (SDL's dummy driver, no window) and the UdeS racecar game on
Meshcat (a recording window: the commands are counted, no server starts). Each game runs
its own script unchanged to ``tf = 2 s`` with no pilot (the nominal input); the side is
today's library, or the integrated prototype with ``--integrated``.

Recorded: frames drawn, the per-frame wall time of the drawing (median), and for Meshcat
the commands and packed kilobytes per frame. One run per side; run each side twice and
read the medians.

    MINILINK_HEADLESS=1 SDL_VIDEODRIVER=dummy MPLBACKEND=Agg PYTHONPATH=$PWD \
        python cleanroom/round3/integrate-sweep/measure_live_view.py [--integrated]
"""

import json
import runpy
import statistics
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
GAMES = {"game_cartpole": "pygame", "game_udes_racecar": "meshcat"}
SENT = []


class RecordingWindow:
    web_url = "http://recorded"

    def __init__(self, *args, **kwargs):
        self.zmq_url = "tcp://recorded"

    def send(self, command):
        SENT.append(command.lower())

    def connect_zmq(self):
        return None

    def open(self):
        return self

    def wait(self):
        return ""

    def get_scene(self):
        return ""


def main():
    integrated = "--integrated" in sys.argv
    if integrated:
        sys.path.insert(0, str(ROOT / "cleanroom" / "integrated"))
        import integrated.activate as activate

        activate.install()
    import meshcat.visualizer
    import umsgpack

    meshcat.visualizer.ViewerWindow = RecordingWindow
    from minilink.graphical.animation.renderers import meshcat_renderer

    meshcat_renderer.pipelined = lambda vis: vis
    from minilink.simulation import realtime

    frames = []  # (game, seconds, commands, bytes)
    current = [None]

    # The session keeps its renderer, loses its pilot, and stops at tf
    cls = realtime.RealtimeSimulator
    init = cls.__init__

    def headless(self, sys_, *args, **options):
        options.update(input=None, tf=2.0, plot=False)
        init(self, sys_, *args, **options)

    cls.__init__ = headless

    # Each frame's drawing timed: today's animator, or the integrated live scene
    if integrated:
        from integrated.simulation import realtime as owner

        owner_cls, verb = owner.LiveScene, "update_live_frame"
    else:
        from minilink.graphical.animation import animator as owner

        owner_cls, verb = owner.Animator, "update_live_frame"
    draw = getattr(owner_cls, verb)

    def timed(self, *args, **kwargs):
        n, t0 = len(SENT), time.perf_counter()
        out = draw(self, *args, **kwargs)
        sent = SENT[n:]
        frames.append((current[0], time.perf_counter() - t0, len(sent),
                       sum(len(umsgpack.packb(c)) for c in sent)))
        return out

    setattr(owner_cls, verb, timed)

    results = {}
    for game, renderer in GAMES.items():
        current[0] = game
        path = ROOT / "examples" / "game_mode" / f"{game}.py"
        runpy.run_path(str(path), run_name="__main__")
        mine = [f for f in frames if f[0] == game][1:]
        results[game] = {
            "renderer": renderer,
            "frames": len(mine) + 1,
            "median_ms": round(1000 * statistics.median(f[1] for f in mine), 2),
            "commands_per_frame": round(statistics.mean(f[2] for f in mine), 1),
            "kB_per_frame": round(statistics.mean(f[3] for f in mine) / 1e3, 2),
        }
    side = "integrated" if integrated else "today"
    print(side, json.dumps(results))


if __name__ == "__main__":
    main()
