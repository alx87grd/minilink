"""The live games' physics per frame against the frame's budget, each side, JAX present or absent.

    MINILINK_HEADLESS=1 SDL_VIDEODRIVER=dummy PYTHONPATH=$PWD \
        python cleanroom/round3/stress-speed/probe_live_frame.py <game script> [--integrated]
    (JAX absent: PYTHONPATH=$PWD/cleanroom/round3/stress-invariants/blocked_finder:$PWD)

The game script runs unchanged until it opens its live session; the session's system is kept
and the session not run. Then each side's own frame step is timed on that system, the drawing
left out (stage C3 timed it):

- today: a short headless session (``renderer=None``, ``tf = 0.5 s``) calibrates the inner step
  as every game does, then ``evaluator.step(x, u, t, dt=frame_dt, substeps=n)`` at that step;
- integrated: the session's own pieces, ``build_evaluator`` and ``automatic_step_of``:
  ``S = ⌈frame_dt / Δt⌉`` RK4 steps of ``h`` through ``ev.rollout``.

Prints the backend, the inner step and steps per frame, and the physics' wall time per frame
(median of 20 frames after one discarded) against the frame budget ``frame_dt``.
"""

import json
import runpy
import statistics
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
sys.path.insert(0, str(ROOT))
INTEGRATED = "--integrated" in sys.argv
if INTEGRATED:
    sys.path.insert(0, str(ROOT / "cleanroom" / "integrated"))
    import integrated.activate

    integrated.activate.install()

import numpy as np  # noqa: E402

try:
    import jax

    jax.config.update("jax_enable_x64", True)
except ImportError:
    jax = None


class Captured(Exception):
    pass


def capture(script):
    """The system and options of the script's live session, the session not run."""
    from minilink.simulation import realtime

    seen = {}

    def init(self, sys_, *args, **options):
        seen.update(sys=sys_, options=options)
        raise Captured

    realtime.RealtimeSimulator.__init__ = init
    try:
        runpy.run_path(str(script), run_name="__main__")
    except Captured:
        pass
    return seen["sys"], seen["options"]


def block(value):
    if jax is not None:
        jax.block_until_ready(value)
    return value


def frames_today(sys_, frame_dt):
    from minilink.core.compile.evaluators.stepping import substeps_of
    from minilink.simulation.realtime import simulator

    importlib_reload_init(simulator)
    sim = simulator.RealtimeSimulator(sys_, renderer=None, input=None, tf=0.5, frame_dt=frame_dt)
    sim.run()
    ev, dt = sim.evaluator, sim.sim_dt
    n = substeps_of(frame_dt, dt)
    x, u = np.asarray(sys_.x0, float), np.asarray(ev.u_nominal if hasattr(ev, "u_nominal") else sys_.u_nominal,
                                                     float)

    def frame():
        return block(ev.step(x, u, 0.0, dt=frame_dt, substeps=n))

    return getattr(ev, "backend", "?"), dt, n, frame


def frames_integrated(sys_, frame_dt):
    from integrated.core.system import automatic_step_of
    from integrated.simulation.realtime import build_evaluator

    ev = build_evaluator(sys_, None)
    dt = automatic_step_of(sys_.solver_info)
    S = max(1, int(np.ceil(frame_dt / dt - 1e-9)))
    h = frame_dt / S
    x, u = np.asarray(sys_.x0, float), np.asarray(ev.u_nominal, float)
    u_seq = np.repeat(u[None, :], S, axis=0)

    def frame():
        return block(ev.rollout(x, u_seq, n_steps=S, dt=h, t0=0.0)[0][-1])

    return ev.backend, h, S, frame


def importlib_reload_init(module):
    """Today's session class with its own __init__ back (capture replaced it)."""
    import importlib

    importlib.reload(module)


def main():
    script = Path(sys.argv[1]).resolve()
    sys.path.insert(0, str(script.parent))
    sys_, options = capture(script)
    frame_dt = float(options.get("frame_dt", 1 / 30))
    backend, inner, n, frame = (frames_integrated if INTEGRATED else frames_today)(sys_, frame_dt)
    start = time.perf_counter()
    frame()
    first = time.perf_counter() - start
    times = []
    for _ in range(20):
        start = time.perf_counter()
        frame()
        times.append(time.perf_counter() - start)
    record = {"script": script.name, "side": "integrated" if INTEGRATED else "today", "jax": jax is not None,
              "backend": backend, "inner_dt": inner, "steps_per_frame": n, "frame_dt": frame_dt,
              "first_frame_s": first, "frame_ms": statistics.median(times) * 1e3,
              "budget_used": statistics.median(times) / frame_dt}
    print(json.dumps(record))


if __name__ == "__main__":
    main()
