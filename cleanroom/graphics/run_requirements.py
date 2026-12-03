"""Run the graphics prototype on the hard scripts beside today's minilink, and compare the figures.

Each script runs once, headless, with today's minilink. Every drawing verb it calls is wrapped:
the wrapper calls today's verb (whose record the script keeps), then the prototype's verb on the
same arguments (``show=False``), and fingerprints both figures as data. The simulated run is
shared: graphics is downstream of it, so both sides draw the same trajectory.

    python cleanroom/graphics/run_requirements.py                 # the four scripts, in turn
    python cleanroom/graphics/run_requirements.py pendulum_classical_control

What is compared, and the tolerance:

- **a plot**: every data line of three points or more, as (points, sum x, sum y); every image
  (heatmap) as (cells, nansum); every vector field as (arrows, sum u, sum v). A prototype item
  matches a today item when the counts agree and the sums agree to a relative 1e-9. Reported:
  how many of the prototype's items today also draws, and how many of today's the prototype
  draws.
- **a matplotlib animation**: the frame count, and the extent (x and y range) of everything drawn
  on the scene's axes at the first and the last frame; the last frame saved as PNG on both
  sides (``results/<script>/``) for the eye.
- **a Meshcat clip**: the frame count, the number of shapes sent, and the set of final world
  positions of the animated nodes (rounded to 1e-6): how many of the prototype's today also has.
- **a live pygame view**: the frames drawn, and the last frame saved as PNG on both sides.
- **a diagram**: nodes and edges of the Graphviz source.

The results land in ``cleanroom/graphics/results/<script>.json`` and are printed.
"""

import json
import os
import runpy
import subprocess
import sys
import time
import traceback
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
RESULTS = HERE / "results"
SCRIPTS = {
    "pendulum_classical_control": "examples/pendulum_classical_control.py",
    "pendulum_value_iteration": "examples/pendulum_value_iteration.py",
    "racecar_dynamic_mpc": "examples/racecar_dynamic_mpc.py",
    "game_cartpole": "examples/game_mode/game_cartpole.py",
    "game_udes_racecar": "examples/game_mode/game_udes_racecar.py",
}
RTOL = 1e-9

###############################################################################
# Fingerprints
###############################################################################


def close(a, b, rtol=RTOL):
    return abs(a - b) <= rtol * max(1.0, abs(a), abs(b))


def plot_items(fig):
    """The data a matplotlib figure draws: lines, images, vector fields."""
    from matplotlib.collections import QuadMesh
    from matplotlib.quiver import Quiver

    items = []
    for ax in fig.axes:
        for line in ax.get_lines():
            x, y = (np.asarray(v, float).ravel() for v in line.get_data())
            marker = line.get_marker() not in (None, "None", "", " ")
            if (
                (len(x) >= 3 or (marker and len(x)))
                and np.all(np.isfinite(x))
                and np.all(np.isfinite(y))
            ):
                items.append(("line", len(x), float(x.sum()), float(y.sum())))
        for c in ax.collections:
            if isinstance(c, QuadMesh):
                items.append(("image", *drawn_sum(c)))
            elif type(c).__name__ == "ContourSet" or hasattr(c, "levels"):
                for path in c.get_paths():
                    v = np.asarray(path.vertices, float)
                    if len(v):
                        items.append(
                            (
                                "contour",
                                len(v),
                                float(v[:, 0].sum()),
                                float(v[:, 1].sum()),
                            )
                        )
            elif isinstance(c, Quiver):
                items.append(
                    ("field", len(c.U), float(np.sum(c.U)), float(np.sum(c.V)))
                )
        for im in ax.images:
            items.append(("image", *drawn_sum(im)))
    return items


def drawn_sum(mappable):
    """An image's cells as drawn: clipped to its colour scale."""
    a = np.asarray(mappable.get_array(), float)
    norm = mappable.norm
    if norm.vmin is not None and norm.vmax is not None:
        a = np.clip(a, norm.vmin, norm.vmax)
    return a.size, float(np.nansum(a)), 0.0


def match_items(mine, theirs):
    """How many of ``mine`` have a twin in ``theirs``."""
    pool = list(theirs)
    n = 0
    for kind, size, s1, s2 in mine:
        for i, (k2, z2, t1, t2) in enumerate(pool):
            if k2 == kind and z2 == size and close(s1, t1) and close(s2, t2):
                n += 1
                pool.pop(i)
                break
    return n


def scene_extent(ax):
    """The x and y range of every line and patch drawn on a scene's axes."""
    pts = []
    for line in ax.get_lines():
        x, y = (np.asarray(v, float).ravel() for v in line.get_data())
        if len(x):
            pts.append(np.column_stack([x, y]))
    for patch in ax.patches:
        try:
            xy = patch.get_path().vertices
            xy = (
                patch.get_patch_transform().transform(xy)
                if hasattr(patch, "get_patch_transform")
                else xy
            )
            pts.append(np.asarray(xy, float))
        except Exception:
            pass
    if not pts:
        return None
    p = np.vstack(pts)
    p = p[np.all(np.isfinite(p), axis=1)]
    return [
        float(p[:, 0].min()),
        float(p[:, 0].max()),
        float(p[:, 1].min()),
        float(p[:, 1].max()),
    ]


def anim_fp(anim, fig, png):
    """Frame count, first and last extents, the last frame saved."""
    frames = list(anim.new_frame_seq())
    out = {"frames": len(frames)}
    ax = fig.axes[0]
    func = anim._func
    for name, k in (("first", frames[0]), ("last", frames[-1])):
        func(k, *getattr(anim, "_args", ()) or ())
        out[name] = scene_extent(ax)
        meshes = [c for c in ax.collections if type(c).__name__ == "QuadMesh"]
        if meshes:
            out[name + "_image_sum"] = drawn_sum(meshes[0])[1]
    fig.savefig(png, dpi=60)
    return out


###############################################################################
# Meshcat: the commands recorded instead of sent
###############################################################################

MESHCAT_LOG = []
DEPTH = [0]
BUILD_S = [0.0]


class RecordingWindow:
    """A Meshcat window that records the commands it is sent."""

    web_url = "http://recorded"

    def __init__(self, *args, log=None, **kwargs):
        self.log = MESHCAT_LOG if log is None else log

    def send(self, command):
        self.log.append(command.lower())

    def open(self):
        return self

    def wait(self):
        return ""

    def get_scene(self):
        return ""


def packed_mb(log):
    """The size of the commands as Meshcat's wire packs them, in MB."""
    import umsgpack

    return round(sum(len(umsgpack.packb(c)) for c in log) / 1e6, 3)


def meshcat_fp(start):
    """Shapes sent, the clip's frames, the animated nodes' final positions."""
    log = MESHCAT_LOG[start:]
    shapes = sum(1 for c in log if c["type"] == "set_object")
    clips = [c for c in log if c["type"] == "set_animation"]
    out = {"shapes_sent": shapes, "commands": len(log), "megabytes": packed_mb(log)}
    if not clips:
        return out
    final, frames = set(), 0
    for entry in clips[-1]["animations"]:
        for track in entry["clip"]["tracks"]:
            if track["name"] == ".position" and track["keys"]:
                frames = max(frames, len(track["keys"]))
                final.add(tuple(np.round(track["keys"][-1]["value"], 6)))
    out["clip_frames"] = frames
    out["final_positions"] = sorted(final)
    return out


###############################################################################
# The wrapped verbs
###############################################################################

LOG = []


def fingerprint(record, label, side, kind):
    """Today's record or the prototype's, as data."""
    out_dir = RESULTS / os.environ["CLEANROOM_SCRIPT"]
    out_dir.mkdir(parents=True, exist_ok=True)
    png = out_dir / f"{label}_{side}.png"
    records = record if isinstance(record, list) else [record]
    fps = []
    for r in records:
        if kind == "diagram":
            graph = r.figure if side == "prototype" else getattr(r, "figure", r)
            src = getattr(graph, "source", "")
            png.with_suffix(".gv").write_text(src)
            lines = [ln.strip() for ln in src.splitlines() if ln.startswith("\t")]
            nodes = [
                ln
                for ln in lines
                if "[" in ln
                and "->" not in ln
                and not ln.startswith(("node", "edge", "graph", "subgraph"))
            ]
            fps.append({"nodes": len(nodes), "edges": sum("->" in ln for ln in lines)})
        elif kind == "animation":
            renderer = getattr(r, "renderer", "")
            anim = getattr(r, "animation", None) if side == "today" else r.figure
            if renderer == "meshcat" or (side == "today" and anim is None):
                if side == "today" and hasattr(r, "clip"):
                    # Today's clip is built when it is shown or saved
                    t0 = time.perf_counter()
                    r.clip.built()
                    BUILD_S[0] = round(time.perf_counter() - t0, 3)
                fps.append({"meshcat": True})
            else:
                fig = anim._fig
                fps.append(anim_fp(anim, fig, png))
        else:
            fig = r.figure
            fig.savefig(png, dpi=60)
            fps.append({"items": plot_items(fig)})
    return fps


def wrap(owner, name, proto, kind, label=None):
    today = getattr(owner, name)

    def wrapped(*args, **kwargs):

        if DEPTH[0]:
            # A verb called by another verb: the outer call is the one compared
            return today(*args, **kwargs)
        DEPTH[0] += 1
        try:
            return compared(*args, **kwargs)
        finally:
            DEPTH[0] -= 1

    def compared(*args, **kwargs):
        import matplotlib.pyplot as plt

        tag = f"{len(LOG):02d}_{label or name}"
        entry = {"call": tag, "kind": kind}
        start = len(MESHCAT_LOG)
        t0 = time.perf_counter()
        result = today(*args, **kwargs)
        entry["today_s"] = round(time.perf_counter() - t0, 3)
        try:
            entry["today"] = fingerprint(result, tag, "today", kind)
            if (
                kind == "animation"
                and entry["today"]
                and "meshcat" in entry["today"][0]
            ):
                entry["today"] = [meshcat_fp(start)]
                entry["today_s"] = round(entry["today_s"] + BUILD_S[0], 3)
        except Exception as e:
            entry["today_error"] = repr(e)
        start = len(MESHCAT_LOG)
        try:
            t0 = time.perf_counter()
            mine = proto(*args, **{**kwargs, "show": False})
            entry["prototype_s"] = round(time.perf_counter() - t0, 3)
            entry["prototype"] = fingerprint(mine, tag, "prototype", kind)
            if (
                kind == "animation"
                and entry["prototype"]
                and "meshcat" in entry["prototype"][0]
            ):
                entry["prototype"] = [meshcat_fp(start)]
        except Exception as e:
            entry["prototype_error"] = repr(e)
            entry["prototype_traceback"] = traceback.format_exc()[-1500:]
        LOG.append(entry)
        plt.close("all")
        return result

    setattr(owner, name, wrapped)


def install():
    """Today's verbs wrapped, each paired with its prototype."""
    sys.path.insert(0, str(HERE / "prototype"))
    import meshcat.visualizer

    meshcat.visualizer.ViewerWindow = RecordingWindow
    from minilink.graphical.animation.renderers import meshcat_renderer

    meshcat_renderer.pipelined = lambda vis: vis

    import verbs as V

    import minilink.analysis
    from minilink import DynamicProgrammingPlanner
    from minilink.core.facades import animation as A
    from minilink.core.facades import plotting as P

    def plot_trajectory(sys_, traj=None, *, signals=None, **kw):
        return V.plot_trajectory(sys_, traj, signals_=signals, **kw)

    wrap(P.SystemPlotting, "plot_trajectory", plot_trajectory, "plot")
    wrap(P.DynamicPlotting, "plot_phase_plane", V.plot_phase_plane, "plot")
    wrap(P.SystemPlotting, "plot_diagram", V.plot_diagram, "diagram")
    wrap(A.SystemAnimation, "animate", V.animate, "animation")
    wrap(A.DynamicAnimation, "animate_modal", V.animate_modal, "animation")
    for verb in ("plot_bode", "plot_pzmap", "plot_root_locus", "plot_step_response"):
        wrap(P.LinearPlotting, verb, getattr(V, verb), "plot")
    wrap(
        minilink.analysis,
        "plot_region_of_attraction",
        V.plot_region_of_attraction,
        "plot",
    )

    D = DynamicProgrammingPlanner
    wrap(D, "plot_cost_to_go", V.dp_plot_cost_to_go, "plot")
    wrap(D, "plot_control_law", V.dp_plot_control_law, "plot")
    wrap(
        D,
        "animate_cost_to_go",
        lambda p, **kw: V.dp_animate(p, "value", **kw),
        "animation",
    )
    wrap(
        D,
        "animate_control_law",
        lambda p, **kw: V.dp_animate(p, "law", **kw),
        "animation",
    )

    install_live()


###############################################################################
# The live view: today's and the prototype's drawn from the same realtime loop
###############################################################################


def install_live():
    import minigfx.renderers.pygame as proto_pygame
    from minigfx import animation as proto_animation

    from minilink.graphical.animation import animator as today_animator
    from minilink.simulation.realtime import simulator as rt

    class OffscreenView(proto_pygame.View):
        """The prototype's pygame view, drawn on a surface of its own (one display per process)."""

        def __init__(self, static, camera, *, title=None):
            import pygame

            self.pg = pygame
            self.screen = pygame.Surface((proto_pygame.SIZE, proto_pygame.SIZE))
            self.static, self.camera, self.centre = static, camera, camera.target
            self.drawn = 0

        def draw(self, inst):
            pg = self.pg
            flip, pg.display.flip = pg.display.flip, lambda: None
            try:
                n = super().draw(inst)
            finally:
                pg.display.flip = flip
            self.drawn += 1
            return n

    TodayAnimator = today_animator.Animator

    class PairedAnimator(TodayAnimator):
        """Today's live animator, with the prototype's view drawn beside it."""

        def open_live_scene(self, backend, x, u, t, **kw):
            out = super().open_live_scene(backend, x, u, t, **kw)
            static = proto_animation.static_with_overlays(
                self.sys if hasattr(self, "sys") else SYS[0]
            )
            first = [proto_animation.instant_of(SYS[0], x, u, t)]
            camera = proto_animation.camera_of(SYS[0], static, first)
            if "Meshcat" in type(backend).__name__:
                import meshcat
                import minigfx.renderers.meshcat as proto_meshcat

                self.proto_log, self.today_start = [], len(MESHCAT_LOG)
                vis = meshcat.Visualizer(window=RecordingWindow(log=self.proto_log))
                self.proto = proto_meshcat.View(static, camera, vis=vis)
                self.proto.drawn = 0
                self.proto_open = len(self.proto_log)
            else:
                self.proto = OffscreenView(static, camera)
            self.proto.draw(first[0])
            self.today_frames = 0
            return out

        def update_live_frame(self, backend, x, u, t, **kw):
            events = super().update_live_frame(backend, x, u, t, **kw)
            self.today_frames += 1
            import pygame

            surface = (
                pygame.display.get_surface() if pygame.display.get_init() else None
            )
            if surface is not None:
                self.today_last = surface.copy()
            if self.today_frames == 1 and hasattr(self, "proto_log"):
                # The live frames start after the scene is open and the first frame drawn
                self.today_open = len(MESHCAT_LOG) - self.today_start
                self.proto_open = len(self.proto_log)
            self.proto.draw(proto_animation.instant_of(SYS[0], x, u, t))
            self.proto.drawn = getattr(self.proto, "drawn", 0) + (
                1 if hasattr(self, "proto_log") else 0
            )
            return events

    SYS = []
    rt_init = rt.RealtimeSimulator.__init__
    rt_run = rt.RealtimeSimulator.run

    def init(self, sys_, *args, **kwargs):
        SYS[:] = [sys_]
        today_animator.Animator = PairedAnimator
        try:
            rt_init(self, sys_, *args, **kwargs)
        finally:
            today_animator.Animator = TodayAnimator

    def run(self, *args, **kwargs):
        import pygame

        # As the inventory ran the games: two simulated seconds
        self.tf = 2.0
        traj = rt_run(self, *args, **kwargs)
        animator = self._animator
        entry = {
            "call": f"{len(LOG):02d}_realtime_{self.renderer}",
            "kind": "live",
            "today": [{"frames": animator.today_frames + 1}],
            "prototype": [{"frames": animator.proto.drawn}],
        }
        if hasattr(animator, "proto_log"):
            n = animator.today_frames - 1
            today_live = MESHCAT_LOG[animator.today_start + animator.today_open :]
            proto_live = animator.proto_log[animator.proto_open :]
            entry["today"][0].update(
                commands_per_frame=round(len(today_live) / n, 1),
                kb_per_frame=round(1e3 * packed_mb(today_live) / n, 2),
            )
            entry["prototype"][0].update(
                commands_per_frame=round(len(proto_live) / n, 1),
                kb_per_frame=round(1e3 * packed_mb(proto_live) / n, 2),
            )
        out_dir = RESULTS / os.environ["CLEANROOM_SCRIPT"]
        out_dir.mkdir(parents=True, exist_ok=True)
        surface = getattr(animator, "today_last", None)
        if surface is not None:
            pygame.image.save(surface, str(out_dir / f"{entry['call']}_today.png"))
        if hasattr(animator.proto, "screen"):
            pygame.image.save(
                animator.proto.screen, str(out_dir / f"{entry['call']}_prototype.png")
            )
        LOG.append(entry)
        return traj

    rt.RealtimeSimulator.__init__ = init
    rt.RealtimeSimulator.run = run
    try:
        from minilink import simulation

        simulation.RealtimeSimulator = rt.RealtimeSimulator
    except ImportError:
        pass


###############################################################################
# Comparison
###############################################################################


def compare(entry):
    """One line per call: what agrees and what does not."""
    if "prototype_error" in entry or "today_error" in entry:
        return f"ERROR {entry.get('prototype_error') or entry.get('today_error')}"
    today, mine = entry["today"], entry["prototype"]
    if len(today) != len(mine):
        return f"records: today {len(today)}, prototype {len(mine)}"
    notes = []
    for a, b in zip(today, mine):
        if "items" in a:
            n_mine = match_items(b["items"], a["items"])
            n_today = match_items(a["items"], b["items"])
            notes.append(
                f"prototype items in today {n_mine}/{len(b['items'])}, "
                f"today items in prototype {n_today}/{len(a['items'])}"
            )
        elif "clip_frames" in a or "clip_frames" in b:
            fa, fb = (
                set(map(tuple, a.get("final_positions", []))),
                set(map(tuple, b.get("final_positions", []))),
            )
            notes.append(
                f"clip frames {a.get('clip_frames')} / {b.get('clip_frames')}, shapes sent "
                f"{a.get('shapes_sent')} / {b.get('shapes_sent')}, final node positions "
                f"shared {len(fa & fb)} (today {len(fa)}, prototype {len(fb)}), "
                f"MB {a.get('megabytes')} / {b.get('megabytes')}"
            )
        elif "frames" in a and "first" in a:
            ext = [np.round(a.get(k) or [], 3).tolist() for k in ("last",)] + [
                np.round(b.get(k) or [], 3).tolist() for k in ("last",)
            ]
            img = ""
            if "last_image_sum" in a:
                img = (
                    f", last image sum {a['last_image_sum']:.6g} / {b.get('last_image_sum', float('nan')):.6g}"
                    f" {'equal' if close(a['last_image_sum'], b.get('last_image_sum', np.nan)) else 'DIFFER'}"
                )
            notes.append(
                f"frames {a['frames']} / {b['frames']}, last extent {ext[0]} / {ext[1]}{img}"
            )
        elif "frames" in a:
            note = f"live frames {a['frames']} / {b['frames']}"
            if "commands_per_frame" in a:
                note += (
                    f", Meshcat commands per frame {a['commands_per_frame']} / "
                    f"{b['commands_per_frame']}, kB per frame {a['kb_per_frame']} / "
                    f"{b['kb_per_frame']}"
                )
            notes.append(note)
        elif "nodes" in a:
            notes.append(
                f"nodes {a['nodes']} / {b['nodes']}, edges {a['edges']} / {b['edges']}"
            )
    return "; ".join(notes) + "  (today / prototype)"


def run_one(name):
    os.environ["CLEANROOM_SCRIPT"] = name
    np.random.seed(0)
    install()
    t0 = time.perf_counter()
    status = "ok"
    try:
        runpy.run_path(str(ROOT / SCRIPTS[name]), run_name="__main__")
    except SystemExit:
        pass
    except Exception:
        status = traceback.format_exc()[-2000:]
    result = {
        "script": SCRIPTS[name],
        "status": status,
        "wall_s": round(time.perf_counter() - t0, 1),
        "calls": LOG,
    }
    RESULTS.mkdir(exist_ok=True)
    (RESULTS / f"{name}.json").write_text(json.dumps(result, indent=1, default=str))


def main():
    names = sys.argv[1:] or list(SCRIPTS)
    if len(names) == 2 and names[0] == "--one":
        return run_one(names[1])
    env = {
        **os.environ,
        "MINILINK_HEADLESS": "1",
        "MPLBACKEND": "Agg",
        "SDL_VIDEODRIVER": "dummy",
        "PYTHONPATH": str(ROOT),
    }
    for name in names:
        subprocess.run(
            [sys.executable, __file__, "--one", name],
            env=env,
            cwd=ROOT,
            timeout=1800,
            stdout=subprocess.DEVNULL,
        )
        result = json.loads((RESULTS / f"{name}.json").read_text())
        print(
            f"\n## {name}: {'ok' if result['status'] == 'ok' else 'FAILED'} ({result['wall_s']} s)"
        )
        if result["status"] != "ok":
            print(result["status"])
        for entry in result["calls"]:
            times = (
                f"[{entry.get('today_s', '-')} s / {entry.get('prototype_s', '-')} s]"
            )
            print(f"- {entry['call']} {times}: {compare(entry)}")


if __name__ == "__main__":
    main()
