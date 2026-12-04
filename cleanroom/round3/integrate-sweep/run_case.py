"""Run one example script or course notebook unchanged, headless and seeded; save its fingerprint.

The fingerprint is what a reader could compare between two libraries: the printed output, and
every number the run leaves in its namespace (arrays, scalars, trajectories, a system's last
trajectory). With ``--integrated`` the integrated prototype is activated first
(``cleanroom/integrated``): today's spine modules resolve to the prototype's.

Run from the worktree root:

    MINILINK_HEADLESS=1 MPLBACKEND=Agg SDL_VIDEODRIVER=dummy PYTHONPATH=$PWD \
        python cleanroom/round3/integrate-sweep/run_case.py examples/x.py out/x [--integrated]

Writes ``out/x.json`` (status, error, stdout, a summary per number) and ``out/x.npz``
(the numbers themselves). Stage C3 adds the pictures (``graphics`` in the JSON): every matplotlib
figure's data lines, images, vector fields and contours; every ``animate`` call's frame count and
extents; every Meshcat command (recorded, no server starts); every diagram's nodes and edges. A
live session (``RealtimeSimulator``) is run with no renderer, no
pilot and ``tf = LIVE_TF``: the headless keywords round 2 keeps at every point.
"""

import contextlib
import io
import json
import os
import random
import runpy
import sys
import time
import traceback
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
LIVE_TF = 2.0


def main():
    path, out = Path(sys.argv[1]).resolve(), Path(sys.argv[2]).resolve()
    integrated = "--integrated" in sys.argv
    graphics_only = "--graphics-only" in sys.argv
    out.parent.mkdir(parents=True, exist_ok=True)

    if integrated:
        sys.path.insert(0, str(ROOT / "cleanroom" / "integrated"))
        import integrated.activate as activate

        activate.install()
        trap_todays_compile()
    if graphics_only:
        # Today's library with the integrated graphics only: the run's numbers are today's, so a
        # picture that differs is graphics' doing
        sys.path.insert(0, str(ROOT / "cleanroom" / "integrated"))
        import integrated.activate as activate

        activate.install_graphics()
        integrated = "graphics-only"
    headless_live_sessions()
    record_pictures()

    np.random.seed(0)
    random.seed(0)
    namespace = {"__name__": "__main__", "__file__": str(path.resolve())}
    stdout = io.StringIO()
    status, error = "ok", ""
    start = time.perf_counter()
    cwd = os.getcwd()
    os.chdir(path.resolve().parent)
    sys.path.insert(0, str(path.resolve().parent))
    try:
        with contextlib.redirect_stdout(stdout):
            if path.suffix == ".ipynb":
                run_notebook(path.resolve(), namespace)
            else:
                namespace = runpy.run_path(str(path.resolve()), run_name="__main__")
    except BaseException as exc:  # noqa: BLE001 - a failed run is a result
        status = "failed"
        error = "".join(traceback.format_exception(exc))[-4000:]
        namespace = namespace if isinstance(namespace, dict) else {}
    finally:
        os.chdir(cwd)
    wall = time.perf_counter() - start

    numbers = fingerprint(namespace)
    np.savez(out.with_suffix(".npz"), **{k: v for k, v in numbers.items()})
    record = {
        "case": str(path),
        "integrated": integrated,
        "status": status,
        "error": error,
        "wall_s": round(wall, 2),
        "stdout": stdout.getvalue()[-20000:],
        "numbers": {k: summary(v) for k, v in numbers.items()},
        "todays_compile_used": sorted(TODAYS_COMPILE_USED),
        "graphics": pictures(),
        "borrowed_drawing": borrowed_drawing(integrated),
        "modules": sorted(m for m in sys.modules if m.startswith(("minilink", "integrated"))),
    }
    out.with_suffix(".json").write_text(json.dumps(record, indent=1, default=str))
    print(f"{path}: {status} in {wall:.1f} s, {len(numbers)} numbers")
    if error:
        print(error[-1500:])


TODAYS_COMPILE_USED = set()


def trap_todays_compile():
    """Record each use of today's compile (its plan builders, its evaluator classes) in an integrated run."""
    import importlib

    for module_name in ("minilink.core.compile.plan", "minilink.core.compile.evaluators.base",
                        "minilink.core.compile.evaluators.dynamic", "minilink.core.compile.evaluators.diagram",
                        "minilink.core.compile.evaluators.discrete"):
        try:
            module = importlib.import_module(module_name)
        except Exception:  # noqa: BLE001 - a module that does not import is not used either
            TODAYS_COMPILE_USED.add(f"{module_name} (does not import)")
            continue
        for name, value in list(vars(module).items()):
            if getattr(value, "__module__", None) != module_name:
                continue
            if isinstance(value, type) and ("Evaluator" in name or "Plan" in name):
                original = value.__init__

                def init(self, *args, __original=original, __name=f"{module_name}.{name}", **kwargs):
                    TODAYS_COMPILE_USED.add(__name)
                    __original(self, *args, **kwargs)

                value.__init__ = init
            elif callable(value) and name.startswith("build_"):
                def wrapped(*args, __original=value, __name=f"{module_name}.{name}", **kwargs):
                    TODAYS_COMPILE_USED.add(__name)
                    return __original(*args, **kwargs)

                setattr(module, name, wrapped)


###############################################################################
# The pictures: what each side drew, as data
###############################################################################

FIGURES = []  # (figure, made inside an animation)
CALLS = []  # one entry per wrapped drawing verb
MESHCAT_LOG = []
INSIDE = [0]


def record_pictures():
    """Every figure kept, every animate and diagram call fingerprinted, Meshcat recorded, on either side."""
    import matplotlib.figure
    import meshcat.visualizer

    init = matplotlib.figure.Figure.__init__

    def figure_init(self, *args, **kwargs):
        init(self, *args, **kwargs)
        FIGURES.append((self, INSIDE[0] > 0))

    matplotlib.figure.Figure.__init__ = figure_init
    meshcat.visualizer.ViewerWindow = RecordingWindow
    from minilink.graphical.animation.renderers import meshcat_renderer

    meshcat_renderer.pipelined = lambda vis: vis

    from minilink.core.facades import animation, plotting

    wrap(animation.SystemAnimation, "animate", "animation")
    wrap(animation.SystemAnimation, "render", "animation")
    wrap(animation.DynamicAnimation, "animate_modal", "animation")
    wrap(plotting.SystemPlotting, "plot_diagram", "diagram")


class RecordingWindow:
    """A Meshcat window that records the commands it is sent: no server, no socket."""

    web_url = "http://recorded"

    def __init__(self, *args, **kwargs):
        self.zmq_url = "tcp://recorded"

    def send(self, command):
        MESHCAT_LOG.append(command.lower())

    def connect_zmq(self):
        return None

    def open(self):
        return self

    def wait(self):
        return ""

    def get_scene(self):
        return ""


def wrap(owner, name, kind):
    verb = getattr(owner, name)

    def wrapped(*args, **kwargs):
        if INSIDE[0]:
            return verb(*args, **kwargs)
        INSIDE[0] += 1
        start = len(MESHCAT_LOG)
        t0 = time.perf_counter()
        try:
            result = verb(*args, **kwargs)
        finally:
            INSIDE[0] -= 1
        entry = {"verb": name, "kind": kind, "renderer": kwargs.get("renderer", "matplotlib"),
                 "s": round(time.perf_counter() - t0, 3)}
        INSIDE[0] += 1
        try:
            entry.update(fingerprint_of(result, kind, start))
        except Exception as exc:  # noqa: BLE001 - a picture that cannot be read is a result
            entry["error"] = repr(exc)[:300]
        finally:
            INSIDE[0] -= 1
        CALLS.append(entry)
        return result

    setattr(owner, name, wrapped)


def fingerprint_of(result, kind, start):
    if isinstance(result, list):
        return {"clips": [fingerprint_of(r, kind, len(MESHCAT_LOG)) for r in result]}
    if kind == "diagram":
        graph = getattr(result, "figure", result)
        source = getattr(graph, "source", "") or ""
        lines = [ln.strip() for ln in source.splitlines() if ln.startswith("\t")]
        nodes = [ln for ln in lines if "[" in ln and "->" not in ln
                 and not ln.startswith(("node", "edge", "graph", "subgraph", "label"))]
        return {"nodes": len(nodes), "edges": sum("->" in ln for ln in lines), "source": source[:6000]}
    renderer = getattr(result, "renderer", "")
    if renderer == "meshcat" or len(MESHCAT_LOG) > start:
        clip = getattr(result, "clip", None)
        if clip is not None and hasattr(clip, "built"):
            clip.built()
        return meshcat_fp(MESHCAT_LOG[start:])
    anim = result.animation
    return animation_fp(anim)


def animation_fp(anim):
    """Frame count, and the extent of what is drawn at the first and last frames."""
    frames = list(anim.new_frame_seq())
    out = {"frames": len(frames)}
    ax = anim._fig.axes[0]
    for name, k in (("first", frames[0]), ("last", frames[-1])):
        anim._func(k, *(getattr(anim, "_args", ()) or ()))
        out[name] = scene_extent(ax)
    return out


def scene_extent(ax):
    pts = []
    for line in ax.get_lines():
        x, y = (np.asarray(v, float).ravel() for v in line.get_data())
        if len(x):
            pts.append(np.column_stack([x, y]))
    for patch in ax.patches:
        try:
            xy = patch.get_path().vertices
            if hasattr(patch, "get_patch_transform"):
                xy = patch.get_patch_transform().transform(xy)
            pts.append(np.asarray(xy, float))
        except Exception:  # noqa: BLE001
            pass
    if not pts:
        return None
    p = np.vstack(pts)
    p = p[np.all(np.isfinite(p), axis=1)]
    return [round(float(v), 4) for v in (p[:, 0].min(), p[:, 0].max(), p[:, 1].min(), p[:, 1].max())]


def meshcat_fp(log):
    """Shapes sent, commands, packed size, the clip's frames and the animated nodes' final positions."""
    import umsgpack

    shapes = sum(1 for c in log if c["type"] == "set_object")
    clips = [c for c in log if c["type"] == "set_animation"]
    out = {"meshcat_commands": len(log), "shapes_sent": shapes,
           "kilobytes": round(sum(len(umsgpack.packb(c)) for c in log) / 1e3, 1)}
    if clips:
        final, frames = set(), 0
        for entry in clips[-1]["animations"]:
            for track in entry["clip"]["tracks"]:
                if track["name"] == ".position" and track["keys"]:
                    frames = max(frames, len(track["keys"]))
                    final.add(tuple(np.round(track["keys"][-1]["value"], 4)))
        out["clip_frames"] = frames
        out["final_positions"] = sorted(final)
    return out


def pictures():
    """Every plot figure's items (lines, images, fields, contours), then each wrapped call."""
    plots = []
    for fig, in_animation in FIGURES:
        if in_animation:
            continue
        try:
            items = plot_items(fig)
        except Exception as exc:  # noqa: BLE001
            items = [("error", repr(exc)[:200])]
        if items:
            plots.append(items)
    return {"plots": plots, "calls": CALLS}


def plot_items(fig):
    from matplotlib.collections import QuadMesh
    from matplotlib.quiver import Quiver

    items = []
    for ax in fig.axes:
        for line in ax.get_lines():
            x, y = (np.asarray(v, float).ravel() for v in line.get_data())
            marker = line.get_marker() not in (None, "None", "", " ")
            # A data line (three points or more) or a marker set; a two-point reference mark is a look
            if (len(x) >= 3 or (marker and len(x))) and np.all(np.isfinite(x)) and np.all(np.isfinite(y)):
                items.append(("line", len(x), float(x.sum()), float(y.sum())))
        for c in ax.collections:
            if isinstance(c, QuadMesh):
                a = np.asarray(c.get_array(), float)
                if c.norm.vmin is not None and c.norm.vmax is not None:
                    a = np.clip(a, c.norm.vmin, c.norm.vmax)
                items.append(("image", int(a.size), float(np.nansum(a)), 0.0))
            elif isinstance(c, Quiver):
                items.append(("field", len(c.U), float(np.sum(c.U)), float(np.sum(c.V))))
        for im in ax.images:
            a = np.asarray(im.get_array(), float)
            items.append(("image", int(a.size), float(np.nansum(a)), 0.0))
    return items


def borrowed_drawing(integrated):
    if not integrated:
        return {}
    from integrated.graphics.verbs import BORROWED_CALLS

    return {f"{verb} ({renderer})": n for (verb, renderer), n in BORROWED_CALLS.items()}


def run_notebook(path, namespace):
    """Each code cell in order in one namespace; IPython magics and shell lines skipped."""
    cells = json.loads(path.read_text())["cells"]
    for i, cell in enumerate(cells):
        if cell["cell_type"] != "code":
            continue
        source = "".join(cell["source"])
        lines = [line for line in source.splitlines() if not line.lstrip().startswith(("%", "!"))]
        code = compile("\n".join(lines), f"{path.name}[cell {i}]", "exec")
        exec(code, namespace)


def headless_live_sessions():
    """A live session with no renderer, no pilot and a short ``tf``, whichever library answers."""
    try:
        from minilink.simulation import realtime
    except Exception:  # noqa: BLE001 - a library without a live session
        return
    cls = realtime.RealtimeSimulator
    original = cls.__init__

    def init(self, sys_, *args, **options):
        options.update(renderer=None, input=None, tf=LIVE_TF, plot=False)
        original(self, sys_, *args, **options)

    cls.__init__ = init


def fingerprint(namespace):
    """Every number the run leaves: arrays, scalars, trajectories and systems' last runs."""
    numbers = {}
    for name, value in list(namespace.items()):
        if name.startswith("_"):
            continue
        add(numbers, name, value, depth=0)
    return numbers


def add(numbers, name, value, depth):
    if isinstance(value, bool):
        return
    if isinstance(value, (int, float, np.integer, np.floating)):
        numbers[name] = np.asarray(value, dtype=float)
        return
    if isinstance(value, np.ndarray):
        if value.dtype.kind in "fiuc" and value.size < 5_000_000:
            numbers[name] = np.asarray(value)
        return
    if type(value).__module__.startswith("jax") and hasattr(value, "shape"):
        try:
            numbers[name] = np.asarray(value)
        except Exception:  # noqa: BLE001 - a tracer or a key
            pass
        return
    if depth > 0:
        return
    t, x = getattr(value, "t", None), getattr(value, "x", None)
    if isinstance(t, np.ndarray) and isinstance(x, np.ndarray) and hasattr(value, "u"):
        for part in ("t", "x", "u"):
            add(numbers, f"{name}.{part}", getattr(value, part, None), depth + 1)
        return
    traj = vars(value).get("traj") if hasattr(value, "__dict__") else None
    if traj is not None and hasattr(traj, "x"):
        for part in ("t", "x", "u"):
            add(numbers, f"{name}.traj.{part}", getattr(traj, part, None), depth + 1)


def summary(a):
    a = np.asarray(a)
    flat = a.reshape(-1).astype(complex if a.dtype.kind == "c" else float)
    if flat.size <= 4:
        return [str(v) if a.dtype.kind == "c" else float(v) for v in flat]
    return {"shape": list(a.shape), "norm": float(np.linalg.norm(flat))}


if __name__ == "__main__":
    main()
