"""Run one example script or course notebook unchanged, headless and seeded; save its fingerprint.

The fingerprint is what a reader could compare between two libraries: the printed output, and
every number the run leaves in its namespace (arrays, scalars, trajectories, a system's last
trajectory). With ``--integrated`` the integrated prototype is activated first
(``cleanroom/integrated``): today's spine modules resolve to the prototype's.

Run from the worktree root:

    MINILINK_HEADLESS=1 MPLBACKEND=Agg SDL_VIDEODRIVER=dummy PYTHONPATH=$PWD \
        python cleanroom/round3/integrate-planners/run_case.py examples/x.py out/x [--integrated]

Writes ``out/x.json`` (status, error, stdout, a summary per number) and ``out/x.npz``
(the numbers themselves). A live session (``RealtimeSimulator``) is run with no renderer, no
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
    out.parent.mkdir(parents=True, exist_ok=True)

    if integrated:
        sys.path.insert(0, str(ROOT / "cleanroom" / "integrated"))
        import integrated.activate as activate

        activate.install()
        trap_todays_compile()
    headless_live_sessions()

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
