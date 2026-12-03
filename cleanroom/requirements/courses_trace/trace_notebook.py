"""Run one teaching notebook headless, cell by cell, and write what it used as JSON.

    python trace_notebook.py NOTEBOOK OUT.json [--plain] [--timeout SECONDS]

The code cells are written out as one script (``OUT.py``, a ``# %% [cell i]`` marker before
each cell) and executed cell by cell in one namespace, from the notebook's folder, the way a
kernel runs them: matplotlib on Agg, figures closed after each cell, the first error stops
the run. ``get_ipython()`` is a stub, so the Colab install cell is inert.

Traced (default): coverage.py over ``minilink/`` (line coverage, per-script data file
``OUT.coverage``) and a ``sys.monitoring`` hook that records

- every call whose caller is the script and whose callee is code under ``minilink/``: the
  script line, the callee's module and qualified name, the receiver's class, every bound
  argument summarized (option strings, flags and numbers as values, arrays by shape) and
  which ones the call site passed explicitly (from the script's syntax tree);
- every class under ``minilink/`` whose ``__init__`` ran, and whether the script built it.

``--plain`` runs the same cells with no tracing, for the wall time.

``--stub-sb3`` puts a stand-in ``stable_baselines3`` module in place (its classes raise when
built) and ``--continue-on-error`` runs every cell, recording each failed one: together they run
a notebook whose Stable-Baselines3 cells cannot run here, and every other cell.
"""

from __future__ import annotations

import argparse
import ast
import json
import os
import signal
import sys
import time
import traceback
from pathlib import Path

import nbformat

ROOT = Path(os.environ.get("MINILINK_ROOT", os.getcwd())).resolve()
MINI = str(ROOT / "minilink") + os.sep
TOOL = 3
MAX_SAMPLES = 20  # calls of one site summarized before only counting
MAX_DISTINCT = 6  # distinct argument sets kept per call site


class ScriptTimeout(BaseException):
    """The run went past its time limit."""


class SB3Unavailable(RuntimeError):
    """Stable-Baselines3 is not installed here."""


def install_sb3_stub():
    import types

    module = types.ModuleType("stable_baselines3")

    class _Unavailable:
        def __init__(self, *args, **kwargs):
            raise SB3Unavailable("stable_baselines3 is not installed: cell not run")

    def stand_in(name):
        if name.startswith("_"):
            raise AttributeError(name)
        return type(name, (_Unavailable,), {})

    module.__getattr__ = stand_in
    sys.modules["stable_baselines3"] = module


class _IPythonStub:
    """The two IPython hooks the notebooks reach, inert outside Colab."""

    def run_line_magic(self, *args, **kwargs):
        return None

    def run_cell_magic(self, *args, **kwargs):
        return None

    def system(self, *args, **kwargs):
        return None


def notebook_cells(path: Path) -> list[str]:
    nb = nbformat.read(path, as_version=4)
    cells = []
    for cell in nb.cells:
        if cell.cell_type != "code":
            continue
        lines = []
        for line in cell.source.splitlines():
            stripped = line.lstrip()
            if stripped.startswith(("%", "!")):
                indent = line[: len(line) - len(stripped)]
                line = f"{indent}pass  # magic: {stripped}"
            lines.append(line)
        cells.append("\n".join(lines))
    return cells


def write_script(cells: list[str], script: Path) -> list[int]:
    """Write the cells as one script; return each cell's first line (1-based)."""
    text, starts, line = [], [], 1
    for i, src in enumerate(cells):
        text.append(f"# %% [cell {i}]")
        line += 1
        starts.append(line)
        text.append(src)
        line += src.count("\n") + 1
    script.write_text("\n".join(text) + "\n")
    return starts


# ---------------------------------------------------------------------------
# Value summaries: what a call passed, without calling back into minilink
# ---------------------------------------------------------------------------


def summarize(v, depth=0):
    import numpy as np

    if v is None or isinstance(v, (bool, int, float)):
        if isinstance(v, float) and not np.isfinite(v):
            return repr(v)
        return v
    if isinstance(v, str):
        return v if len(v) <= 80 else v[:77] + "..."
    if isinstance(v, np.generic):
        return summarize(v.item(), depth)
    if isinstance(v, np.ndarray):
        if v.size <= 8 and v.dtype.kind in "biuf":
            return {"ndarray": list(v.shape), "values": np.round(v, 6).tolist()}
        return {"ndarray": list(v.shape)}
    tname = f"{type(v).__module__}.{type(v).__qualname__}"
    if tname.startswith("jax") or tname.startswith("jaxlib"):
        return {"jax_array": list(getattr(v, "shape", ()))}
    if isinstance(v, (tuple, list)):
        if len(v) <= 8 and depth < 2:
            return [summarize(x, depth + 1) for x in v]
        return f"<{type(v).__name__} of {len(v)}>"
    if isinstance(v, dict):
        if len(v) <= 16 and depth < 2:
            return {str(k): summarize(x, depth + 1) for k, x in v.items()}
        return f"<dict of {len(v)}>"
    if isinstance(v, type):
        return f"<class {v.__module__}.{v.__qualname__}>"
    if callable(v) and hasattr(v, "__qualname__"):
        mod = getattr(v, "__module__", "?")
        return f"<function {mod}.{v.__qualname__}>"
    return f"<{tname}>"


def jdump(x):
    return json.dumps(x, sort_keys=True, default=str)


# ---------------------------------------------------------------------------
# The call sites of the script, from its syntax tree
# ---------------------------------------------------------------------------


def call_sites(source: str) -> dict[int, list[dict]]:
    """Line -> the calls that start on it: called name, positional count, keywords."""
    sites: dict[int, list[dict]] = {}
    for node in ast.walk(ast.parse(source)):
        if not isinstance(node, ast.Call):
            continue
        f = node.func
        name = f.attr if isinstance(f, ast.Attribute) else getattr(f, "id", None)
        sites.setdefault(node.lineno, []).append(
            {
                "name": name,
                "n_args": len(node.args),
                "keywords": [k.arg for k in node.keywords if k.arg is not None],
                "star": any(isinstance(a, ast.Starred) for a in node.args)
                or any(k.arg is None for k in node.keywords),
                "text": ast.get_source_segment(source, node)[:200],
            }
        )
    return sites


# ---------------------------------------------------------------------------
# The recorder
# ---------------------------------------------------------------------------


class Recorder:
    def __init__(self, script_file: str, sites: dict[int, list[dict]]):
        self.script_file = script_file
        self.sites = sites
        self.calls: dict[tuple, dict] = {}
        self.inits: dict[tuple, dict] = {}
        self.classes: dict[tuple, type] = {}

    def module_of(self, filename: str) -> str:
        rel = filename[len(MINI) :]
        mod = "minilink." + rel[:-3].replace(os.sep, ".")
        return mod[: -len(".__init__")] if mod.endswith(".__init__") else mod

    def on_start(self, code, offset):
        fn = code.co_filename
        if not fn.startswith(MINI):
            return sys.monitoring.DISABLE
        frame = sys._getframe(1)
        back = frame.f_back
        from_script = back is not None and back.f_code.co_filename == self.script_file
        name = code.co_name
        if name == "__init__":
            this = frame.f_locals.get("self")
            if this is not None:
                cls = type(this)
                key = (cls.__module__, cls.__qualname__)
                rec = self.inits.get(key)
                if rec is None:
                    rec = self.inits[key] = {"count": 0, "by_script": 0, "lines": []}
                    self.classes[key] = cls
                # One construction = the outermost __init__ on this object (its own or a base's)
                if (
                    back is None
                    or back.f_code.co_name != "__init__"
                    or back.f_locals.get("self") is not this
                ):
                    rec["count"] += 1
                if from_script:
                    rec["by_script"] += 1
                    if back.f_lineno not in rec["lines"] and len(rec["lines"]) < 10:
                        rec["lines"].append(back.f_lineno)
        if not from_script:
            return None
        if name == "__getattr__" and code.co_qualname.endswith("__getattr__") and (
            fn.endswith("exports.py")
        ):
            return None
        self.record(code, frame, back)
        return None

    def record(self, code, frame, back):
        line = back.f_lineno
        key = (line, code.co_filename, code.co_qualname)
        rec = self.calls.get(key)
        if rec is None:
            loc = frame.f_locals
            this = loc.get("self", loc.get("cls"))
            receiver = None
            if this is not None:
                t = this if isinstance(this, type) else type(this)
                receiver = f"{t.__module__}.{t.__qualname__}"
            rec = self.calls[key] = {
                "line": line,
                "module": self.module_of(code.co_filename),
                "qualname": code.co_qualname,
                "receiver": receiver,
                "count": 0,
                "argsets": [],
                "explicit": None,
                "site": None,
            }
            rec["site"], rec["explicit"] = self.match_site(code, line, this)
        rec["count"] += 1
        if rec["count"] > MAX_SAMPLES or len(rec["argsets"]) >= MAX_DISTINCT:
            return
        args = self.bound_args(code, frame)
        s = jdump(args)
        if all(jdump(a) != s for a in rec["argsets"]):
            rec["argsets"].append(args)

    def bound_args(self, code, frame):
        loc = frame.f_locals
        n = code.co_argcount + code.co_kwonlyargcount
        flags = code.co_flags
        names = list(code.co_varnames[:n])
        if flags & 0x04:  # *args
            names.append(code.co_varnames[n])
            n += 1
        if flags & 0x08:  # **kwargs
            names.append(code.co_varnames[n])
        out = {}
        for nm in names:
            if nm in ("self", "cls") or nm not in loc:
                continue
            out[nm] = summarize(loc[nm])
        return out

    def match_site(self, code, line, this):
        """The call node on that line that reached this callee, and its explicit arguments."""
        cands = self.sites.get(line, [])
        name = code.co_name
        names = {name}
        if name == "__init__" and this is not None:
            t = this if isinstance(this, type) else type(this)
            names |= {c.__name__ for c in t.__mro__}
            names.add("super")
        if name == "__call__":
            names.add(None)
        hits = [c for c in cands if c["name"] in names]
        if not hits:
            kind = "operator" if name.startswith("__") and name.endswith("__") else "implicit"
            return {"kind": kind, "text": None}, None
        c = hits[0]
        varnames = list(code.co_varnames[: code.co_argcount])
        if varnames and varnames[0] in ("self", "cls"):
            varnames = varnames[1:]
        explicit = varnames[: c["n_args"]] + c["keywords"]
        return {"kind": "call", "text": c["text"], "star": c["star"]}, explicit


# ---------------------------------------------------------------------------
# Running
# ---------------------------------------------------------------------------


def run(nb_path: Path, out: Path, plain: bool, timeout: float, keep_going: bool = False) -> dict:
    cells = notebook_cells(nb_path)
    script = out.with_suffix(".py")
    starts = write_script(cells, script)
    source = script.read_text()
    script_file = str(script.resolve())

    os.chdir(nb_path.parent)
    sys.path.insert(0, str(nb_path.parent))
    sys.path.insert(0, str(ROOT))
    sys.argv = [script_file]

    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    try:
        from IPython.display import display
    except ImportError:  # pragma: no cover
        display = print
    ns = {"__name__": "__main__", "__file__": script_file, "get_ipython": _IPythonStub,
          "display": display}
    ns["get_ipython"] = lambda: _IPythonStub()

    rec = cov = None
    if not plain:
        import coverage

        cov = coverage.Coverage(
            data_file=str(out.with_suffix(".coverage")), source=[MINI.rstrip(os.sep)],
            branch=False,
        )
        rec = Recorder(script_file, call_sites(source))

    def on_alarm(signum, frame):
        raise ScriptTimeout()

    signal.signal(signal.SIGALRM, on_alarm)
    signal.alarm(int(timeout))

    result = {"notebook": str(nb_path), "script": script.name, "mode": "plain" if plain else "traced",
              "cells": [], "status": "completed", "error": None, "timeout_s": timeout}
    if cov is not None:
        cov.start()
        sys.monitoring.use_tool_id(TOOL, "minilink-trace")
        sys.monitoring.register_callback(TOOL, sys.monitoring.events.PY_START, rec.on_start)
        sys.monitoring.set_events(TOOL, sys.monitoring.events.PY_START)
    t0 = time.perf_counter()
    for i, (src, start) in enumerate(zip(cells, starts)):
        c0 = time.perf_counter()
        status = "ok"
        try:
            tree = ast.parse(src)
            ast.increment_lineno(tree, start - 1)
            exec(compile(tree, script_file, "exec"), ns)
        except ScriptTimeout:
            status = "timeout"
            result["status"] = "timeout"
            result["error"] = {"cell": i, "type": "timeout", "message": f"stopped after {timeout} s"}
        except BaseException as exc:  # noqa: BLE001 - the notebook's own error is the record
            status = "error"
            tb = traceback.format_exception(exc)
            err = {"cell": i, "type": type(exc).__name__, "message": str(exc)[:800],
                   "traceback_tail": "".join(tb)[-2500:]}
            if keep_going:
                result.setdefault("cell_errors", []).append(err)
                result["status"] = "completed with failed cells"
            else:
                result["status"] = "error"
                result["error"] = err
        try:
            plt.close("all")
        except Exception:
            pass
        result["cells"].append({"index": i, "first_line": start,
                                "seconds": round(time.perf_counter() - c0, 3), "status": status})
        if status == "timeout" or (status != "ok" and not keep_going):
            break
    result["wall_s"] = round(time.perf_counter() - t0, 2)
    signal.alarm(0)
    if cov is not None:
        sys.monitoring.set_events(TOOL, 0)
        sys.monitoring.free_tool_id(TOOL)
        cov.stop()
        cov.save()
        result["calls"] = sorted(rec.calls.values(), key=lambda r: (r["line"], r["module"], r["qualname"]))
        result["constructed"] = constructed(rec)
        result["coverage"] = coverage_table(cov)
    return result


def constructed(rec: Recorder) -> list[dict]:
    """Every class under minilink (or a script subclass of one) whose __init__ ran."""
    kinds = []
    try:
        from minilink.core.system import System
    except Exception:  # pragma: no cover
        System = None
    step = []
    for modname, attr in (("minilink.core.discrete.step_system", "StepSystem"),):
        try:
            step.append(getattr(__import__(modname, fromlist=[attr]), attr))
        except Exception:
            pass
    out = []
    for key, info in rec.inits.items():
        cls = rec.classes[key]
        mro = [f"{c.__module__}.{c.__qualname__}" for c in cls.__mro__]
        minilink_base = next((m for m in mro if m.startswith("minilink.")), None)
        is_system = bool(System and issubclass(cls, System))
        is_step = any(issubclass(cls, s) for s in step)
        out.append({
            "class": f"{key[0]}.{key[1]}",
            "minilink_base": minilink_base,
            "system": is_system or is_step,
            "step_system": is_step,
            "count": info["count"],
            "by_script": info["by_script"],
            "script_lines": info["lines"],
        })
    del kinds
    return sorted(out, key=lambda r: r["class"])


def coverage_table(cov) -> dict:
    table = {}
    for path in sorted(Path(MINI).rglob("*.py")):
        try:
            _, stmts, _, missing, _ = cov.analysis2(str(path))
        except Exception:
            continue
        rel = str(path)[len(MINI):]
        mod = "minilink." + rel[:-3].replace(os.sep, ".")
        mod = mod[: -len(".__init__")] if mod.endswith(".__init__") else mod
        table[mod] = [len(stmts) - len(missing), len(stmts)]
    return table


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("notebook")
    ap.add_argument("out")
    ap.add_argument("--plain", action="store_true")
    ap.add_argument("--timeout", type=float, default=1200)
    ap.add_argument("--stub-sb3", action="store_true")
    ap.add_argument("--continue-on-error", action="store_true")
    a = ap.parse_args()
    if a.stub_sb3:
        install_sb3_stub()
    out = Path(a.out).resolve()
    out.parent.mkdir(parents=True, exist_ok=True)
    result = run(Path(a.notebook).resolve(), out, a.plain, a.timeout, a.continue_on_error)
    result["flags"] = {"stub_sb3": a.stub_sb3, "continue_on_error": a.continue_on_error}
    out.write_text(json.dumps(result, indent=1, default=str))
    print(f"{result['status']} {result['wall_s']} s {a.notebook}")


if __name__ == "__main__":
    main()
