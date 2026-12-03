"""Gather the traced and static records of the course notebooks into courses.json and courses.md.

    python build_courses.py TRACED_DIR PLAIN_DIR STATIC_DIR

Run from the worktree root (minilink is imported from it to read the coverage). Writes
``cleanroom/requirements/courses.json`` and ``cleanroom/requirements/courses.md``.
"""

from __future__ import annotations

import json
import os
import subprocess
import sys
from collections import defaultdict
from pathlib import Path

import coverage

HERE = Path(__file__).resolve().parent
OUT_DIR = HERE.parent
ROOT = Path.cwd().resolve()
MINI = ROOT / "minilink"
TEACHING = Path("/home/user/teaching")

# Parameters whose values are the options a requirement pins
SIMPLE = (str, bool, int, float, type(None))


def module_name(path: Path) -> str:
    rel = path.relative_to(ROOT).with_suffix("")
    mod = ".".join(rel.parts)
    return mod[: -len(".__init__")] if mod.endswith(".__init__") else mod


def package_of(mod: str) -> str:
    parts = mod.split(".")
    if len(parts) <= 2:
        return mod
    # minilink.dynamics.catalog.<family> and minilink.core.compile.evaluators stay one level deeper
    if parts[1] in ("dynamics", "graphical", "planning", "core", "learning", "simulation",
                    "optimization") and len(parts) >= 4:
        return ".".join(parts[:3])
    return ".".join(parts[:2])


def body_lines(path: Path) -> set[int]:
    """The lines inside function bodies: what runs when a function is called, not at import."""
    import ast

    tree = ast.parse(path.read_text())
    out: set[int] = set()
    for node in ast.walk(tree):
        if isinstance(node, (ast.FunctionDef, ast.AsyncFunctionDef, ast.Lambda)):
            body = node.body if isinstance(node.body, list) else [node.body]
            out.update(range(body[0].lineno, node.end_lineno + 1))
    return out


def is_simple(v) -> bool:
    if isinstance(v, SIMPLE):
        return True
    if isinstance(v, list) and len(v) <= 8 and all(isinstance(x, (int, float)) for x in v):
        return True
    return False


def esc(text: str) -> str:
    """A table cell's text with its pipes escaped."""
    return text.replace("|", "\\|")


def fmt(v) -> str:
    if isinstance(v, dict) and "ndarray" in v:
        if "values" in v:
            return f"array{v['values']}"
        return f"array{tuple(v['ndarray'])}"
    if isinstance(v, dict) and "jax_array" in v:
        return f"jax.Array{tuple(v['jax_array'])}"
    if isinstance(v, str) and v.startswith("<") and v.endswith(">"):
        name = v.strip("<>")
        if name.startswith("function "):
            return name.split(".")[-1] + "()"
        return name.split(".")[-1]
    s = json.dumps(v, default=str) if not isinstance(v, str) else repr(v)
    return s if len(s) <= 60 else s[:57] + "..."


def classify(c: dict) -> str:
    cls = c["class"]
    if cls.startswith("__main__."):
        return "script_subclass"
    if not c["system"]:
        return "object"
    if cls.startswith("minilink.dynamics.catalog."):
        return "catalog_plant"
    if cls.startswith("minilink.blocks."):
        return "block"
    if cls.startswith(("minilink.control.", "minilink.estimation.")):
        return "controller_or_observer"
    return "other_system"


def load_notebooks():
    rows = []
    for line in (HERE / "notebooks.txt").read_text().split("\n"):
        if not line.strip():
            continue
        course, path, mode, *flags = line.split()
        rows.append({"course": course, "notebook": path, "mode": mode, "flags": flags})
    # Courses list a notebook once each
    return rows


def git_head(path: Path, *args) -> str:
    return subprocess.run(["git", "-C", str(path), "log", "-1", "--format=%h", *args],
                          capture_output=True, text=True).stdout.strip()


def main():
    traced_dir, plain_dir, static_dir = (Path(a) for a in sys.argv[1:4])
    notebooks = load_notebooks()
    scripts = []
    cov_files = []
    for nb in notebooks:
        name = Path(nb["notebook"]).name
        static = json.loads((static_dir / f"{name}.json").read_text())
        rec = {
            "course": nb["course"],
            "notebook": nb["notebook"] + ".ipynb",
            "mode": "traced" if nb["mode"] == "run" else "static (Stable-Baselines3 not installed)",
            "imports": static["imports"],
            "static": {k: static[k] for k in ("calls", "attribute_assignments", "operators",
                                                   "commented_options")},
        }
        if nb["mode"] == "run" and not (traced_dir / f"{name}.json").exists():
            rec.update({"status": "missing trace", "error": None, "wall_s_traced": None,
                        "wall_s_plain": None, "calls": [], "constructed": [], "coverage": {}})
        elif nb["mode"] == "run":
            t = json.loads((traced_dir / f"{name}.json").read_text())
            p_path = plain_dir / f"{name}.json"
            p = json.loads(p_path.read_text()) if p_path.exists() else None
            rec.update({
                "status": t["status"],
                "error": t["error"],
                "cell_errors": t.get("cell_errors", []),
                "flags": nb["flags"],
                "wall_s_traced": t["wall_s"],
                "wall_s_plain": p["wall_s"] if p else None,
                "status_plain": p["status"] if p else None,
                "n_cells": len(t["cells"]),
                "cells": t["cells"],
                "calls": t["calls"],
                "constructed": t["constructed"],
                "coverage": t["coverage"],
            })
            cov_files.append(str(traced_dir / f"{name}.coverage"))
        else:
            rec.update({"status": "not run", "error": None, "wall_s_traced": None,
                        "wall_s_plain": None, "calls": [], "constructed": [], "coverage": {}})
        scripts.append(rec)

    # Union of the executed lines over the whole set
    combined = Path(traced_dir) / "combined.coverage"
    if combined.exists():
        combined.unlink()
    cov = coverage.Coverage(data_file=str(combined))
    cov.combine(cov_files, keep=True)
    cov.save()
    union = {}
    statements, bodies = {}, {}
    all_modules = sorted(p for p in MINI.rglob("*.py"))
    for path in all_modules:
        _, stmts, _, missing, _ = cov.analysis2(str(path))
        mod = module_name(path)
        statements[mod] = set(stmts)
        bodies[mod] = statements[mod] & body_lines(path)
        executed = statements[mod] - set(missing)
        union[mod] = [len(executed), len(stmts), len(executed & bodies[mod]), len(bodies[mod])]

    # Executed line numbers, the union and per notebook, for reviewers reading a module
    lines = {"union": {}, "per_notebook": {}}
    data_union = cov.get_data()
    for path in all_modules:
        got = data_union.lines(str(path)) or []
        if got:
            lines["union"][module_name(path)] = sorted(got)
    for f in cov_files:
        d = coverage.CoverageData(basename=f)
        d.read()
        per = {}
        for path in all_modules:
            got = d.lines(str(path)) or []
            if got:
                per[module_name(path)] = sorted(got)
        lines["per_notebook"][Path(f).stem] = per
        # The notebook's coverage, now with the function-body split
        script = next(x for x in scripts if Path(x["notebook"]).stem == Path(f).stem)
        script["coverage"] = {
            mod: [len(set(per.get(mod, [])) & statements[mod]), len(statements[mod]),
                  len(set(per.get(mod, [])) & bodies[mod]), len(bodies[mod])]
            for mod in statements
        }
    (HERE / "executed_lines.json").write_text(json.dumps(lines, separators=(",", ":")))

    packages = build_packages(scripts, union)

    meta = {
        "teaching_commit": git_head(TEACHING),
        "minilink_commit": git_head(ROOT, "--", "minilink"),
        "python": sys.version.split()[0],
        "machine": f"{os.cpu_count()} cores, shared with one other agent; traced runs two at a time",
        "method": (
            "Each notebook's code cells written out as one script and executed cell by cell "
            "in one namespace from the notebook's folder (Agg backend, figures closed after "
            "each cell, MINILINK_HEADLESS=1, first error stops the run, 1200 s limit). "
            "Traced run: coverage.py line coverage over minilink/ and a sys.monitoring "
            "PY_START hook that records each call whose caller frame is the script and whose "
            "callee code is under minilink/ (bound arguments summarized; 'explicit' = the "
            "names the call site passes, read from the script's syntax tree; operators and "
            "callbacks have no explicit list). Plain run: the same, untraced, for the wall "
            "time. Static record: the syntax tree alone (names imported from minilink and "
            "what is assigned from them)."
        ),
    }
    data = {"meta": meta, "scripts": scripts, "packages": packages, "union_coverage": union}
    (OUT_DIR / "courses.json").write_text(json.dumps(data, indent=1, default=str))
    (OUT_DIR / "courses.md").write_text(render_md(data))
    print("wrote courses.json and courses.md")


def callee_name(c: dict) -> str:
    return f"{c['module']}.{c['qualname']}"


def build_packages(scripts, union):
    pk = defaultdict(lambda: {"calls": {}, "modules": {}})
    for s in scripts:
        short = Path(s["notebook"]).stem
        for c in s["calls"]:
            name = callee_name(c)
            entry = pk[package_of(c["module"])]["calls"].setdefault(
                name, {"scripts": [], "receivers": [], "passed": {}, "defaults": {}, "count": 0})
            if short not in entry["scripts"]:
                entry["scripts"].append(short)
            r = c["receiver"]
            if r and r not in entry["receivers"]:
                entry["receivers"].append(r)
            entry["count"] += c["count"]
            explicit = set(c["explicit"] or [])
            for argset in c["argsets"]:
                for k, v in argset.items():
                    if not is_simple(v):
                        if k in explicit:
                            v = fmt(v)
                        else:
                            continue
                    bucket = entry["passed"] if k in explicit else entry["defaults"]
                    vals = bucket.setdefault(k, [])
                    if v not in vals and len(vals) < 12:
                        vals.append(v)
    for mod, (ex, st, bex, bst) in union.items():
        pk[package_of(mod)]["modules"][mod] = {
            "executed": ex, "statements": st,
            "body_executed": bex, "body_statements": bst,
            "scripts": sorted(Path(s["notebook"]).stem for s in scripts
                              if s["coverage"].get(mod, [0, 0, 0])[2] > 0),
            "imported_only_by": sorted(Path(s["notebook"]).stem for s in scripts
                                       if s["coverage"].get(mod, [0, 0, 0])[0] > 0
                                       and s["coverage"][mod][2] == 0),
        }
    return dict(sorted(pk.items()))


def render_md(data) -> str:
    meta, scripts, packages = data["meta"], data["scripts"], data["packages"]
    L = []
    w = L.append
    w("# Requirements inventory: the course notebooks")
    w("")
    w("The 20 notebooks on the two course lists of the teaching repository "
      "(`courses/gro501.md`, `courses/gro860.md`), run headless against this worktree's "
      "minilink with tracing on. Facts only: what each notebook calls, with which options, "
      "what it builds and which library lines it executes. The same data for scripts is "
      "[courses.json](courses.json); the tools that produced it are in "
      "[courses_trace/](courses_trace/).")
    w("")
    w(f"- teaching commit `{meta['teaching_commit']}` (`origin/dev-alex`); minilink: this "
      f"worktree, library last changed in `{meta['minilink_commit']}`; Python {meta['python']}; "
      f"{meta['machine']}.")
    w(f"- Method: {meta['method']}")
    w("- python-control (imported by two GRO501 notebooks for their comparison part) was "
      "installed outside the shared environment for these runs only.")
    w("")
    w("## The set at a glance")
    w("")
    w("Wall times are one run each, two notebooks at a time, beside another agent's jobs on "
      "the same four cores: read them as orders of magnitude. No notebook came near the "
      "20-minute limit.")
    w("")
    w("| Course | Notebook | Mode | Ran to the end | Wall time, plain [s] | Traced [s] | "
      "Calls into minilink (sites) | minilink modules whose functions ran |")
    w("| --- | --- | --- | --- | --- | --- | --- | --- |")
    for s in scripts:
        n_exec = sum(1 for v in s["coverage"].values() if v[2] > 0)
        status = s["status"]
        if s.get("error"):
            status += f" (cell {s['error']['cell']}: {s['error']['type']})"
        w(f"| {s['course'].upper()} | `{s['notebook']}` | {s['mode']} | {status} | "
          f"{s.get('wall_s_plain') if s.get('wall_s_plain') is not None else '—'} | "
          f"{s.get('wall_s_traced') if s.get('wall_s_traced') is not None else '—'} | "
          f"{len(s['calls']) if s['mode'] == 'traced' else len(s['static']['calls'])}"
          f"{'' if s['mode'] == 'traced' else ' (static)'} | "
          f"{n_exec if s['mode'] == 'traced' else '—'} |")
    w("")
    w("**Per package, in one table** (details in \"Per library package\" below): the "
      "function-body statements the 17 traced notebooks run, out of the package's, and how "
      "many of its modules have a function that ran.")
    w("")
    w("| Package | Function-body statements run | Modules with a function run | "
      "Modules imported only | Modules never imported |")
    w("| --- | --- | --- | --- | --- |")
    for pkg, info in packages.items():
        mods = info["modules"].values()
        bex = sum(m["body_executed"] for m in mods)
        bst = sum(m["body_statements"] for m in mods)
        ran = sum(1 for m in mods if m["body_executed"] > 0)
        imp = sum(1 for m in mods if m["executed"] > 0 and m["body_executed"] == 0
                  and m["body_statements"] > 0)
        never = sum(1 for m in mods if m["executed"] == 0)
        w(f"| `{pkg}` | {bex}/{bst} | {ran}/{len(info['modules'])} | {imp} | {never} |")
    w("")
    render_options(w, scripts)
    # Plants and blocks across the set
    w("## Catalog plants, blocks and controllers built, across the set")
    w("")
    w("A class counts when its `__init__` ran during the notebook, built by the script or "
      "inside the library; *by script* when the call came from the notebook's code.")
    w("")
    rows = defaultdict(lambda: defaultdict(list))
    for s in scripts:
        for c in s["constructed"]:
            kind = classify(c)
            if kind in ("catalog_plant", "block", "controller_or_observer", "other_system",
                        "script_subclass"):
                rows[kind][c["class"] if kind != "script_subclass" else
                           f"{c['class'][9:]} (from `{c['minilink_base']}`)"].append(
                    (Path(s["notebook"]).stem, c["by_script"] > 0))
                base = c["minilink_base"] or ""
                if kind == "script_subclass" and base.startswith("minilink.dynamics.catalog."):
                    rows["catalog_plant"][f"{base} (subclassed)"].append(
                        (Path(s["notebook"]).stem, True))
    titles = {"catalog_plant": "Catalog plants", "block": "Blocks",
              "controller_or_observer": "Controllers and observers",
              "other_system": "Other systems (diagrams, policies, wrappers)",
              "script_subclass": "Systems the notebooks write themselves"}
    for kind in titles:
        w(f"**{titles[kind]}**")
        w("")
        w("| Class | Notebooks (by script ✓) |")
        w("| --- | --- |")
        for cls in sorted(rows[kind]):
            nbs = ", ".join(f"{n}{' ✓' if b else ''}" for n, b in rows[kind][cls])
            w(f"| `{cls}` | {nbs} |")
        w("")
    w("**Other minilink objects built** (not systems: costs, sets, planners, simulators, "
      "solver backends, transcriptions, optimizers, renderers, drawing primitives)")
    w("")
    w("| Class | Notebooks |")
    w("| --- | --- |")
    objs = defaultdict(list)
    for s in scripts:
        for c in s["constructed"]:
            if classify(c) == "object" and c["class"].startswith("minilink."):
                objs[c["class"]].append(Path(s["notebook"]).stem)
    for cls in sorted(objs):
        w(f"| `{cls}` | {', '.join(objs[cls])} |")
    w("")
    # Static-only plants for SB3 notebooks
    w("Static notebooks (not run): the plants and blocks their code names are in their "
      "own sections below.")
    w("")
    w("## Per library package")
    w("")
    w("For each package: the public calls the set makes into it (callee as defined, the "
      "notebooks, the argument values passed explicitly, and the values the defaults took "
      "for option-like parameters), then its modules with the lines the whole set executes "
      "(union over the 17 traced notebooks), counted twice: the lines inside function bodies "
      "(what runs when the library is used) and all lines (import-time definitions included). "
      "A module whose functions never ran is listed as imported only, or never executed. The "
      "three static notebooks add no coverage.")
    w("")
    for pkg, info in packages.items():
        render_package(w, pkg, info)
    w("## Per notebook")
    w("")
    for s in scripts:
        render_script(w, s)
    return "\n".join(L) + "\n"


def render_options(w, scripts):
    """Every string-valued argument the set's calls took: option names, their values, where."""
    table = defaultdict(lambda: defaultdict(set))
    for s in scripts:
        short = Path(s["notebook"]).stem
        for c in s["calls"]:
            explicit = set(c["explicit"] or [])
            callee = c["qualname"].replace(".__init__", "")
            for argset in c["argsets"]:
                for k, v in argset.items():
                    if isinstance(v, str) and not v.startswith("<") and v not in (
                        "inf", "-inf", "nan"
                    ):
                        how = "passed" if k in explicit else "default"
                        table[k][(v, how)].add(f"{callee} ({short})")
    w("## String options the set's calls took")
    w("")
    w("Every argument of a string value at a call from a notebook into minilink, with whether "
      "the notebook passed it or the default supplied it, and the callee with the notebook. "
      "Port names and labels are included as they come.")
    w("")
    w("| Parameter | Value | How | Callee (notebook) |")
    w("| --- | --- | --- | --- |")
    for k in sorted(table):
        for (v, how), where in sorted(table[k].items()):
            places = sorted(where)
            more = f" … and {len(places) - 8} more" if len(places) > 8 else ""
            w(f"| `{k}` | `{esc(v)}` | {how} | {esc(', '.join(places[:8]))}{more} |")
    w("")


def render_script(w, s):
    name = s["notebook"]
    w(f"### `{name}` ({s['course'].upper()})")
    w("")
    if s["mode"].startswith("static"):
        w(f"**{s['mode']}.** The minilink calls below are read from the code, not run.")
    elif s["status"] == "missing trace":
        w("**No trace yet.**")
    else:
        ended = {"completed": "yes", "completed with failed cells": "yes, with failed cells"}
        line = f"Ran to the end: **{ended.get(s['status'], 'no')}**"
        if s.get("error"):
            line += f" (stopped in cell {s['error']['cell']}: {s['error']['type']}: " \
                    f"{s['error']['message'][:200]})"
        line += f". Wall time {s.get('wall_s_plain')} s plain, {s['wall_s_traced']} s traced; " \
                f"{s['n_cells']} code cells."
        w(line)
        if s.get("cell_errors"):
            w("")
            w(f"Run with `{' '.join(s['flags'])}`: a stand-in `stable_baselines3` whose classes "
              "raise when built, every cell run. Cells that failed (not run here): " + "; ".join(
                  f"cell {e['cell']} ({e['type']}: {e['message'][:90]})" for e in s["cell_errors"]) + ".")
    w("")
    imports = ", ".join(sorted({f"{i['module']}.{i['name']}" if i["name"] else i["module"]
                                for i in s["imports"]}))
    w(f"Imports: {imports or 'none from minilink'}.")
    w("")
    if s["static"]["commented_options"]:
        w("Options offered in comments (not run): " + "; ".join(
            f"line {o['line']} `{o['callee']}({o['keyword']}={o['value']})`"
            for o in s["static"]["commented_options"]) + ".")
        w("")
    if s["calls"]:
        w("| Line | Callee | Receiver | Calls | Passed explicitly | Call site |")
        w("| --- | --- | --- | --- | --- | --- |")
        for c in s["calls"]:
            explicit = c["explicit"]
            if explicit is None:
                passed = f"({c['site']['kind']})"
            else:
                vals = []
                for k in explicit:
                    v = next((a[k] for a in c["argsets"] if k in a), None)
                    if v is None and k not in (c["argsets"][0] if c["argsets"] else {}):
                        # a **kwargs entry: the dict-valued argument that holds the name
                        v = next((d[k] for a in c["argsets"] for d in a.values()
                                  if isinstance(d, dict) and k in d), None)
                    vals.append(f"{k}={fmt(v)}")
                    if len(c["argsets"]) > 1:
                        distinct = []
                        for a in c["argsets"]:
                            if k in a and a[k] not in distinct:
                                distinct.append(a[k])
                        if len(distinct) > 1:
                            arrays = [d for d in distinct if isinstance(d, dict) and "ndarray" in d]
                            if arrays:
                                vals[-1] = f"{k}=array{tuple(arrays[0]['ndarray'])} (varies)"
                            else:
                                vals[-1] = f"{k}∈{{{', '.join(fmt(d) for d in distinct)}}}"
                passed = ", ".join(vals) or "—"
            rec = (c["receiver"] or "").split(".")[-1]
            site = (c["site"]["text"] or "").replace("\n", " ").replace("|", "\\|")
            if len(site) > 70:
                site = site[:67] + "..."
            w(f"| {c['line']} | `{c['module']}.{c['qualname']}` | {rec} | {c['count']} | "
              f"{esc(passed)} | `{site}` |" if site else
              f"| {c['line']} | `{c['module']}.{c['qualname']}` | {rec} | {c['count']} | "
              f"{esc(passed)} | |")
        w("")
    else:
        st = s["static"]
        if st["calls"]:
            w("| Line | Call (static) | Positional | Keywords |")
            w("| --- | --- | --- | --- |")
            for c in st["calls"]:
                kws = ", ".join(f"{k}={fmt(v['expr']) if isinstance(v, dict) and 'expr' in v else fmt(v)}"
                                for k, v in c["keywords"].items())
                w(f"| {c['line']} | `{c['callee']}` | {c['n_args']} | {esc(kws)} |")
            w("")
        if st["operators"]:
            w("Composition (static): " + "; ".join(f"line {o['line']} `{o['text']}`"
                                                   for o in st["operators"]) + ".")
            w("")
        if st["attribute_assignments"]:
            w("Attributes set on minilink objects (static): " + ", ".join(
                sorted({f"`{a['target']}`" for a in st["attribute_assignments"]})) + ".")
            w("")
    if s["constructed"]:
        built = defaultdict(list)
        for c in s["constructed"]:
            kind = classify(c)
            if kind != "object":
                label = c["class"].split(".")[-1]
                if kind == "script_subclass":
                    label += f" ← {c['minilink_base'].split('.')[-1]}"
                built[kind].append(f"{label}{'' if c['by_script'] else ' (library)'} ×{c['count']}")
        parts = [f"{k.replace('_', ' ')}: {', '.join(v)}" for k, v in built.items()]
        w("Systems built: " + "; ".join(parts) + ".")
        w("")
        machinery = defaultdict(list)
        for c in s["constructed"]:
            if classify(c) == "object" and c["class"].startswith("minilink."):
                pkg = package_of(c["class"].rsplit(".", 1)[0])
                machinery[pkg[9:]].append(f"{c['class'].split('.')[-1]} ×{c['count']}")
        w("Other minilink objects built (the machinery that ran: solvers, renderers, "
          "transcriptions, evaluators, ...): " + "; ".join(
              f"`{k}`: {', '.join(v)}" for k, v in sorted(machinery.items())) + ".")
        w("")
    if s["static"]["attribute_assignments"] and s["calls"]:
        w("Attributes set on minilink objects (static): " + ", ".join(
            sorted({f"`{a['target']}`" for a in s["static"]["attribute_assignments"]})) + ".")
        w("")
    if s["coverage"]:
        mods = sorted((m, v) for m, v in s["coverage"].items() if v[2] > 0)
        imported = sorted(m for m, v in s["coverage"].items() if v[0] > 0 and v[2] == 0)
        w(f"<details><summary>Modules whose functions ran: {len(mods)} "
          f"({sum(v[2] for _, v in mods)} function-body lines); imported only: "
          f"{len(imported)}</summary>")
        w("")
        w("Function-body lines executed / function-body statements: " + ", ".join(
            f"`{m[9:] or 'minilink'}` {v[2]}/{v[3]}" for m, v in mods) + ".")
        w("")
        w("Imported only (no function ran): " + (", ".join(
            f"`{m[9:] or 'minilink'}`" for m in imported) or "none") + ".")
        w("")
        w("</details>")
        w("")


def render_package(w, pkg, info):
    mods = info["modules"]
    bex = sum(m["body_executed"] for m in mods.values())
    bst = sum(m["body_statements"] for m in mods.values())
    ex = sum(m["executed"] for m in mods.values())
    st = sum(m["statements"] for m in mods.values())
    w(f"### `{pkg}` — {bex}/{bst} function-body statements run by the set ({ex}/{st} with "
      "import-time lines)")
    w("")
    if info["calls"]:
        w("| Callee | Notebooks | Passed explicitly | Defaults taken (options) |")
        w("| --- | --- | --- | --- |")
        for name, e in sorted(info["calls"].items()):
            passed = "; ".join(f"{k}: {', '.join(fmt(v) for v in vals)}"
                               for k, vals in e["passed"].items())
            dflt = "; ".join(f"{k}: {', '.join(fmt(v) for v in vals)}"
                             for k, vals in e["defaults"].items()
                             if k not in e["passed"] and any(isinstance(v, (str, bool)) for v in vals))
            w(f"| `{name[len(pkg) + 1:] if name.startswith(pkg + '.') else name}` | "
              f"{', '.join(e['scripts'])} | {esc(passed) or '—'} | "
              f"{esc(dflt) or '—'} |")
        w("")
    w("| Module | Function-body lines run / statements | All lines run / statements | "
      "Notebooks that run its functions |")
    w("| --- | --- | --- | --- |")
    never, imported_only = [], []
    for mod, m in sorted(mods.items()):
        if m["executed"] == 0:
            never.append(mod)
            continue
        if m["body_executed"] == 0 and m["body_statements"] > 0:
            imported_only.append(mod)
            continue
        w(f"| `{mod}` | {m['body_executed']}/{m['body_statements']} | "
          f"{m['executed']}/{m['statements']} | {', '.join(m['scripts']) or '(no functions)'} |")
    w("")
    if imported_only:
        w("Imported by the set, no function of it run: " + ", ".join(
            f"`{m}` ({m_['body_statements']} body statements)"
            for m, m_ in ((m, mods[m]) for m in imported_only)) + ".")
        w("")
    if never:
        w("Never executed by the set (not even imported): " + ", ".join(
            f"`{m}` ({mods[m]['statements']} statements)" for m in never) + ".")
        w("")


if __name__ == "__main__":
    main()
