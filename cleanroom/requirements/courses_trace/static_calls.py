"""Read a notebook's code and list its minilink calls from the syntax tree alone.

    python static_calls.py NOTEBOOK OUT.json

Used for the notebooks that cannot run here (Stable-Baselines3 is not installed) and as a
cross-check of the traced ones. Approximate by construction: a name is "minilink" when it is
imported from minilink, is a class deriving from one, or is assigned from an expression
rooted in one (a call, an attribute, a subscript, a composition operator); every call,
attribute assignment and composition rooted in such a name is listed with its keywords and
their literal values (the source text when not a literal).
"""

from __future__ import annotations

import ast
import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).parent))
from trace_notebook import notebook_cells  # noqa: E402

OPS = {ast.MatMult: "@", ast.RShift: ">>", ast.Add: "+", ast.Mod: "%"}


def root(node):
    while True:
        if isinstance(node, (ast.Attribute, ast.Subscript)):
            node = node.value
        elif isinstance(node, ast.Call):
            node = node.func
        elif isinstance(node, ast.Starred):
            node = node.value
        else:
            break
    return node.id if isinstance(node, ast.Name) else None


def value_of(node, src):
    try:
        return ast.literal_eval(node)
    except Exception:
        text = ast.get_source_segment(src, node) or ast.unparse(node)
        return {"expr": text[:120]}


def target_names(t):
    if isinstance(t, ast.Name):
        return [t.id]
    if isinstance(t, (ast.Tuple, ast.List)):
        return [n for e in t.elts for n in target_names(e)]
    return []


def rooted(node, tainted):
    if isinstance(node, ast.BinOp) and type(node.op) in OPS:
        return rooted(node.left, tainted) or rooted(node.right, tainted)
    return root(node) in tainted


def analyse(src: str) -> dict:
    tree = ast.parse(src)
    imports, tainted = [], set()
    for node in ast.walk(tree):
        if isinstance(node, ast.ImportFrom) and (node.module or "").startswith("minilink"):
            for a in node.names:
                imports.append({"line": node.lineno, "module": node.module, "name": a.name})
                tainted.add(a.asname or a.name)
        elif isinstance(node, ast.Import):
            for a in node.names:
                if a.name.startswith("minilink"):
                    imports.append({"line": node.lineno, "module": a.name, "name": None})
                    tainted.add((a.asname or a.name).split(".")[0])
    for _ in range(6):
        before = len(tainted)
        for node in ast.walk(tree):
            if isinstance(node, ast.ClassDef) and any(root(b) in tainted for b in node.bases):
                tainted.add(node.name)
            elif isinstance(node, (ast.Assign, ast.AnnAssign)) and node.value is not None:
                if rooted(node.value, tainted):
                    targets = node.targets if isinstance(node, ast.Assign) else [node.target]
                    for t in targets:
                        tainted.update(target_names(t))
        if len(tainted) == before:
            break
    calls, assigns, operators = [], [], []
    subclass_bodies = [n for n in ast.walk(tree) if isinstance(n, ast.ClassDef) and n.name in tainted]
    # Nodes inside a subclass of a minilink class: its self and super() are minilink too
    self_lines = {id(sub) for c in subclass_bodies for sub in ast.walk(c)}
    for node in ast.walk(tree):
        if isinstance(node, ast.Call):
            r = root(node.func)
            if r in tainted or (r in ("self", "super") and id(node) in self_lines):
                calls.append({
                    "line": node.lineno,
                    "callee": ast.unparse(node.func)[:120],
                    "n_args": len(node.args),
                    "keywords": {k.arg: value_of(k.value, src) for k in node.keywords if k.arg},
                })
        elif isinstance(node, ast.Assign):
            for t in node.targets:
                if isinstance(t, (ast.Attribute, ast.Subscript)) and (
                    root(t) in tainted or (root(t) == "self" and id(node) in self_lines)
                ):
                    assigns.append({"line": node.lineno, "target": ast.unparse(t)[:120]})
        elif isinstance(node, ast.BinOp) and type(node.op) in OPS:
            if rooted(node.left, tainted) and rooted(node.right, tainted):
                operators.append({"line": node.lineno, "op": OPS[type(node.op)],
                                  "text": ast.unparse(node)[:120]})
    key = lambda d: d["line"]  # noqa: E731
    return {
        "commented_options": commented_options(src, calls),
        "imports": imports,
        "calls": sorted(calls, key=key),
        "attribute_assignments": sorted(assigns, key=key),
        "operators": sorted(operators, key=key),
    }


def commented_options(src: str, calls: list[dict]) -> list[dict]:
    """Keyword lines commented out inside a minilink call: options the notebook offers."""
    import re

    lines = src.split("\n")
    spans = {}
    for node in ast.walk(ast.parse(src)):
        if isinstance(node, ast.Call):
            spans[node.lineno] = (node.end_lineno, ast.unparse(node.func)[:80])
    pattern = re.compile(r"^\s*#\s*([A-Za-z_]\w*)\s*=\s*([^#]+?),?\s*(#.*)?$")
    out = []
    for c in calls:
        end, func = spans.get(c["line"], (c["line"], c["callee"]))
        for i in range(c["line"], end + 1):
            m = pattern.match(lines[i - 1])
            if m:
                out.append({"line": i, "callee": c["callee"], "keyword": m.group(1),
                            "value": m.group(2).strip()})
    return out


def main():
    nb, out = Path(sys.argv[1]), Path(sys.argv[2])
    cells = notebook_cells(nb)
    src = "\n".join(f"# %% [cell {i}]\n{c}" for i, c in enumerate(cells)) + "\n"
    res = analyse(src)
    res["notebook"] = str(nb)
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(res, indent=1, default=str))
    print(len(res["calls"]), "calls", nb.name)


if __name__ == "__main__":
    main()
