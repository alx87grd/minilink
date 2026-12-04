"""A mechanical RULES §5 count over the integrated package and the today modules it replaces.

    python cleanroom/round3/readability/audit_form.py > cleanroom/round3/readability/audit_form.txt

Not blind, and not a readability score: it counts the faults a reader trips on that a
machine can see, per 100 code lines, to tell style faults (a formatter or a pass fixes
them) from design ones (the blind pairs judge those):

- long: a physical line over 88 columns (ruff format's width in this repository);
- packed: one statement binds several names from several values (``a, b = x, y``) (5.3 block 2);
- return_eq: a ``return`` of an equation (an operator, a comparison, a conditional, an
  ``xp.``/``np.``/``jnp.`` array call) (5.3 block 6);
- lazy_bare: an import inside a function with no comment on the line above (5.27);
- underscore: a function or method named with a leading underscore (5.8);
- lambda: a ``lambda`` (5.13, familiar patterns first; a pointer, not a fault);
- no_doc: a public function or method of five or more statements with no docstring;
- comments: comment lines per 100 code lines (a density, not a fault).
"""

import ast
import io
import sys
import tokenize
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / "cleanroom/check-1"))
from count import counts  # noqa: E402  check-1's counter

T = "minilink/"
TODAY = {
    "core": [T + "core/system.py", T + "core/diagram.py", T + "core/compile", T + "core/discrete",
             T + "dynamics/abstraction/state_space.py"],
    "simulation": [T + "simulation/simulator.py", T + "simulation/realtime", T + "simulation/solvers",
                   T + "simulation/input_coercion.py", T + "simulation/time_grid.py"],
    "judge": [T + "planning/evaluator.py"],
    "planners": [T + "planning/dynamic_programming", T + "planning/search/rrt.py",
                 T + "planning/search/extenders.py", T + "planning/trajectory_optimization/path_integral.py",
                 T + "planning/trajectory_optimization/mpc/viz.py"],
    "trajopt": [T + "planning/trajectory_optimization/" + name + ".py" for name in
                ("planner", "compiled", "direct_collocation", "multiple_shooting", "shooting", "transcription")]
    + [T + "optimization"],
    "control": [T + "control/siso.py", T + "control/state.py", T + "control/design.py"],
    "graphics": [T + "graphical"],
}
P = "cleanroom/integrated/integrated/"
PROPOSAL = {
    "core": [P + "core"],
    "simulation": [P + "simulation"],
    "judge": [P + "judge.py"],
    "planners": [P + "planning/value_iteration.py", P + "planning/lqr_planner.py", P + "planning/rrt.py",
                 P + "planning/path_integral.py", P + "planning/mpc_viz.py"],
    "trajopt": [P + "planning/trajopt.py", P + "optimization"],
    "control": [P + "control"],
    "graphics": [P + "graphics"],
}


def files_of(paths, area):
    out = []
    for p in paths:
        p = ROOT / p
        found = sorted(p.rglob("*.py")) if p.is_dir() else [p]
        for f in found:
            rel = str(f.relative_to(ROOT))
            if "graphical/catalog" in rel:
                continue
            out.append(f)
    return out


def array_call(node):
    return (isinstance(node, ast.Call) and isinstance(node.func, ast.Attribute)
            and isinstance(node.func.value, ast.Name) and node.func.value.id in ("xp", "np", "jnp"))


def audit(path):
    source = path.read_text()
    tree = ast.parse(source)
    lines = source.splitlines()
    comments = sum(1 for tok in tokenize.generate_tokens(io.StringIO(source).readline)
                   if tok.type == tokenize.COMMENT)
    c = dict(long=sum(len(line) > 88 for line in lines), packed=0, return_eq=0, lazy_bare=0,
             underscore=0, **{"lambda": 0}, no_doc=0, comments=comments)
    for node in ast.walk(tree):
        if isinstance(node, (ast.FunctionDef, ast.AsyncFunctionDef)):
            if node.name.startswith("_") and not node.name.startswith("__"):
                c["underscore"] += 1
            body = node.body
            has_doc = bool(body) and isinstance(body[0], ast.Expr) and isinstance(
                getattr(body[0], "value", None), ast.Constant) and isinstance(body[0].value.value, str)
            n_statements = sum(isinstance(n, ast.stmt) for n in ast.walk(node)) - 1
            if not node.name.startswith("_") and not has_doc and n_statements >= 5:
                c["no_doc"] += 1
            for sub in ast.walk(node):
                if isinstance(sub, (ast.Import, ast.ImportFrom)) and sub is not node:
                    above = lines[sub.lineno - 2].strip() if sub.lineno >= 2 else ""
                    if not above.startswith("#"):
                        c["lazy_bare"] += 1
        if isinstance(node, ast.Assign) and len(node.targets) == 1 and isinstance(node.targets[0], ast.Tuple) \
                and isinstance(node.value, ast.Tuple) and len(node.value.elts) >= 2:
            c["packed"] += 1
        if isinstance(node, ast.Return) and node.value is not None:
            v = node.value
            if isinstance(v, (ast.BinOp, ast.UnaryOp, ast.Compare, ast.BoolOp, ast.IfExp)) or array_call(v):
                c["return_eq"] += 1
        if isinstance(node, ast.Lambda):
            c["lambda"] += 1
    return c


def main():
    keys = ("long", "packed", "return_eq", "lazy_bare", "underscore", "lambda", "no_doc", "comments")
    print("area\tside\tfiles\tcode_lines\t" + "\t".join(f"{k}/100" for k in keys))
    grand = {}
    for area in TODAY:
        for side, table in (("today", TODAY), ("proposal", PROPOSAL)):
            files = files_of(table[area], area)
            total = dict.fromkeys(keys, 0)
            n_code = 0
            for f in files:
                n_code += counts(f)[1]
                for k, v in audit(f).items():
                    total[k] += v
            g = grand.setdefault(side, [0, dict.fromkeys(keys, 0)])
            g[0] += n_code
            for k in keys:
                g[1][k] += total[k]
            print(f"{area}\t{side}\t{len(files)}\t{n_code}\t"
                  + "\t".join(f"{100 * total[k] / max(n_code, 1):.1f}" for k in keys))
    for side, (n_code, total) in grand.items():
        print(f"ALL\t{side}\t-\t{n_code}\t" + "\t".join(f"{100 * total[k] / max(n_code, 1):.1f}" for k in keys))


if __name__ == "__main__":
    main()
