"""Audit every equation path of the catalog plants against the textbook form (RULES §5).

    python cleanroom/round3/gaps-catalog/audit_textbook.py > cleanroom/round3/gaps-catalog/audit_textbook.txt

The drawing hooks (``get_kinematic_geometry``, ``get_dynamic_geometry``) are left out:
drawing code is judged on robustness, not on the textbook form. An equation path here is a method of a catalog class, or a module function, whose
signature takes ``params`` (the one-signature methods ``f``, ``h``, ``tf``, the
mechanical hooks ``H``, ``C``, ``g``, ``d``, ``B``, the port computes, the parts'
laws), plus every module-level function under a plant module that computes with
``xp``. Each is read by the AST and checked for the mechanical part of the rules:

- bind: reads ``params[...]`` but its first statement is not
  ``params = self.params if params is None else params`` (5.2, 5.3 block 1);
- xp: uses ``xp.`` but does not bind ``xp = array_module(...)`` right after (5.2);
- self: a math line (an assignment after the bindings) reads a field ``self.<name>``
  (5.3, "no ``self.`` in math lines"); a one-statement delegation is not math;
- selfcall: a math line calls one of the model's own hooks (``self.H(q, params)``), the
  textbook's ``H(q)``; reported apart, as a pointer, not a fault;
- packed: one line unpacks several parameters (``m, l = params["m"], params["l"]``) (5.3);
- return: the ``return`` line holds an equation or an array (5.3 block 6); a
  one-statement delegation, a name, a tuple of names and a dict literal pass;
- hint: a type hint in the signature (5.1);
- np: an ``np.<function>(`` call inside the path, which does not trace (5.2, 5.17);
- if: a Python ``if`` on a value inside the path, other than the ``params``
  binding (5.15, the catalog's JAX paths are branchless);
- nocomment: a path with three or more math lines and no comment at all (5.22 asks a
  comment only where the code cannot write the textbook form, so this is a pointer to
  read, not a fault).

The script also prints, per file, the share of equation paths with no mechanical fault.
"""

import ast
import io
import tokenize
from collections import Counter, defaultdict
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
PLANTS = ROOT / "minilink/dynamics/catalog"
RULES = ("bind", "xp", "self", "packed", "return", "hint", "np", "if", "nocomment", "selfcall")
DRAWING = ("get_dynamic_geometry", "get_kinematic_geometry")


def comment_lines(source):
    out = set()
    for tok in tokenize.generate_tokens(io.StringIO(source).readline):
        if tok.type == tokenize.COMMENT:
            out.add(tok.start[0])
    return out


def is_params_binding(stmt):
    return (
        isinstance(stmt, ast.Assign)
        and len(stmt.targets) == 1
        and isinstance(stmt.targets[0], ast.Name)
        and stmt.targets[0].id == "params"
        and isinstance(stmt.value, ast.IfExp)
    )


def is_xp_binding(stmt):
    return (
        isinstance(stmt, ast.Assign)
        and isinstance(stmt.targets[0], ast.Name)
        and stmt.targets[0].id == "xp"
    )


def is_docstring(stmt):
    return isinstance(stmt, ast.Expr) and isinstance(getattr(stmt, "value", None), ast.Constant)


def is_name_like(node):
    if isinstance(node, (ast.Name, ast.Constant, ast.Dict)):
        return True
    if isinstance(node, ast.Tuple):
        return all(isinstance(e, (ast.Name, ast.Constant)) for e in node.elts)
    return False


def is_packed(stmt):
    if not isinstance(stmt, ast.Assign) or not isinstance(stmt.value, ast.Tuple):
        return False
    subs = [e for e in stmt.value.elts if isinstance(e, ast.Subscript)]
    return len(subs) >= 2 and all(
        isinstance(s.value, ast.Name) and s.value.id == "params" for s in subs
    )


def uses(node, text):
    return text in ast.unparse(node)


def audit_function(fn, comments):
    """``(faults, math_lines)``: the rules this path breaks."""
    args = [a.arg for a in fn.args.args + fn.args.kwonlyargs]
    body = [s for s in fn.body if not is_docstring(s)]
    faults = set()
    if not body:
        return faults, 0

    src = ast.unparse(fn)
    rest = list(body)
    if "params[" in src or "params.get(" in src:
        if not is_params_binding(rest[0]) and "params" in args:
            faults.add("bind")
    if rest and is_params_binding(rest[0]):
        rest = rest[1:]
    if "xp." in src:
        if not rest or not is_xp_binding(rest[0]):
            faults.add("xp")
    if rest and is_xp_binding(rest[0]):
        rest = rest[1:]

    delegation = len(body) == 1 and isinstance(body[0], ast.Return)
    math = [s for s in rest if isinstance(s, (ast.Assign, ast.AugAssign, ast.AnnAssign))]
    for s in math:
        for node in ast.walk(s):
            if isinstance(node, ast.Attribute) and isinstance(node.value, ast.Name):
                if node.value.id == "self":
                    called = any(
                        isinstance(c, ast.Call) and c.func is node for c in ast.walk(s)
                    )
                    faults.add("selfcall" if called else "self")
        if is_packed(s):
            faults.add("packed")
    for node in ast.walk(fn):
        if isinstance(node, ast.Return) and node.value is not None:
            if not is_name_like(node.value) and not delegation:
                faults.add("return")
        if isinstance(node, ast.If):
            test = ast.unparse(node.test)
            if "params is None" not in test:
                faults.add("if")
        if isinstance(node, ast.Call) and isinstance(node.func, ast.Attribute):
            if isinstance(node.func.value, ast.Name) and node.func.value.id == "np":
                faults.add("np")
    if fn.returns is not None or any(a.annotation is not None for a in fn.args.args):
        faults.add("hint")
    span = set(range(fn.lineno, fn.end_lineno + 1))
    if len(math) >= 3 and not (span & comments):
        faults.add("nocomment")
    return faults, len(math)


def equation_paths(tree):
    """``[(owner, function)]``: the methods taking ``params`` and the xp module functions."""
    out = []
    for node in tree.body:
        if isinstance(node, ast.ClassDef):
            for item in node.body:
                if isinstance(item, ast.FunctionDef) and item.name not in ("__init__", *DRAWING):
                    args = [a.arg for a in item.args.args + item.args.kwonlyargs]
                    decorated = any(
                        isinstance(d, ast.Name) and d.id == "property" for d in item.decorator_list
                    )
                    if "params" in args and not decorated:
                        out.append((node.name, item))
        elif isinstance(node, ast.FunctionDef):
            if "xp" in ast.unparse(node) or "params" in [a.arg for a in node.args.args]:
                out.append(("<module>", node))
    return out


def main():
    totals = Counter()
    per_file = {}
    lines = []
    for path in sorted(PLANTS.rglob("*.py")):
        if path.name == "__init__.py":
            continue
        source = path.read_text()
        tree = ast.parse(source)
        comments = comment_lines(source)
        rel = str(path.relative_to(PLANTS))
        clean = 0
        counts = Counter()
        paths = equation_paths(tree)
        for owner, fn in paths:
            faults, _ = audit_function(fn, comments)
            counts.update(faults)
            hard = faults - {"nocomment", "selfcall"}
            if not hard:
                clean += 1
            if faults:
                lines.append(f"{rel}:{fn.lineno} {owner}.{fn.name}: {', '.join(sorted(faults))}")
        per_file[rel] = (len(paths), clean, counts)
        totals.update(counts)
        totals["paths"] += len(paths)
        totals["clean"] += clean

    print("# Per file: equation paths, those with no mechanical fault, and the faults\n")
    print(f"{'file':40s} {'paths':>5s} {'clean':>5s} " + " ".join(f"{r:>9s}" for r in RULES))
    for rel, (n, clean, counts) in per_file.items():
        print(f"{rel:40s} {n:5d} {clean:5d} " + " ".join(f"{counts[r]:9d}" for r in RULES))
    n, clean = totals["paths"], totals["clean"]
    print(f"{'all':40s} {n:5d} {clean:5d} " + " ".join(f"{totals[r]:9d}" for r in RULES))
    print(f"\nclean share: {clean}/{n} = {clean / n:.0%}")
    print("\n# Every path with a fault (nocomment is a pointer to read, not a fault)\n")
    by_rule = defaultdict(int)
    for line in lines:
        print(line)
        for r in line.split(": ", 1)[1].split(", "):
            by_rule[r] += 1


if __name__ == "__main__":
    main()
