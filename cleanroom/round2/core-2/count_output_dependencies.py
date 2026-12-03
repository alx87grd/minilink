"""Item 8: which ``add_output_port`` calls leave ``dependencies`` to its default?

Today the default is ``()`` (the output reads no input); reviewer A's design makes it ``"all"``.
Every call that omits the keyword changes meaning under that proposal. For each, the script
prints the file, the line, and whether the class it sits in is dynamic (a ``DynamicSystem``,
``MechanicalSystem`` or other state-holding base named in the class header): on those, an
``"all"`` default turns a measurement such as a pose into a feedthrough, and a loop closed on
it becomes an algebraic loop.

Run from the worktree root: ``python cleanroom/round2/core-2/count_output_dependencies.py``.
"""

import ast
import pathlib
import sys

ROOTS = [
    pathlib.Path("minilink"),
    pathlib.Path("/home/user/jaxnet/jaxnet"),
    pathlib.Path("/home/user/teaching"),
    pathlib.Path("/home/user/workbench/prototypes"),
]
STATEFUL = ("DynamicSystem", "MechanicalSystem", "Manipulator", "StepSystem", "StateSpaceSystem",
            "GeneralizedMechanicalSystem", "LTISystem", "Integrator")


def calls_in(path):
    try:
        tree = ast.parse(path.read_text())
    except (SyntaxError, UnicodeDecodeError):
        return
    for cls in [n for n in ast.walk(tree) if isinstance(n, ast.ClassDef)]:
        bases = " ".join(ast.unparse(b) for b in cls.bases)
        stateful = any(name in bases for name in STATEFUL)
        for node in ast.walk(cls):
            if isinstance(node, ast.Call) and getattr(node.func, "attr", None) == "add_output_port":
                declared = any(k.arg == "dependencies" for k in node.keywords)
                yield path, node.lineno, cls.name, stateful, declared


rows = []
for root in ROOTS:
    for path in sorted(root.rglob("*.py")):
        if "/log/" in str(path):
            continue
        rows.extend(calls_in(path))

undeclared = [r for r in rows if not r[4]]
on_stateful = [r for r in undeclared if r[3]]
print(f"add_output_port calls inside classes: {len(rows)}")
print(f"  leaving dependencies to the default: {len(undeclared)}")
print(f"  of those, in a state-holding class: {len(on_stateful)}")
for path, line, name, _, _ in on_stateful:
    print(f"    {path}:{line} {name}")
sys.exit(0)
