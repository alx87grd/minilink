"""The functions of the core area that no hard-set run executes, from the two inventories' traces.

    python cleanroom/core-a/never_run.py > cleanroom/core-a/never_run.txt

A function counts as run by the hard set when a line of its body (its docstring left out) ran in
one of the 14 examples (examples-tutorials.json, ``executed_lines_hard``) or in one of the traced
course notebooks (courses_trace/executed_lines.json, ``union``). ``[tut]`` marks one only a
tutorial runs; ``[none]`` one nothing in either inventory runs. Sizes are the function's physical
lines, docstring included.
"""

import ast
import json
import os

REQ = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "requirements")
AREA = ("minilink/core", "minilink/blocks", "minilink/dynamics/abstraction")


def parse(spec):
    lines = set()
    for part in filter(None, spec.split(",")):
        a, _, b = part.partition("-")
        lines.update(range(int(a), int(b or a) + 1))
    return lines


if __name__ == "__main__":
    examples = json.load(open(os.path.join(REQ, "examples-tutorials.json")))["modules"]
    courses = json.load(open(os.path.join(REQ, "courses_trace", "executed_lines.json")))["union"]
    totals = {"tut": 0, "none": 0}
    for name, module in sorted(examples.items()):
        path = module["path"]
        if not path.startswith(AREA):
            continue
        hard = parse(module["executed_lines_hard"]) | set(courses.get(name, []))
        every = parse(module["executed_lines_all"]) | hard
        rows = []
        for node in ast.walk(ast.parse(open(path).read())):
            if not isinstance(node, (ast.FunctionDef, ast.AsyncFunctionDef)):
                continue
            body = node.body
            if len(body) > 1 and isinstance(body[0], ast.Expr) and isinstance(body[0].value, ast.Constant):
                body = body[1:]
            lines = set(range(body[0].lineno, node.end_lineno + 1))
            if lines & hard:
                continue
            tag = "tut" if lines & every else "none"
            size = node.end_lineno - node.lineno + 1
            totals[tag] += size
            rows.append(f"   [{tag:4s}] {node.name}@{node.lineno} ({size} lines)")
        if rows:
            print(f"## {path}")
            print("\n".join(rows))
    print(f"# totals, physical lines of functions: tutorials only {totals['tut']}, never run {totals['none']}")
