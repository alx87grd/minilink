"""Count a module's lines two ways: physical lines, and code lines (no blank line, no comment line, no docstring)."""

import ast
import sys
from pathlib import Path


def counts(path):
    """``(physical, code)`` lines of one Python file."""
    source = Path(path).read_text()
    lines = source.splitlines()
    tree = ast.parse(source)

    # The docstrings' lines: module, class and function
    doc_lines = set()
    for node in ast.walk(tree):
        if isinstance(node, (ast.Module, ast.ClassDef, ast.FunctionDef, ast.AsyncFunctionDef)):
            body = node.body
            if body and isinstance(body[0], ast.Expr) and isinstance(body[0].value, ast.Constant):
                if isinstance(body[0].value.value, str):
                    doc_lines.update(range(body[0].lineno, body[0].end_lineno + 1))

    code = sum(
        1
        for i, line in enumerate(lines, start=1)
        if line.strip() and not line.strip().startswith("#") and i not in doc_lines
    )

    return len(lines), code


if __name__ == "__main__":
    total_physical = total_code = 0
    for path in sys.argv[1:]:
        physical, code = counts(path)
        total_physical += physical
        total_code += code
        print(f"{physical:6d} {code:6d}  {path}")
    print(f"{total_physical:6d} {total_code:6d}  total")
