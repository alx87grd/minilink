"""Count the code lines of Python files: non-blank, not a comment, not a docstring.

    python cleanroom/control/count_lines.py FILE_OR_DIR ...

Prints each file's physical lines and its code lines, then the totals.
"""

import ast
import sys
from pathlib import Path


def code_lines(path):
    """The physical and the code lines of one file."""
    source = path.read_text()
    docstrings = set()
    for node in ast.walk(ast.parse(source)):
        scopes = (ast.Module, ast.FunctionDef, ast.AsyncFunctionDef, ast.ClassDef)
        if isinstance(node, scopes) and node.body:
            first = node.body[0]
            if isinstance(first, ast.Expr) and isinstance(
                getattr(first, "value", None), ast.Constant
            ):
                if isinstance(first.value.value, str):
                    docstrings.update(range(first.lineno, first.end_lineno + 1))
    lines = source.splitlines()
    code = sum(
        1
        for i, line in enumerate(lines, 1)
        if line.strip() and not line.strip().startswith("#") and i not in docstrings
    )
    return len(lines), code


def main(paths):
    files = []
    for name in paths:
        p = Path(name)
        files += sorted(p.rglob("*.py")) if p.is_dir() else [p]
    total_physical = total_code = 0
    for f in files:
        physical, code = code_lines(f)
        total_physical += physical
        total_code += code
        print(f"{physical:6d} {code:6d}  {f}")
    print(f"{total_physical:6d} {total_code:6d}  total")


if __name__ == "__main__":
    main(sys.argv[1:])
