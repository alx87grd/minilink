"""Count the lines of Python files two ways: every line (``wc -l``) and code lines (no blank line, comment line or docstring).

Usage: python cleanroom/planners/count_lines.py PATH [PATH ...]  (files or folders)
"""

import ast
import sys
from pathlib import Path


def docstring_lines(tree):
    lines = set()
    for node in ast.walk(tree):
        if isinstance(
            node, (ast.Module, ast.ClassDef, ast.FunctionDef, ast.AsyncFunctionDef)
        ):
            body = node.body
            if (
                body
                and isinstance(body[0], ast.Expr)
                and isinstance(body[0].value, ast.Constant)
                and isinstance(body[0].value.value, str)
            ):
                lines.update(range(body[0].lineno, body[0].end_lineno + 1))
    return lines


def count(path):
    text = path.read_text()
    skip = docstring_lines(ast.parse(text))
    code = 0
    for number, line in enumerate(text.splitlines(), start=1):
        stripped = line.strip()
        if stripped and not stripped.startswith("#") and number not in skip:
            code += 1
    return len(text.splitlines()), code


def files_of(arguments):
    for argument in arguments:
        path = Path(argument)
        if path.is_dir():
            yield from sorted(
                p for p in path.rglob("*.py") if "__pycache__" not in p.parts
            )
        else:
            yield path


if __name__ == "__main__":
    total_all = total_code = 0
    for path in files_of(sys.argv[1:]):
        n_all, n_code = count(path)
        total_all += n_all
        total_code += n_code
        print(f"{n_all:6d} {n_code:6d}  {path}")
    print(f"{total_all:6d} {total_code:6d}  total (all lines, code lines)")
