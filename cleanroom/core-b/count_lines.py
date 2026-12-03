"""Count lines: physical, and code lines (no blank, no comment-only line, no docstring)."""

import ast
import sys
from pathlib import Path


def code_lines(path):
    source = Path(path).read_text()
    lines = source.splitlines()
    doc = set()
    for node in ast.walk(ast.parse(source)):
        if isinstance(node, (ast.Module, ast.ClassDef, ast.FunctionDef, ast.AsyncFunctionDef)):
            body = node.body
            if body and isinstance(body[0], ast.Expr) and isinstance(getattr(body[0], "value", None), ast.Constant) and isinstance(body[0].value.value, str):
                doc.update(range(body[0].lineno, body[0].end_lineno + 1))
    count = 0
    for i, line in enumerate(lines, start=1):
        s = line.strip()
        if not s or s.startswith("#") or i in doc:
            continue
        count += 1
    return len(lines), count


if __name__ == "__main__":
    total_p = total_c = 0
    for arg in sys.argv[1:]:
        files = sorted(Path(arg).rglob("*.py")) if Path(arg).is_dir() else [Path(arg)]
        for f in files:
            p, c = code_lines(f)
            total_p += p
            total_c += c
            print(f"{p:6d} {c:6d}  {f}")
    print(f"{total_p:6d} {total_c:6d}  total")
