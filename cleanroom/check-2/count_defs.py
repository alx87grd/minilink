"""Code lines per top-level function or class, by the method of count.py ("code": tokens other
than comments and layout, minus docstring lines). Lines between definitions (imports, constants,
section banners) are reported as "<module level>".

    python cleanroom/check-2/count_defs.py FILE [FILE ...]
"""

import ast
import io
import sys
import tokenize

SKIP = {tokenize.COMMENT, tokenize.NL, tokenize.NEWLINE, tokenize.INDENT, tokenize.DEDENT, tokenize.ENDMARKER}


def code_line_set(source):
    docstrings = set()
    for node in ast.walk(ast.parse(source)):
        if isinstance(node, (ast.Module, ast.ClassDef, ast.FunctionDef, ast.AsyncFunctionDef)):
            first = node.body[0] if node.body else None
            if isinstance(first, ast.Expr) and isinstance(first.value, ast.Constant) and isinstance(first.value.value, str):
                docstrings.update(range(first.lineno, first.end_lineno + 1))
    code = set()
    for token in tokenize.generate_tokens(io.StringIO(source).readline):
        if token.type not in SKIP:
            code.update(range(token.start[0], token.end[0] + 1))
    return code - docstrings


if __name__ == "__main__":
    for path in sys.argv[1:]:
        source = open(path, encoding="utf-8").read()
        code = code_line_set(source)
        used = set()
        print(f"== {path}: {len(code)}")
        for node in ast.parse(source).body:
            if isinstance(node, (ast.ClassDef, ast.FunctionDef, ast.AsyncFunctionDef)):
                start = min([node.lineno] + [d.lineno for d in node.decorator_list])
                span = set(range(start, node.end_lineno + 1))
                used |= span
                print(f"  {len(code & span):5d}  {node.name}")
        print(f"  {len(code - used):5d}  <module level>")
