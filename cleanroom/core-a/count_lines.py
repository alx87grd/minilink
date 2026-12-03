"""Count lines of Python files two ways: physical lines, and code lines (no blank, comment-only or docstring line).

    python cleanroom/core-a/count_lines.py PATH [PATH ...]

A directory counts every ``.py`` under it. One row per file, then the total.
"""

import ast
import io
import os
import sys
import tokenize

###############################################################################
# Public API
###############################################################################


def counts(path):
    """``(physical, code)`` lines of one file."""
    source = open(path, encoding="utf-8").read()
    lines = source.splitlines()

    # Docstring lines: the first string statement of the module and of each class and function
    docstrings = set()
    for node in ast.walk(ast.parse(source)):
        if isinstance(node, (ast.Module, ast.ClassDef, ast.FunctionDef, ast.AsyncFunctionDef)):
            body = node.body
            if body and isinstance(body[0], ast.Expr) and isinstance(body[0].value, ast.Constant) and isinstance(body[0].value.value, str):
                docstrings.update(range(body[0].lineno, body[0].end_lineno + 1))

    # Lines holding a token other than a comment, a newline or an indent
    code = set()
    for token in tokenize.generate_tokens(io.StringIO(source).readline):
        if token.type in (tokenize.COMMENT, tokenize.NL, tokenize.NEWLINE, tokenize.INDENT, tokenize.DEDENT, tokenize.ENDMARKER):
            continue
        code.update(range(token.start[0], token.end[0] + 1))

    return len(lines), len(code - docstrings)


def files_of(paths):
    for path in paths:
        if os.path.isdir(path):
            for root, _, names in sorted(os.walk(path)):
                yield from (os.path.join(root, name) for name in sorted(names) if name.endswith(".py"))
        else:
            yield path


if __name__ == "__main__":
    total = [0, 0]
    for path in files_of(sys.argv[1:]):
        physical, code = counts(path)
        total[0] += physical
        total[1] += code
        print(f"{physical:6d} {code:6d}  {path}")
    print(f"{total[0]:6d} {total[1]:6d}  total")
