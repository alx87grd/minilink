"""Recount lines with one stated method (copied from check-1, unchanged), applied to every side of every claim.

    python cleanroom/check-2/count.py LABEL=PATH[,PATH...] [LABEL=...]

Each path is a file or a directory (every ``.py`` under it, ``__pycache__`` skipped).

Three numbers per set:

- physical: ``len(source.splitlines())`` (what ``wc -l`` shows, give or take a last newline);
- code (the method of this check): the lines that carry a token other than a comment, a
  newline or an indent, minus the lines of the docstring of the module and of each class
  and function (a multi-line expression counts each line it spans);
- strip: the lines that are not blank, do not start with ``#`` and are not docstring
  lines (the method core-b and simulation used), shown so the two methods can be compared.
"""

import ast
import io
import os
import sys
import tokenize

SKIP = {tokenize.COMMENT, tokenize.NL, tokenize.NEWLINE, tokenize.INDENT, tokenize.DEDENT, tokenize.ENDMARKER}


def counts(path):
    """``(physical, code, strip)`` lines of one file."""
    source = open(path, encoding="utf-8").read()
    lines = source.splitlines()

    docstrings = set()
    for node in ast.walk(ast.parse(source)):
        if isinstance(node, (ast.Module, ast.ClassDef, ast.FunctionDef, ast.AsyncFunctionDef)):
            body = node.body
            first = body[0] if body else None
            if isinstance(first, ast.Expr) and isinstance(first.value, ast.Constant) and isinstance(first.value.value, str):
                docstrings.update(range(first.lineno, first.end_lineno + 1))

    code = set()
    for token in tokenize.generate_tokens(io.StringIO(source).readline):
        if token.type not in SKIP:
            code.update(range(token.start[0], token.end[0] + 1))

    strip = sum(
        1 for i, line in enumerate(lines, start=1)
        if line.strip() and not line.strip().startswith("#") and i not in docstrings
    )
    return len(lines), len(code - docstrings), strip


def files_of(path):
    if os.path.isdir(path):
        for root, dirs, names in os.walk(path):
            dirs[:] = sorted(d for d in dirs if d != "__pycache__")
            yield from (os.path.join(root, n) for n in sorted(names) if n.endswith(".py"))
    elif os.path.exists(path):
        yield path
    else:
        raise FileNotFoundError(path)


def count_set(paths):
    total = [0, 0, 0]
    seen = set()
    for path in paths:
        for f in files_of(path):
            if f in seen:
                continue
            seen.add(f)
            for i, n in enumerate(counts(f)):
                total[i] += n
    return total, len(seen)


if __name__ == "__main__":
    print(f"{'set':48s} {'files':>5s} {'physical':>9s} {'code':>7s} {'strip':>7s}")
    for arg in sys.argv[1:]:
        label, _, rest = arg.partition("=")
        (physical, code, strip), n = count_set(rest.split(","))
        print(f"{label:48s} {n:5d} {physical:9d} {code:7d} {strip:7d}")
