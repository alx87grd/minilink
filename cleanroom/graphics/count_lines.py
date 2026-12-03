"""Count lines the way the report does: raw (wc -l) and code (no blank, comment or docstring line).

    python cleanroom/graphics/count_lines.py minilink/graphical cleanroom/graphics/prototype
"""

import ast
import io
import sys
import tokenize
from pathlib import Path


def code_lines(text):
    """Lines holding code: not blank, not only a comment, not inside a docstring."""
    doc = set()
    for node in ast.walk(ast.parse(text)):
        body = getattr(node, "body", None)
        if isinstance(body, list) and body and isinstance(body[0], ast.Expr):
            value = body[0].value
            if isinstance(value, ast.Constant) and isinstance(value.value, str):
                doc.update(range(body[0].lineno, body[0].end_lineno + 1))
    lines = set()
    for tok in tokenize.generate_tokens(io.StringIO(text).readline):
        if tok.type in (tokenize.COMMENT, tokenize.NL, tokenize.NEWLINE, tokenize.INDENT,
                        tokenize.DEDENT, tokenize.ENDMARKER):
            continue
        lines.update(range(tok.start[0], tok.end[0] + 1))
    return len(lines - doc)


def count(path):
    files = [path] if path.is_file() else sorted(path.rglob("*.py"))
    rows = []
    for f in files:
        text = f.read_text()
        rows.append((str(f), text.count("\n"), code_lines(text)))
    return rows


if __name__ == "__main__":
    for arg in sys.argv[1:]:
        rows = count(Path(arg))
        for name, raw, code in rows:
            print(f"{raw:6d} {code:6d}  {name}")
        print(f"{sum(r[1] for r in rows):6d} {sum(r[2] for r in rows):6d}  TOTAL {arg}\n")
