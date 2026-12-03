"""Count a module's lines: physical (wc -l) and code (no blank, comment-only or docstring line)."""

import ast
import io
import sys
import tokenize


def code_lines(path):
    source = open(path).read()
    doc = set()
    for node in ast.walk(ast.parse(source)):
        body = getattr(node, "body", None)
        if isinstance(body, list) and body and isinstance(body[0], ast.Expr) and isinstance(getattr(body[0], "value", None), ast.Constant) and isinstance(body[0].value.value, str):
            doc.update(range(body[0].lineno, body[0].end_lineno + 1))
    lines = set()
    for tok in tokenize.generate_tokens(io.StringIO(source).readline):
        if tok.type in (tokenize.COMMENT, tokenize.NL, tokenize.NEWLINE, tokenize.INDENT, tokenize.DEDENT, tokenize.ENDMARKER):
            continue
        for line in range(tok.start[0], tok.end[0] + 1):
            if line not in doc:
                lines.add(line)
    return len(source.splitlines()), len(lines)


if __name__ == "__main__":
    total = [0, 0]
    for path in sys.argv[1:]:
        physical, code = code_lines(path)
        total[0] += physical
        total[1] += code
        print(f"{physical:6d} {code:6d}  {path}")
    print(f"{total[0]:6d} {total[1]:6d}  total")
