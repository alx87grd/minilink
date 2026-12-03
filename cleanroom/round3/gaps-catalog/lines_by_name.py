"""Code lines of every top-level class and function of both catalogs, by check-1's method.

    python cleanroom/round3/gaps-catalog/lines_by_name.py > cleanroom/round3/gaps-catalog/lines_by_name.txt

A line counts when it carries a token other than a comment, a newline or an indent, and
is not a docstring line (check-1's ``count.py``). Each top-level node owns the lines from
its first decorator to its end; what is left over in a module (imports, constants, the
module docstring's neighbours) is the module's own row. The totals per folder equal
``count.py``'s.
"""

import ast
import io
import tokenize
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
FOLDERS = ("minilink/dynamics/catalog", "minilink/graphical/catalog")
SKIP = {
    tokenize.COMMENT,
    tokenize.NL,
    tokenize.NEWLINE,
    tokenize.INDENT,
    tokenize.DEDENT,
    tokenize.ENDMARKER,
}


def code_lines(source):
    tree = ast.parse(source)
    docstrings = set()
    for node in ast.walk(tree):
        if isinstance(node, (ast.Module, ast.ClassDef, ast.FunctionDef, ast.AsyncFunctionDef)):
            first = node.body[0] if node.body else None
            if (
                isinstance(first, ast.Expr)
                and isinstance(first.value, ast.Constant)
                and isinstance(first.value.value, str)
            ):
                docstrings.update(range(first.lineno, first.end_lineno + 1))
    code = set()
    for token in tokenize.generate_tokens(io.StringIO(source).readline):
        if token.type not in SKIP:
            code.update(range(token.start[0], token.end[0] + 1))
    return tree, code - docstrings


def main():
    for folder in FOLDERS:
        total = 0
        print(f"# {folder}\n")
        for path in sorted((ROOT / folder).rglob("*.py")):
            source = path.read_text()
            tree, code = code_lines(source)
            rel = str(path.relative_to(ROOT / folder))
            owned = set()
            rows = []
            for node in tree.body:
                if isinstance(node, (ast.ClassDef, ast.FunctionDef)):
                    start = min([node.lineno] + [d.lineno for d in node.decorator_list])
                    span = set(range(start, node.end_lineno + 1))
                    n = len(code & span)
                    owned |= span
                    kind = "class" if isinstance(node, ast.ClassDef) else "def"
                    base = ""
                    if isinstance(node, ast.ClassDef) and node.bases:
                        base = "(" + ", ".join(ast.unparse(b) for b in node.bases) + ")"
                    rows.append(f"  {kind:5s} {node.name + base:58s} {n:5d}")
            module_own = len(code - owned)
            print(f"{rel:46s} {len(code):5d}   (module level {module_own})")
            print("\n".join(rows))
            total += len(code)
        print(f"\ntotal {folder}: {total}\n")


if __name__ == "__main__":
    main()
