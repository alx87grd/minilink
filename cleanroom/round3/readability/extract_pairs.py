"""Copy each pair's two bodies unlabeled; the order shown is fixed before reading them.

Rule, stated before any body was read: for each pair, take the SHA-256 of each side's
extracted text (UTF-8); the side whose hex digest sorts first alphabetically is shown as A,
the other as B. The key (which side is which) goes to sealed/key.json, read only after the
scores are committed.
"""

import ast
import hashlib
import json
import sys
import textwrap
from pathlib import Path

from pairs_spec import PAIRS

ROOT = Path(sys.argv[1])
OUT = Path(__file__).parent


def find(tree, qualname):
    parts = qualname.split(".")
    nodes = [tree]
    for part in parts:
        found = []
        for parent in nodes:
            for node in ast.walk(parent) if part == "*" else ast.iter_child_nodes(parent):
                if part == "*" and isinstance(node, ast.ClassDef):
                    found.append(node)
                elif getattr(node, "name", None) == part:
                    found.append(node)
        nodes = found
    if len(nodes) != 1:
        raise LookupError(f"{qualname}: {len(nodes)} matches")
    return nodes[0]


def body_of(path, qualname):
    source = (ROOT / path).read_text()
    node = find(ast.parse(source), qualname)
    lines = source.splitlines()
    start = min([d.lineno for d in getattr(node, "decorator_list", [])] + [node.lineno])
    return textwrap.dedent("\n".join(lines[start - 1 : node.end_lineno]))


def side_text(pieces):
    return "\n\n\n".join(body_of(path, q) for path, q in pieces) + "\n"


key = {}
for i, (name, today, proposal) in enumerate(PAIRS, start=1):
    texts = {"today": side_text(today), "proposal": side_text(proposal)}
    digests = {s: hashlib.sha256(t.encode()).hexdigest() for s, t in texts.items()}
    first, second = sorted(texts, key=lambda s: digests[s])
    folder = OUT / "pairs" / f"{i:02d}_{name}"
    folder.mkdir(parents=True, exist_ok=True)
    (folder / "A.txt").write_text(texts[first])
    (folder / "B.txt").write_text(texts[second])
    key[f"{i:02d}_{name}"] = {"A": first, "B": second, "digests": digests,
                              "today": today, "proposal": proposal}
    print(f"{i:02d}_{name}: A {texts[first].count(chr(10))} lines, B {texts[second].count(chr(10))} lines")

(OUT / "sealed").mkdir(exist_ok=True)
(OUT / "sealed" / "key.json").write_text(json.dumps(key, indent=1))
