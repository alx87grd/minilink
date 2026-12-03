"""Count where names are used: the library outside the core area, the hard set, the tutorials, teaching, workbench, tests.

    python cleanroom/core-a/usage.py NAME [NAME ...]

A name is matched as a word (``\\bNAME\\b``) in ``.py`` files and in the code cells of ``.ipynb`` files.
Columns: lib (minilink/ outside core/, blocks/, dynamics/abstraction/), area (inside them), hard
(examples/ and the course notebooks), tut (tutorials/), teach (the rest of teaching), wb (workbench), tests.
"""

import json
import os
import re
import sys

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
TEACHING = "/home/user/teaching"
WORKBENCH = "/home/user/workbench"
AREA = ("minilink/core/", "minilink/blocks/", "minilink/dynamics/abstraction/")


def course_notebooks():
    names = set()
    for course in ("gro501", "gro860"):
        text = open(os.path.join(TEACHING, "courses", f"{course}.md")).read()
        names.update(os.path.normpath(os.path.join(TEACHING, "courses", p)) for p in re.findall(r"\(([^)]+\.ipynb)\)", text))
    return names


def sources(base):
    for root, dirs, files in os.walk(base):
        dirs[:] = [d for d in dirs if not d.startswith(".") and d not in ("cleanroom", "__pycache__")]
        for name in files:
            path = os.path.join(root, name)
            if name.endswith(".py"):
                yield path, open(path, encoding="utf-8", errors="ignore").read()
            elif name.endswith(".ipynb"):
                try:
                    cells = json.load(open(path))["cells"]
                except Exception:
                    continue
                yield path, "\n".join("".join(c["source"]) for c in cells if c["cell_type"] == "code")


def column_of(path, hard):
    rel = os.path.relpath(path, ROOT)
    if path.startswith(TEACHING):
        return "hard" if os.path.normpath(path) in hard else "teach"
    if path.startswith(WORKBENCH):
        return "wb"
    if rel.startswith(AREA):
        return "area"
    if rel.startswith("minilink/"):
        return "lib"
    if rel.startswith("examples/") and not rel.startswith("examples/triage"):
        return "hard"
    if rel.startswith("tutorials/"):
        return "tut"
    if rel.startswith("tests/"):
        return "tests"
    return None


if __name__ == "__main__":
    hard = course_notebooks()
    corpus = [(column_of(p, hard), p, text) for base in (ROOT, TEACHING, WORKBENCH) for p, text in sources(base)]
    corpus = [c for c in corpus if c[0]]
    columns = ("lib", "area", "hard", "tut", "teach", "wb", "tests")
    print(f"{'name':34s} " + " ".join(f"{c:>5s}" for c in columns) + "  hard files")
    for name in sys.argv[1:]:
        pattern = re.compile(rf"\b{re.escape(name)}\b" if name[0].isalnum() or name[0] == "_" else re.escape(name))
        counts = dict.fromkeys(columns, 0)
        hard_files = set()
        for column, path, text in corpus:
            hits = len(pattern.findall(text))
            counts[column] += hits
            if hits and column == "hard":
                hard_files.add(os.path.basename(path))
        print(f"{name:34s} " + " ".join(f"{counts[c]:5d}" for c in columns) + "  " + ", ".join(sorted(hard_files))[:90])
