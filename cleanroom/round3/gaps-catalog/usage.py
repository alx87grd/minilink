"""Count where each catalog plant and each catalog skin is written, by tier.

    python cleanroom/round3/gaps-catalog/usage.py > cleanroom/round3/gaps-catalog/usage.txt

The areas: ``minilink/dynamics/catalog/`` (the plants) and ``minilink/graphical/catalog/``
(the skins and the placement helpers).

Tiers, each read on its newest branch through git (no checkout is touched):

- hard: minilink's ``examples/`` (the scripts and the games) and the course notebooks
  on the two lists of teaching ``courses/*.md``;
- tutorial: minilink's ``tutorials/``;
- tests: minilink's ``tests/`` and ``benchmarks/``;
- library: minilink outside the two catalog folders, and ``docs/``'s figure scripts;
- teaching: the rest of the teaching repository (``origin/dev-alex``);
- workbench: workbench (``dev-alex``), ``log/`` apart;
- wb-log: workbench's frozen ``log/`` (counted only);
- jaxnet: jaxnet (``dev``).

A name counts once per file that writes it as a word in code: a notebook's code cells
only, so a markdown mention is not a use.
"""

import ast
import json
import re
import subprocess
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
TEACHING = ("/home/user/teaching", "origin/dev-alex")
WORKBENCH = ("/home/user/workbench", "dev-alex")
JAXNET = ("/home/user/jaxnet", "dev")

PLANTS = ROOT / "minilink/dynamics/catalog"
SKINS = ROOT / "minilink/graphical/catalog"
OWN = ("minilink/dynamics/catalog/", "minilink/graphical/catalog/", "minilink/catalog/")


def public_names(folder):
    """``{module: [name, ...]}``: the top-level classes and functions of each module."""
    out = {}
    for path in sorted(folder.rglob("*.py")):
        if path.name == "__init__.py":
            continue
        tree = ast.parse(path.read_text())
        names = [n.name for n in tree.body if isinstance(n, (ast.ClassDef, ast.FunctionDef))]
        out[str(path.relative_to(ROOT))] = names
    return out


def code_of(name, text):
    """The code of a file: a notebook's code cells, else the text."""
    if not name.endswith(".ipynb"):
        return text
    try:
        cells = json.loads(text)["cells"]
    except (ValueError, KeyError):
        return ""
    return "\n".join("".join(c["source"]) for c in cells if c.get("cell_type") == "code")


def git_files(repo, ref, suffixes=(".py", ".ipynb")):
    names = subprocess.run(
        ["git", "-C", repo, "ls-tree", "-r", "--name-only", ref],
        capture_output=True,
        text=True,
        check=True,
    ).stdout.split()
    out = {}
    for name in names:
        if name.endswith(suffixes):
            text = subprocess.run(
                ["git", "-C", repo, "show", f"{ref}:{name}"],
                capture_output=True,
                text=True,
                errors="ignore",
            ).stdout
            out[name] = code_of(name, text)
    return out


def local_files(globs):
    out = {}
    for pattern in globs:
        for p in sorted(ROOT.glob(pattern)):
            rel = str(p.relative_to(ROOT))
            if "__pycache__" in rel or rel.startswith(OWN) or rel.startswith("cleanroom/"):
                continue
            out[rel] = code_of(rel, p.read_text(errors="ignore"))
    return out


def course_list():
    lists = git_files(*TEACHING, suffixes=(".md",))
    on_list = set()
    for key, text in lists.items():
        if key.startswith("courses/"):
            on_list.update(re.findall(r"\(\.\./([\w/.-]+\.ipynb)\)", text))
    return on_list


def tiers():
    teaching = git_files(*TEACHING)
    on_list = course_list()
    workbench = git_files(*WORKBENCH)
    return {
        "hard": {
            **local_files(["examples/*.py", "examples/game_mode/*.py"]),
            **{f"teaching:{k}": v for k, v in teaching.items() if k in on_list},
        },
        "tutorial": local_files(["tutorials/**/*.ipynb"]),
        "tests": local_files(["tests/**/*.py", "benchmarks/**/*.py"]),
        "library": local_files(["minilink/**/*.py", "docs/**/*.py"]),
        "teaching": {k: v for k, v in teaching.items() if k not in on_list},
        "workbench": {k: v for k, v in workbench.items() if not k.startswith("log/")},
        "wb-log": {k: v for k, v in workbench.items() if k.startswith("log/")},
        "jaxnet": git_files(*JAXNET),
    }, sorted(on_list)


def main():
    texts, on_list = tiers()
    print(f"course notebooks found on the lists: {len(on_list)}")
    users = {}
    for title, folder in (("plants", PLANTS), ("skins", SKINS)):
        print(f"\n# {title}\n")
        print(f"{'module':44s} {'name':32s} " + " ".join(f"{t:>9s}" for t in texts))
        for module, names in public_names(folder).items():
            short = module.split("catalog/")[1]
            for name in names:
                pattern = re.compile(rf"(?<![\w.]){re.escape(name)}\b|\.{re.escape(name)}\b")
                counts = []
                for tier in texts:
                    hit = sorted(k for k, t in texts[tier].items() if pattern.search(t))
                    counts.append(len(hit))
                    users.setdefault(name, {})[tier] = hit
                print(f"{short:44s} {name:32s} " + " ".join(f"{c:9d}" for c in counts))
    print("\n# Files per name, hard, tutorial, teaching, workbench, jaxnet tiers\n")
    for name, by_tier in users.items():
        lines = []
        for tier in ("hard", "tutorial", "teaching", "workbench", "jaxnet", "library"):
            if by_tier.get(tier):
                lines.append(f"  {tier}: {', '.join(by_tier[tier])}")
        if lines:
            print(name)
            print("\n".join(lines))


if __name__ == "__main__":
    main()
