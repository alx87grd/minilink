"""What no test of the library sees: broken links, notebooks and CI jobs."""

import ast
import json
import re
from pathlib import Path

import pytest

from tests.run.levels import ci_jobs

REPO = Path(__file__).resolve().parents[2]
DOCUMENTS = [
    *REPO.glob("*.md"),
    *(REPO / "docs/dev").glob("*.md"),
    *(REPO / "docs/plans").rglob("*.md"),
    REPO / "tests/README.md",
    REPO / "benchmarks/README.md",
]
NOTEBOOKS = [p for d in ("tutorials", "examples") for p in (REPO / d).rglob("*.ipynb")]

# README renders on PyPI too: it links the repository and its site by absolute URL
OWN_URL = re.compile(
    r"https://(?:github\.com/alx87grd/minilink/(?:blob|tree)/main"
    r"|raw\.githubusercontent\.com/alx87grd/minilink/main)/(.*)"
)


def anchors(document):
    """GitHub's anchor of each heading: lowercase, no punctuation, a hyphen per space."""
    headings = re.findall(r"^#+\s+(.*)$", document.read_text(encoding="utf-8"), re.M)
    return {
        re.sub(r"[^\w\s-]", "", h.strip().lower()).replace(" ", "-") for h in headings
    }


@pytest.mark.parametrize("document", DOCUMENTS, ids=lambda p: str(p.relative_to(REPO)))
def test_the_links_of_a_document_resolve(document):
    broken = []
    text = document.read_text(encoding="utf-8")
    for link in re.findall(r"\]\(([^)\s]+)\)", text):
        own = OWN_URL.match(link)
        if not own and re.match(r"https?:|mailto:|#/", link):
            continue
        path, _, anchor = (own[1] if own else link).partition("#")
        target = (REPO if own else document.parent) / path if path else document
        if not target.exists():
            broken.append(link)
        elif anchor and target.suffix == ".md" and anchor not in anchors(target):
            broken.append(link)

    assert not broken


@pytest.mark.parametrize("notebook", NOTEBOOKS, ids=lambda p: p.stem)
def test_a_notebook_opens_in_colab(notebook):
    """Its first import of minilink comes after the cell that fetches it."""
    cells = json.loads(notebook.read_text(encoding="utf-8"))["cells"]
    code = "\n".join("".join(c["source"]) for c in cells if c["cell_type"] == "code")
    first = re.search(r"^\s*(from|import) minilink\b", code, re.M)

    if first:
        setup = code[: first.start()]
        assert 'if "google.colab" in sys.modules:' in setup
        assert "git clone" in setup and "alx87grd/minilink" in setup
        assert 'sys.path.insert(0, "/content/minilink")' in setup


def test_ci_runs_every_check_of_the_levels():
    """A job of ``tests/run/levels.py`` that no workflow names would never run."""
    yaml = pytest.importorskip("yaml")
    named = set()
    for workflow in (REPO / ".github/workflows").glob("*.yml"):
        for job in yaml.safe_load(workflow.read_text(encoding="utf-8"))[
            "jobs"
        ].values():
            parts = job.get("strategy", {}).get("matrix", {}).get("part", [""])
            for step in job.get("steps", []):
                for name in re.findall(
                    r"tests\.run --job ((?:[\w-]|\$\{\{ matrix\.part \}\})+)",
                    step.get("run", ""),
                ):
                    named |= {name.replace("${{ matrix.part }}", p) for p in parts}

    assert named == set(ci_jobs())


def test_the_wheel_leaves_the_experimental_folder_out():
    config = (REPO / "pyproject.toml").read_text(encoding="utf-8")

    assert '"minilink/experimental/**"' in config
    assert '"/minilink/experimental"' in config


def test_the_library_parses_on_the_oldest_python():
    for module in (REPO / "minilink").rglob("*.py"):
        ast.parse(module.read_text(encoding="utf-8"), feature_version=(3, 10))
