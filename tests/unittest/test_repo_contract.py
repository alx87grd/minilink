"""The repo's contract with itself: the rules a grep or an AST walk can check.

- 6.9 public-facing prose never names another tool;
- 7.6 internal documentation links resolve, paths and anchors alike;
- 5.8 no leading-underscore pseudo-privacy on the System family or the
  teaching-lane simulators;
- 6.7 teaching-lane code that picks Ipopt probes for ``cyipopt`` first, so it
  still runs on an install without it;
- the README figures are built by one script, ``docs/make_assets.py``, so the
  README shows only what it rebuilds, every GIF keeps to the 6.9 size budget, and
  the bridges figure stays the output of its tile list;
- every notebook that imports minilink opens in Colab: its setup cell clones the
  default branch and puts the clone on the path before the first import;
- 6.5 a missing extra skips its own tests only, never the NumPy tests beside them;
- the CI job that installs jax runs ``pytest``, so the JAX tests gate a merge.
"""

from __future__ import annotations

import ast
import json
import os
import pathlib
import re
import subprocess
import sys
import unittest

REPO = pathlib.Path(__file__).resolve().parents[2]

# 6.9 — the tools public prose must not name.
OTHER_TOOLS = re.compile(r"simulink|matlab|drake|casadi|mujoco", re.IGNORECASE)

PROSE_FILES = (
    "README.md",
    "docs/index.rst",
)
PROSE_NOTEBOOKS = ("tutorials/showcase_minilink.ipynb",)

# 7.6 — documents whose internal links must resolve.
LINKED_DOCS = (
    "CLAUDE.md",
    "AGENTS.md",
    "docs/dev/CONSTITUTION.md",
    "docs/dev/RULES.md",
    "docs/dev/DESIGN.md",
    "docs/dev/ROADMAP.md",
    "docs/dev/QUESTIONS.md",
    "docs/dev/KNOWN_ISSUES.md",
    "README.md",
    "tests/README.md",
    "benchmarks/README.md",
)
LINKED_DOC_TREES = ("docs/plans",)

# Colab — the one setup cell every notebook that imports minilink carries.
# ``-b main`` names the default branch and is allowed; any other pin is not.
COLAB_SETUP_LINES = (
    'if "google.colab" in sys.modules:',
    'get_ipython().run_line_magic("matplotlib", "inline")',
    'sys.path.insert(0, "/content/minilink")',
)
COLAB_CLONE = re.compile(
    r'get_ipython\(\)\.system\("git clone (-b main )?'
    r'https://github\.com/alx87grd/minilink"\)'
)
IMPORTS_MINILINK = re.compile(r"^\s*(from|import) minilink\b", re.MULTILINE)

MARKDOWN_LINK = re.compile(r"\[[^\]]*\]\(([^)\s]+)\)")
HEADING = re.compile(r"^#{1,6}\s+(.*)$", re.MULTILINE)
# README renders on PyPI too, so it links this repository by absolute URL;
# such a link is checked as the local path it names.
REPO_URL = re.compile(r"https://github\.com/alx87grd/minilink/(?:blob|tree)/main/(.*)")

# 5.8 — the classes the rule names.  simulation/realtime/ is provisional
# research lane (ROADMAP §4, level 2) and is out of scope until its review.
NAMED_CLASS_MODULES = (
    "minilink/core/system.py",
    "minilink/core/facades/simulation.py",
    "minilink/core/facades/analysis.py",
    "minilink/core/facades/plotting.py",
    "minilink/core/facades/animation.py",
    "minilink/core/diagram.py",
    "minilink/core/discrete/step_system.py",
    "minilink/core/discrete/step_diagram.py",
    "minilink/simulation/simulator.py",
    "minilink/simulation/static_simulator.py",
)

# 6.7 — the teaching lane, which must run without the optional Ipopt build.
TEACHING_EXAMPLE_ROOTS = (
    "tutorials",
    "examples",
)


# 6.5 — the unit-test modules that are JAX from end to end, the only ones a
# missing jax may skip whole.  Elsewhere the ``jax`` marker skips the JAX tests
# and the NumPy tests beside them still run.
JAX_ONLY_TEST_MODULES = [
    "tests/math/test_learning_targets.py",
    "tests/unittest/test_compile_once.py",
    "tests/unittest/test_imitation.py",
    "tests/unittest/test_imitation_plots.py",
    "tests/unittest/test_jax_planning.py",
    "tests/unittest/test_mppi.py",
    "tests/unittest/test_no_recompile.py",
    "tests/unittest/test_rl_planner.py",
    "tests/unittest/test_ur5_jax.py",
]

# Collects the unit tests with jax blocked and prints, as JSON, the modules
# skipped or broken at collection and the jax-marked tests left to run.
COLLECT_WITHOUT_JAX = r"""
import json, sys
sys.modules["jax"] = None
import pytest


class Collection:
    def __init__(self):
        self.skipped_modules, self.broken_modules, self.jax_tests_left = [], [], []

    def pytest_collectreport(self, report):
        # a module skipped for another optional library is not JAX's
        if report.skipped and "jax" in str(report.longrepr):
            self.skipped_modules.append(report.nodeid)
        if report.failed:
            self.broken_modules.append(report.nodeid)

    def pytest_collection_finish(self, session):
        for item in session.items:
            if item.get_closest_marker("jax") and not item.get_closest_marker("skip"):
                self.jax_tests_left.append(item.nodeid)


collection = Collection()
pytest.main(["--collect-only", "-p", "no:cacheprovider",
             "tests/math", "tests/unittest"],
            plugins=[collection])
print(json.dumps(vars(collection)))
"""

# The README figures: docs/make_assets.py rebuilds each one.
MAKE_ASSETS = "docs/make_assets.py"
ASSET_EXPORT = "docs/asset_export.py"
STATIC = "docs/_static"
README_ASSET = re.compile(r"(?:/docs/_static/|github\.io/minilink/_static/)([\w./-]+)")
GIF_MAX_BYTES = 1_000_000  # 6.9

# The merge gate: a CI job that installs the jax extra runs the tests (the JAX tests gate a merge).
CI_WORKFLOW = ".github/workflows/test.yml"
INSTALLS_JAX = re.compile(r"pip install[^\n]*\[[^\]]*\b(jax|full)\b[^\]]*\]")
RUNS_LEVEL_JOB = re.compile(
    r"python -m tests\.run --job ((?:[\w-]|\$\{\{ matrix\.part \}\})+)"
)


def make_assets_literals() -> dict:
    """The literal assignments of docs/make_assets.py, read without running it."""
    tree = ast.parse((REPO / MAKE_ASSETS).read_text(encoding="utf-8"))
    return {
        node.targets[0].id: node.value
        for node in tree.body
        if isinstance(node, ast.Assign) and isinstance(node.targets[0], ast.Name)
    }


def heading_slug(heading: str) -> str:
    """GitHub's anchor rule: lowercase, drop punctuation, one hyphen per space."""
    text = re.sub(r"[^\w\s-]", "", heading.strip().lower())
    return text.replace(" ", "-")


def notebook_markdown(path: pathlib.Path) -> str:
    cells = json.loads(path.read_text(encoding="utf-8")).get("cells", [])
    return "\n".join(
        "".join(cell.get("source", []))
        for cell in cells
        if cell.get("cell_type") == "markdown"
    )


def example_code(path: pathlib.Path) -> str:
    """A script's source, or a notebook's code cells without shell and magic lines."""
    if path.suffix == ".py":
        return path.read_text(encoding="utf-8")
    cells = json.loads(path.read_text(encoding="utf-8")).get("cells", [])
    code = "\n".join(
        "".join(cell.get("source", []))
        for cell in cells
        if cell.get("cell_type") == "code"
    )
    return "\n".join(
        line for line in code.splitlines() if not line.lstrip().startswith(("%", "!"))
    )


class TestPublicProse(unittest.TestCase):
    """RULES 6.9 — minilink is described on its own terms, never against another tool."""

    def test_prose_files_name_no_other_tool(self):
        for name in PROSE_FILES:
            text = (REPO / name).read_text(encoding="utf-8")
            found = OTHER_TOOLS.findall(text)
            self.assertEqual(found, [], f"{name} names another tool: {set(found)}")

    def test_showcase_markdown_names_no_other_tool(self):
        for name in PROSE_NOTEBOOKS:
            text = notebook_markdown(REPO / name)
            found = OTHER_TOOLS.findall(text)
            self.assertEqual(found, [], f"{name} names another tool: {set(found)}")


class TestDocumentLinks(unittest.TestCase):
    """RULES 7.6 — every link is a maintenance edge, so the edges are checked."""

    def documents(self):
        for name in LINKED_DOCS:
            yield REPO / name
        for tree in LINKED_DOC_TREES:
            yield from sorted((REPO / tree).rglob("*.md"))

    def test_internal_links_resolve(self):
        anchors: dict[pathlib.Path, set[str]] = {}

        def headings_of(path: pathlib.Path) -> set[str]:
            if path not in anchors:
                anchors[path] = {
                    heading_slug(h)
                    for h in HEADING.findall(path.read_text(encoding="utf-8"))
                }
            return anchors[path]

        for doc in self.documents():
            text = doc.read_text(encoding="utf-8")
            where = doc.relative_to(REPO)
            for target in MARKDOWN_LINK.findall(text):
                in_repo = REPO_URL.match(target)
                if in_repo:
                    target, base = in_repo.group(1), REPO
                elif target.startswith(("http://", "https://", "mailto:", "#/")):
                    continue
                else:
                    base = doc.parent
                path, _, anchor = target.partition("#")
                destination = doc if not path else (base / path).resolve()
                self.assertTrue(
                    destination.exists(),
                    f"{where} links to a missing path: {target}",
                )
                if anchor and destination.suffix == ".md":
                    self.assertIn(
                        anchor,
                        headings_of(destination),
                        f"{where} links to a missing anchor: {target}",
                    )


class TestInternalNaming(unittest.TestCase):
    """RULES 5.8 — section comments mark internal machinery, not underscores."""

    def test_no_pseudo_private_methods_on_the_named_classes(self):
        for name in NAMED_CLASS_MODULES:
            tree = ast.parse((REPO / name).read_text(encoding="utf-8"))
            for node in ast.walk(tree):
                if not isinstance(node, ast.ClassDef):
                    continue
                for item in node.body:
                    if not isinstance(item, ast.FunctionDef):
                        continue
                    private = item.name.startswith("_") and not item.name.endswith("_")
                    self.assertFalse(
                        private,
                        f"{name}: {node.name}.{item.name} uses a leading underscore; "
                        "give it a plain name under a '# Internal machinery' comment",
                    )


class TestOptionalIpopt(unittest.TestCase):
    """RULES 6.7 — Ipopt is optional, so the teaching lane falls back without it."""

    def test_code_that_picks_ipopt_probes_for_cyipopt(self):
        for root in TEACHING_EXAMPLE_ROOTS:
            for path in sorted((REPO / root).rglob("*")):
                if path.suffix not in (".py", ".ipynb"):
                    continue
                tree = ast.parse(example_code(path))
                constants = [
                    node.value
                    for node in ast.walk(tree)
                    if isinstance(node, ast.Constant)
                ]
                if "ipopt" not in constants:
                    continue
                self.assertTrue(
                    "cyipopt" in constants,
                    f"{path.relative_to(REPO)} picks 'ipopt' without probing "
                    "importlib.util.find_spec('cyipopt'); fall back to 'slsqp'",
                )


class TestColabSetup(unittest.TestCase):
    """Every notebook runs in Colab from a clone of the default branch."""

    def test_notebooks_that_import_minilink_set_up_colab_first(self):
        notebooks = [
            path
            for root in ("tutorials", "examples")
            for path in (REPO / root).rglob("*.ipynb")
        ]
        for path in sorted(notebooks):
            name = path.relative_to(REPO)
            code = example_code(path)
            first_import = IMPORTS_MINILINK.search(code)
            if first_import is None:
                continue
            setup = code[: first_import.start()]
            for line in COLAB_SETUP_LINES:
                self.assertIn(line, setup, f"{name}: Colab setup cell lacks {line!r}")
            self.assertRegex(
                setup,
                COLAB_CLONE,
                f"{name}: Colab cell must clone the default branch "
                "(git clone https://github.com/alx87grd/minilink)",
            )


class TestOptionalDependencies(unittest.TestCase):
    """RULES 6.5 — a missing extra skips its own tests, never the NumPy ones."""

    def test_a_missing_jax_skips_only_the_jax_tests(self):
        env = {**os.environ, "PYTHONPATH": str(REPO), "MPLBACKEND": "Agg"}
        result = subprocess.run(
            [sys.executable, "-c", COLLECT_WITHOUT_JAX],
            cwd=REPO,
            env=env,
            capture_output=True,
            text=True,
            timeout=600,
        )
        self.assertEqual(result.returncode, 0, result.stderr[-3000:])
        collection = json.loads(result.stdout.strip().splitlines()[-1])

        self.assertEqual(collection["broken_modules"], [])
        self.assertEqual(sorted(collection["skipped_modules"]), JAX_ONLY_TEST_MODULES)
        self.assertEqual(collection["jax_tests_left"], [])


class TestReadmeAssets(unittest.TestCase):
    """docs/make_assets.py rebuilds every README figure, each within its budget."""

    def test_every_readme_figure_is_built_by_the_script(self):
        assets = make_assets_literals()["ASSETS"]
        outputs = {
            out for entry in assets.values for out in ast.literal_eval(entry.elts[1])
        }
        readme = (REPO / "README.md").read_text(encoding="utf-8")
        shown = README_ASSET.findall(readme)

        self.assertTrue(shown, "README.md shows no figure from docs/_static")
        for name in shown:
            self.assertTrue((REPO / STATIC / name).is_file(), f"missing {name}")
            self.assertIn(name, outputs, f"{MAKE_ASSETS} does not build {name}")

    def test_every_gif_fits_the_budget(self):
        for gif in sorted((REPO / STATIC).rglob("*.gif")):
            self.assertLessEqual(
                gif.stat().st_size, GIF_MAX_BYTES, f"{gif.name} is over 1 MB"
            )


class TestMergeGate(unittest.TestCase):
    """The JAX tests gate a merge, and every CI job runs checks of the levels' list."""

    def setUp(self):
        try:
            import yaml
        except ImportError:
            self.skipTest("PyYAML is not installed")
        self.workflows = {
            path.name: yaml.safe_load(path.read_text(encoding="utf-8"))
            for path in sorted((REPO / ".github" / "workflows").glob("*.yml"))
        }

    def jobs_run(self, job):
        """The levels' jobs a workflow job runs (``--job``), its matrix parts expanded."""
        parts = job.get("strategy", {}).get("matrix", {}).get("part", [""])
        names = set()
        for step in job["steps"]:
            for name in RUNS_LEVEL_JOB.findall(step.get("run", "")):
                names |= {name.replace("${{ matrix.part }}", part) for part in parts}
        return names

    def test_a_job_that_installs_jax_runs_the_tests(self):
        from tests.run.levels import CHECKS

        workflow = self.workflows[pathlib.Path(CI_WORKFLOW).name]
        runs_tests = {
            job for check in CHECKS if check.name == "tests" for job in check.jobs
        }
        jax_jobs = [
            name
            for name, job in workflow["jobs"].items()
            if any(INSTALLS_JAX.search(step.get("run", "")) for step in job["steps"])
        ]

        self.assertTrue(jax_jobs, f"{CI_WORKFLOW}: no job installs the jax extra")
        self.assertTrue(
            any(
                self.jobs_run(workflow["jobs"][name]) & runs_tests for name in jax_jobs
            ),
            f"{CI_WORKFLOW}: no job that installs jax runs the tests ({jax_jobs})",
        )

    def test_the_workflows_run_every_job_of_the_levels_and_no_other(self):
        from tests.run.levels import ci_jobs

        run = set()
        for workflow in self.workflows.values():
            for job in workflow["jobs"].values():
                run |= self.jobs_run(job)

        self.assertEqual(run, set(ci_jobs()))


if __name__ == "__main__":
    unittest.main()
