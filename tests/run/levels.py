"""The three levels of checks, fast, medium and long: one list, read by every entry and by CI.

A level includes the ones below it. ``python -m tests.run medium`` runs the fast checks,
then the medium ones; a CI job runs the checks that name it (``--job fast-basic``).
"""

from __future__ import annotations

from dataclasses import dataclass, field

LEVELS = ("fast", "medium", "long")


@dataclass(frozen=True)
class Check:
    """One check: its level, its command from the repository's root, and its CI jobs.

    ``ci_extra`` is appended to the command in CI (``$NAME`` read from the
    environment); ``local`` is False for a check only CI can run (another Python,
    another operating system).
    """

    name: str
    level: str
    command: tuple
    jobs: tuple
    ci_extra: tuple = ()
    local: bool = True
    against: bool = False  # takes the commit to compare with (``--against``)
    env: dict = field(default_factory=dict)


PYTEST = ("python", "-m", "pytest")
DEMO_BRIDGE = "tests/unittest/test_demo_check_runners.py"
NOTEBOOKS = ("python", "tests/demo_checks/run_notebook_checks.py")

CHECKS = (
    # Fast: every push. Lint and format, the tests on the Basic install and on the full
    # one (the slow ones left out), the demo-check bridge, the packaging
    Check("lint", "fast", ("ruff", "check", "."), jobs=("fast-basic",)),
    Check("format", "fast", ("ruff", "format", "--check", "."), jobs=("fast-basic",)),
    Check(
        "notebooks stripped",
        "fast",
        ("pre-commit", "run", "nbstripout", "--all-files", "--show-diff-on-failure"),
        jobs=("fast-basic",),
    ),
    Check(
        "tests",
        "fast",
        (*PYTEST, "-n", "auto", f"--ignore={DEMO_BRIDGE}"),
        jobs=("fast-basic",),
        ci_extra=(
            "--cov=minilink",
            "--cov-report=term",
            "--cov-report=markdown-append:$GITHUB_STEP_SUMMARY",
        ),
    ),
    # The same tests on the full install, JAX's included, without the coverage whose
    # tracing slows them; on a local machine the run above is this one
    Check(
        "tests, full install",
        "fast",
        (*PYTEST, "-n", "auto", f"--ignore={DEMO_BRIDGE}"),
        jobs=("fast-full",),
        ci_extra=("--durations=20",),
        local=False,
    ),
    Check("demo-check bridge", "fast", (*PYTEST, DEMO_BRIDGE), jobs=("fast-basic",)),
    Check(
        "document links and prose",
        "fast",
        (*PYTEST, "tests/unittest/test_repo_contract.py"),
        jobs=("markdown",),
        local=False,
    ),
    Check(
        "packaging",
        "fast",
        ("python", "tests/demo_checks/check_packaging.py"),
        jobs=("fast-packaging",),
    ),
    # Medium: every pull request and every push to dev or main. The scenarios at tiny,
    # gated; the flagship examples; the tutorial notebooks; the docs
    Check(
        "scenarios",
        "medium",
        ("python", "-m", "benchmarks", "check", "--size", "tiny"),
        jobs=("medium-scenarios",),
        ci_extra=("--json", "benchmarks/reports/check_tiny.json"),
        against=True,
    ),
    Check(
        "flagship examples",
        "medium",
        (*PYTEST, "--runslow", DEMO_BRIDGE),
        jobs=("medium-examples",),
    ),
    Check(
        "tutorial notebooks",
        "medium",
        (*NOTEBOOKS, "--jobs", "3"),
        jobs=("medium-notebooks",),
    ),
    Check(
        "docs",
        "medium",
        (
            "sphinx-build",
            "-W",
            "--keep-going",
            "-b",
            "html",
            "docs",
            "docs/_build/html",
        ),
        jobs=("medium-docs",),
        env={"MPLCONFIGDIR": ".mpl"},
    ),
    # Long: nightly on dev, before a release, on demand. The tests the faster levels
    # leave out (slow, Ipopt, Stable-Baselines3), the scenarios at full with a saved
    # report, every example and every notebook, the other Pythons and the laptops
    Check(
        "slow and optional tests",
        "long",
        (*PYTEST, "-n", "auto", "--runslow", "-m", "slow or ipopt or rl"),
        jobs=("long-stack",),
    ),
    Check(
        "scenarios full",
        "long",
        ("python", "-m", "benchmarks", "report", "--size", "full"),
        jobs=("long-scenarios",),
        ci_extra=("--save-baseline", "--shared-machine"),
    ),
    # The GitHub machine's times at tiny, for its baseline: the scenarios at full above
    # write the rest of it; on a local machine the medium level runs these
    Check(
        "scenarios tiny, the machine's baseline",
        "long",
        ("python", "-m", "benchmarks", "report", "--size", "tiny"),
        jobs=("long-scenarios",),
        ci_extra=("--save-baseline", "--shared-machine"),
        local=False,
    ),
    Check(
        "every example",
        "long",
        (
            "python",
            "tests/demo_checks/run_all_demos.py",
            "--timeout",
            "900",
            "--continue-on-error",
        ),
        jobs=("long-stack",),
    ),
    Check(
        "every notebook",
        "long",
        (*NOTEBOOKS, "--all", "--timeout", "1800"),
        jobs=("long-stack",),
    ),
    Check(
        "other pythons",
        "long",
        (*PYTEST, "-n", "auto"),
        jobs=("long-pythons",),
        local=False,
    ),
    Check(
        "laptops",
        "long",
        (*PYTEST, "-n", "auto"),
        jobs=("long-laptops",),
        local=False,
    ),
    Check(
        "laptop notebooks",
        "long",
        (*NOTEBOOKS, "--jobs", "2"),
        jobs=("long-laptops",),
        local=False,
    ),
)


def checks_of(level=None, job=None):
    """The checks of a level and those below it, run here; or exactly a CI job's."""
    if job is not None:
        return [check for check in CHECKS if job in check.jobs]
    top = LEVELS.index(level)
    return [c for c in CHECKS if LEVELS.index(c.level) <= top and c.local]


def ci_jobs():
    """Every CI job a check names, in the order of the list."""
    return list(dict.fromkeys(job for check in CHECKS for job in check.jobs))
