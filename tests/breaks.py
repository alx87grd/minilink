"""Break the library on purpose, one place at a time, and list the breaks no test notices.

    python -m tests.breaks minilink/control/siso.py                # its package's tests
    python -m tests.breaks minilink/control/siso.py --tests tests/core
    python -m tests.breaks --since REF                             # the lines changed since REF

The tests must pass before anything is broken: they run once on the untouched copy first.
A break is a flipped sign, a minus removed in front of a term, a refusal removed, a condition
inverted or a keyword argument dropped. Each is tried in a copy of the repository, never in the working tree. A break that
survives is an equation, a refusal or an option without a test, or a line whose change shows
in no number (a drawing, a guard on rounding).
"""

import argparse
import ast
import os
import re
import shutil
import subprocess
import sys
import tempfile
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
from queue import Queue

REPO = Path(__file__).resolve().parents[1]


def breaks_of(source: bytes):
    """Every break of a module, as ``(line, start, end, replacement)`` in bytes."""
    starts = [0]
    for line in source.splitlines(keepends=True):
        starts.append(starts[-1] + len(line))

    def span(node):
        return (
            starts[node.lineno - 1] + node.col_offset,
            starts[node.end_lineno - 1] + node.end_col_offset,
        )

    for node in ast.walk(ast.parse(source)):
        if isinstance(node, ast.BinOp) and isinstance(node.op, (ast.Add, ast.Sub)):
            start, end = span(node.left)[1], span(node.right)[0]
            sign, flipped = (
                (b"+", b"-") if isinstance(node.op, ast.Add) else (b"-", b"+")
            )
            at = source.find(sign, start, end)
            yield source.count(b"\n", 0, at) + 1, at, at + 1, flipped

        elif isinstance(node, ast.UnaryOp) and isinstance(node.op, ast.USub):
            if not isinstance(node.operand, ast.Constant):  # an index [-1], a bound
                start, _ = span(node)
                yield node.lineno, start, start + 1, b""

        elif isinstance(node, ast.If):
            start, end = span(node.test)
            refusal = isinstance(node.body[-1], ast.Raise)
            inverted = b"not (" + source[start:end] + b")"
            yield node.lineno, start, end, b"False" if refusal else inverted

        elif isinstance(node, ast.Call):
            for keyword in node.keywords:
                if keyword.arg and keyword.arg != "dtype":
                    start, end = span(keyword)
                    comma = re.compile(rb"\s*,").match(source, end)
                    yield keyword.lineno, start, comma.end() if comma else end, b""


def git(*command):
    """The output of a git command, line by line."""
    return subprocess.run(
        ["git", *command],
        cwd=REPO,
        capture_output=True,
        encoding="utf-8",
        check=True,
    ).stdout.splitlines()


def changed_lines(ref):
    """``{module: the lines changed}`` since the branch left ``ref``; ``None`` for a new module."""
    (base,) = git("merge-base", ref, "HEAD")
    changed = {}
    for line in git("diff", "-U0", base, "--", "minilink"):
        if line.startswith("+++ b/"):
            lines = changed.setdefault(Path(line[6:]), set())
        elif match := re.match(r"@@ .*\+(\d+)(?:,(\d+))? @@", line):
            first, count = int(match[1]), int(match[2] or 1)
            lines.update(range(first, first + count))
    for new in git("ls-files", "--others", "--exclude-standard", "minilink"):
        changed[Path(new)] = None

    return {path: lines for path, lines in changed.items() if path.suffix == ".py"}


def tests_of(module):
    """The tests of a module's package and the contract; every test for the core."""
    package = module.parts[1]
    folder = Path("tests", package)

    if package == "core" or not (REPO / folder).is_dir():
        return ["tests"]

    return [folder.as_posix(), "tests/core/test_contract.py"]


def copy_of_the_repository(folder):
    for name in git("ls-files", "--cached", "--others", "--exclude-standard"):
        if (REPO / name).is_file():
            (folder / name).parent.mkdir(parents=True, exist_ok=True)
            shutil.copy(REPO / name, folder / name)

    return folder


def passes(folder, tests):
    """Whether the tests pass in a copy; a test that never ends counts as a failure."""
    env = {**os.environ, "MINILINK_HEADLESS": "1", "MPLBACKEND": "Agg"}
    env.update(PYTHONPATH=str(folder), PYTHONDONTWRITEBYTECODE="1")
    env.setdefault("JAX_COMPILATION_CACHE_DIR", str(REPO / ".pytest_cache" / "jax"))
    command = [sys.executable, "-m", "pytest", "-x", "-q", "-p", "no:cacheprovider"]
    try:
        result = subprocess.run(
            [*command, *tests], cwd=folder, env=env, capture_output=True, timeout=600
        )
    except subprocess.TimeoutExpired:
        print(f"timed out: {' '.join(tests)}", file=sys.stderr, flush=True)
        return False

    return result.returncode == 0


def survives(folder, module, edit, tests):
    """Whether the tests still pass with the break in place."""
    _, start, end, replacement = edit
    source = (REPO / module).read_bytes()
    (folder / module).write_bytes(source[:start] + replacement + source[end:])
    try:
        return passes(folder, tests)
    finally:
        (folder / module).write_bytes(source)


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("modules", nargs="*", type=Path)
    parser.add_argument(
        "--since", metavar="REF", help="only the lines changed since REF"
    )
    parser.add_argument("--tests", nargs="+", help="the tests to run")
    parser.add_argument("--jobs", type=int, default=max(1, (os.cpu_count() or 1) // 2))
    args = parser.parse_args()

    targets = changed_lines(args.since) if args.since else dict.fromkeys(args.modules)
    trials = []
    for module, lines in targets.items():
        source = (REPO / module).read_bytes()
        for edit in breaks_of(source):
            broken = source[: edit[1]] + edit[3] + source[edit[2] :]
            try:
                ast.parse(broken)
            except SyntaxError:
                continue
            if lines is None or edit[0] in lines:
                trials.append((module, edit, args.tests or tests_of(module)))

    if not trials:
        sys.exit("nothing to break: name a module, or change one")

    with tempfile.TemporaryDirectory() as root:
        copies = Queue()
        for i in range(args.jobs):
            folder = Path(root, str(i))
            folder.mkdir()
            copies.put(copy_of_the_repository(folder))

        for tests in {tuple(tests) for _, _, tests in trials}:
            if not passes(Path(root, "0"), tests):
                sys.exit(f"{' '.join(tests)} fails before anything is broken")

        def attempt(trial):
            folder = copies.get()
            try:
                return survives(folder, *trial)
            finally:
                copies.put(folder)

        with ThreadPoolExecutor(args.jobs) as pool:
            survived = 0
            for (module, edit, _), alive in zip(trials, pool.map(attempt, trials)):
                if alive:
                    survived += 1
                    lines = (REPO / module).read_text("utf-8").splitlines()
                    print(
                        f"{module}:{edit[0]}: {lines[edit[0] - 1].strip()}", flush=True
                    )

    print(f"{survived} of {len(trials)} breaks noticed by no test")


if __name__ == "__main__":
    main()
