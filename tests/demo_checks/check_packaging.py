"""Build the sdist and the wheel, check what they ship, and import minilink from the wheel."""

from __future__ import annotations

import subprocess
import sys
import tempfile
import venv
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[2]
CHECK_WHEEL = REPO_ROOT / "tests" / "demo_checks" / "check_wheel.py"


def main() -> int:
    with tempfile.TemporaryDirectory() as scratch:
        dist = Path(scratch) / "dist"

        # Build, then check the artifacts' contents and metadata
        run(sys.executable, "-m", "build", "--outdir", str(dist), str(REPO_ROOT))
        artifacts = sorted(str(p) for p in dist.iterdir())
        run(sys.executable, str(CHECK_WHEEL), *artifacts)
        run(sys.executable, "-m", "twine", "check", *artifacts)

        # A clean environment installs the wheel and imports the library
        env_dir = Path(scratch) / "env"
        venv.create(env_dir, with_pip=True)
        python = env_dir / ("Scripts" if sys.platform == "win32" else "bin") / "python"
        wheel = next(a for a in artifacts if a.endswith(".whl"))
        run(str(python), "-m", "pip", "install", "--quiet", wheel)
        run(
            str(python),
            "-c",
            "import minilink; from minilink import Pendulum; print(minilink.__version__)",
            cwd=scratch,
        )
    return 0


def run(*command, cwd=None):
    print("$", " ".join(Path(c).name if "/" in c else c for c in command), flush=True)
    subprocess.run(command, cwd=cwd, check=True)


if __name__ == "__main__":
    raise SystemExit(main())
