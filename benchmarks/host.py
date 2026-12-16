"""The host record: which machine, which software and which commit a run was made on."""

from __future__ import annotations

import datetime
import importlib.metadata
import importlib.util
import os
import platform
import re
import subprocess
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[1]


def host_record(host_id=None):
    """The record of this machine, read now: its id, hardware, software, commit and date.

    ``host_id`` names the machine (``mac_m3``); without it the id is detected:
    ``github_ubuntu`` on a GitHub runner, ``colab_<accelerator>`` on Colab,
    ``cloud_agent`` in a cloud agent's container, else ``unknown_<os>_<processor>``.
    """
    accelerator = accelerator_of()
    commit, dirty = commit_of(REPO_ROOT)

    return {
        "host_id": host_id or detected_host_id(accelerator),
        "os": f"{platform.system()} {platform.release()}",
        "machine": platform.machine(),
        "processor": processor_name(),
        "cores": os.cpu_count(),
        "memory_gb": memory_gb(),
        "accelerator": accelerator,
        "python": platform.python_version(),
        "packages": {name: version_of(name) for name in PACKAGES},
        "ipopt": importlib.util.find_spec("cyipopt") is not None,
        "commit": commit,
        "dirty": dirty,
        "date": datetime.datetime.now(datetime.timezone.utc).isoformat(
            timespec="seconds"
        ),
    }


def detected_host_id(accelerator):
    """A short name for this machine when none is given."""
    if os.environ.get("GITHUB_ACTIONS") == "true":
        return "github_ubuntu"
    if "COLAB_RELEASE_TAG" in os.environ or "COLAB_GPU" in os.environ:
        return f"colab_{slug(accelerator)}"
    if os.environ.get("CLAUDE_CODE_REMOTE") == "true":
        return "cloud_agent"
    return f"unknown_{slug(platform.system())}_{slug(platform.machine())}"


def commit_of(root):
    """The commit checked out at ``root`` and whether its tree has changes."""
    try:
        commit = git(root, "rev-parse", "--short=8", "HEAD")
        dirty = bool(git(root, "status", "--porcelain", "--untracked-files=no"))
    except (OSError, subprocess.CalledProcessError):
        return "unknown", False
    return commit, dirty


###############################################################################
# Internal machinery
###############################################################################

PACKAGES = ("numpy", "scipy", "jax", "jaxlib")


def git(root, *args):
    return subprocess.run(
        ["git", *args], cwd=root, capture_output=True, text=True, check=True
    ).stdout.strip()


def version_of(name):
    try:
        return importlib.metadata.version(name)
    except importlib.metadata.PackageNotFoundError:
        return None


def accelerator_of():
    """JAX's first device: ``cpu``, or the GPU's or TPU's name; ``none`` without JAX."""
    if importlib.util.find_spec("jax") is None:
        return "none"
    import jax  # Lazy import: JAX is optional

    device = jax.devices()[0]
    return "cpu" if device.platform == "cpu" else device.device_kind


def processor_name():
    """The processor's model name, read from the system where it says it."""
    system = platform.system()
    try:
        if system == "Linux":
            text = Path("/proc/cpuinfo").read_text(encoding="utf-8")
            match = re.search(r"model name\s*:\s*(.+)", text)
            if match:
                return match.group(1).strip()
        if system == "Darwin":
            return subprocess.run(
                ["sysctl", "-n", "machdep.cpu.brand_string"],
                capture_output=True,
                text=True,
                check=True,
            ).stdout.strip()
    except (OSError, subprocess.CalledProcessError):
        pass
    return platform.processor() or platform.machine()


def memory_gb():
    """Physical memory in GB, where the system says it."""
    try:
        pages = os.sysconf("SC_PHYS_PAGES") * os.sysconf("SC_PAGE_SIZE")
        return round(pages / 1e9, 1)
    except (AttributeError, ValueError, OSError):
        return None


def slug(text):
    """``text`` as a short lowercase name: letters, digits and underscores."""
    return re.sub(r"[^a-z0-9]+", "_", str(text).lower()).strip("_") or "none"
