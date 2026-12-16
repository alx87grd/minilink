"""The host record: which machine, which software and which commit a run was made on."""

from __future__ import annotations

import datetime
import importlib.metadata
import importlib.util
import os
import platform
import re
import subprocess
import sys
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
        "environment": environment_record(),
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

PACKAGES = ("numpy", "scipy", "jax", "jaxlib", "cyipopt", "torch")
THREAD_VARIABLES = (
    "OMP_NUM_THREADS",
    "MKL_NUM_THREADS",
    "OPENBLAS_NUM_THREADS",
    "BLIS_NUM_THREADS",
    "VECLIB_MAXIMUM_THREADS",
    "XLA_FLAGS",
)
# The shared libraries that do the linear algebra and the threading, by file name
NATIVE_LIBRARY = re.compile(
    r"^lib(blas|cblas|lapack|blis|openblas\w*|scipy_openblas\w*|mkl_\w+|gomp|omp|iomp5)\b"
    r"|^(Accelerate|vecLib|libBLAS|libLAPACK)\b"
)


def environment_record():
    """The software under the packages: who installed each, the BLAS, OpenMP and threads.

    ``manager`` is ``conda``, ``venv`` or ``system``; ``sources`` names each package's
    installer (``pip``, ``conda``); ``blas`` gives the BLAS numpy and SciPy were built
    against and the native libraries loaded once both have run a product; ``threads``
    the thread variables that are set.
    """
    build = {name: built_blas_of(name) for name in ("numpy", "scipy")}
    loaded = loaded_native_libraries()
    return {
        "manager": environment_manager(),
        "name": Path(sys.prefix).name,
        "sources": {name: installer_of(name) for name in PACKAGES if version_of(name)},
        "blas": {"numpy": build["numpy"], "scipy": build["scipy"], "loaded": loaded},
        "threads": {k: os.environ[k] for k in THREAD_VARIABLES if k in os.environ},
    }


def environment_manager():
    if (Path(sys.prefix) / "conda-meta").is_dir():
        return "conda"
    return "venv" if sys.prefix != sys.base_prefix else "system"


def installer_of(name):
    """The tool that installed a package, as its metadata records it: ``pip``, ``conda``."""
    try:
        text = importlib.metadata.distribution(name).read_text("INSTALLER")
    except importlib.metadata.PackageNotFoundError:
        return None
    return (text or "").strip() or None


def built_blas_of(name):
    """The BLAS a package was built against, from its build configuration."""
    if importlib.util.find_spec(name) is None:
        return None
    try:
        module = importlib.import_module(name)
        config = module.show_config(mode="dicts")
        return config["Build Dependencies"]["blas"]["name"]
    except (AttributeError, KeyError, TypeError, ValueError):
        return None


def loaded_native_libraries():
    """The BLAS, LAPACK and OpenMP libraries in this process, by name without version.

    numpy and SciPy each run a matrix product first, so the libraries they use are
    loaded. Read from ``/proc/self/maps`` on Linux and from the loader on macOS; ``None``
    where neither is available.
    """
    import numpy as np  # Lazy import: the host record is read before any scenario runs

    a = np.ones((64, 64))
    a @ a
    if importlib.util.find_spec("scipy") is not None:
        import scipy.linalg  # Lazy import: SciPy may carry its own BLAS

        scipy.linalg.solve(a + 64 * np.eye(64), a[:, 0])
    paths = loaded_paths()
    if paths is None:
        return None
    names = {library_name(path) for path in paths}
    return sorted(n for n in names if NATIVE_LIBRARY.match(n))


def loaded_paths():
    system = platform.system()
    if system == "Linux":
        try:
            text = Path("/proc/self/maps").read_text(encoding="utf-8")
        except OSError:
            return None
        return {line.split()[-1] for line in text.splitlines() if "/" in line}
    if system == "Darwin":
        import ctypes  # Lazy import: the macOS loader's list of images

        loader = ctypes.CDLL(None)
        loader._dyld_get_image_name.restype = ctypes.c_char_p
        count = loader._dyld_image_count()
        return {loader._dyld_get_image_name(i).decode() for i in range(count)}
    return None


def library_name(path):
    """A library's file name without its directory, version or hash: ``libblis``.

    ``libopenblasp-r0.3.34.so`` is ``libopenblasp``, ``libscipy_openblas-6bb31eeb.so``
    is ``libscipy_openblas``.
    """
    name = Path(path).name
    if ".framework" in path:
        return path.split(".framework")[0].rsplit("/", 1)[-1]
    name = re.split(r"\.(so|dylib|dll)\b", name)[0]
    return re.sub(r"-(r?[0-9][0-9.]*|[0-9a-f]{8})$", "", name)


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
