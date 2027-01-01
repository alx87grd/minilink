import importlib.util
import os
from pathlib import Path

import pytest

# No figure opens during the tests: every show resolves to nothing
os.environ.setdefault("MINILINK_HEADLESS", "1")

# JAX keeps what it compiled from one run of the tests to the next, and between workers
CACHE = Path(__file__).resolve().parents[1] / ".pytest_cache" / "jax"
os.environ.setdefault("JAX_COMPILATION_CACHE_DIR", str(CACHE))
os.environ.setdefault("JAX_COMPILATION_CACHE_MAX_SIZE", str(300 * 2**20))  # [bytes]
os.environ.setdefault("JAX_PERSISTENT_CACHE_MIN_COMPILE_TIME_SECS", "0")


@pytest.fixture(params=["numpy", pytest.param("jax", marks=pytest.mark.jax)])
def backend(request):
    """Each test on both array backends; the JAX case is skipped without the jax extra."""
    return request.param


def pytest_addoption(parser):
    parser.addoption(
        "--runslow",
        action="store_true",
        help="also run the tests marked slow (the nightly and release runs)",
    )


def pytest_collection_modifyitems(config, items):
    """Leave out the ``slow`` tests without ``--runslow``, and skip the ``jax`` ones without JAX."""
    if not config.getoption("--runslow"):
        slow = [item for item in items if item.get_closest_marker("slow")]
        config.hook.pytest_deselected(items=slow)
        items[:] = [item for item in items if not item.get_closest_marker("slow")]

    if importlib.util.find_spec("jax") is None:
        for item in items:
            if item.get_closest_marker("jax"):
                item.add_marker(
                    pytest.mark.skip(reason="the jax extra is not installed")
                )
