"""The experimental tier's tests: off the CI merge gate, run by the nightly job (ROADMAP §2).

They share the optional-extra markers, the JAX skip and the ``--runslow`` option of
``tests/unittest``.
"""

from tests.unittest import conftest as unit
from tests.unittest.conftest import pytest_collection_modifyitems  # noqa: F401


def pytest_addoption(parser):
    """Register ``--runslow`` when this folder is run alone; a run with ``tests/unittest`` has it."""
    try:
        unit.pytest_addoption(parser)
    except ValueError:
        pass
