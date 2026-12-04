"""JAX blocked: ``import jax`` raises ImportError in every process started with this folder on PYTHONPATH."""

import sys

sys.modules["jax"] = None
