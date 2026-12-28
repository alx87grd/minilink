"""What JAX compiles, and what it reuses."""

import pytest

pytest.importorskip("jax")


import jax
import numpy as np
import pytest

from minilink import (
    DynamicSystem,
)
from minilink.core.backends import configure_jax

pytestmark = pytest.mark.jax


configure_jax(enable_x64=True)

COMPILES = []
jax.monitoring.register_event_duration_secs_listener(
    lambda name, secs, **kw: (
        COMPILES.append(secs)
        if name == "/jax/core/compile/backend_compile_duration"
        else None
    )
)


# A held tool's repeat costs no compile, pipeline by pipeline


# One trace for every value of the parameters


# The frozen and the parametric forms


class Weighted(DynamicSystem):
    """``dx = −x + mean(w) u``: a block with a large parameter, as a network's weights."""

    def __init__(self):
        super().__init__(state_dim=1, input_dim=1, output_dim=1, y_dependencies=())
        self.params = {"w": np.ones(5_000)}

    def f(self, x, u, t=0.0, params=None):
        params = self.params if params is None else params
        xp = jax.numpy if not isinstance(x, np.ndarray) else np
        w = params["w"]
        return -x + xp.mean(w) * u


def test_a_large_frozen_leaf_is_an_argument_not_a_constant():
    ev = Weighted().compile(backend="jax")

    # First reached inside an outer jit: the traced tree is not kept
    jax.jit(jax.vmap(lambda x: ev.f(x, np.ones(1))))(np.zeros((3, 1)))
    assert ev.frozen_on_device is None
    assert ev.call_tree(None) is not None
    frozen = ev.rollout(np.zeros(1), np.ones((10, 1)), 0.0, 0.1)
    parametric = ev.rollout(np.zeros(1), np.ones((10, 1)), 0.0, 0.1, ev.params)
    np.testing.assert_allclose(frozen, parametric, rtol=1e-12)


# A convenience call compiles each time, so it sees every edit
