import pytest


@pytest.fixture(params=["numpy", pytest.param("jax", marks=pytest.mark.jax)])
def backend(request):
    """Each test on both array backends; the JAX case is skipped without the jax extra."""
    return request.param
