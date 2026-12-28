"""NumPy and JAX behind one name, and the sets and costs on both."""

import numpy as np
import pytest

from minilink.core.backends import (
    BACKEND_DIRECT,
    normalize_backend,
)
from minilink.core.costs import QuadraticCost
from minilink.core.sets import (
    BallSet,
    BoxSet,
    CallableSet,
    InputSet,
    IntersectionSet,
    SingletonSet,
)
from minilink.core.trajectory import Trajectory


def test_normalize_backend_direct_gated():
    with pytest.raises(ValueError):
        normalize_backend("direct")
    assert normalize_backend("direct", allow_direct=True) == BACKEND_DIRECT


def _quadratic_cost() -> QuadraticCost:
    return QuadraticCost(
        Q=np.eye(2),
        R=np.eye(1),
        S=2.0 * np.eye(2),
        x_bar=np.array([1.0, -1.0]),
        u_bar=np.array([0.5]),
    )


def test_set_margins_are_numpy_arrays():
    z = np.array([0.25, -0.5])
    box = BoxSet(lower=np.array([-1.0, -2.0]), upper=np.array([1.0, 2.0]))
    singleton = SingletonSet(np.array([1.0, -1.0]))
    ball = BallSet(center=np.zeros(2), radius=1.0)
    intersection = IntersectionSet([box, ball])
    np.testing.assert_allclose(box.margin(z), [1.25, 1.5, 0.75, 2.5])
    np.testing.assert_allclose(singleton.residual(z), [-0.75, 0.5])
    np.testing.assert_allclose(singleton.margin(z), [-0.75, -0.5])
    np.testing.assert_allclose(ball.margin(z), [1.0 - np.linalg.norm(z)])
    np.testing.assert_allclose(
        intersection.margin(z), np.concatenate((box.margin(z), ball.margin(z)))
    )


def test_callable_set_contains_reads_a_flat_point():
    """Membership is the margin's sign, the margin read on a flat point (z₁ ≥ 1 here)."""

    def margin(z, t, params):
        assert z.shape == (2,)
        return np.array([z[1] - 1.0])

    set_ = CallableSet(margin)
    with pytest.raises(TypeError, match="membership is margin >= 0"):
        CallableSet(None)
    assert set_.contains(np.array([[1.0], [2.0]]))
    assert set_.contains([[1.0, 2.0]])
    assert not set_.contains(np.array([1.0, 0.5]))


def test_quadratic_cost_numpy_math_and_reporting_helpers():
    cost = _quadratic_cost()
    x = np.array([2.0, 1.0])
    u = np.array([1.5])
    assert np.isclose(cost.g(x, u), 6.0)
    assert np.isclose(cost.h(x), 10.0)
    traj = Trajectory(
        t=np.array([0.0, 1.0]), x=np.column_stack((x, x)), u=np.column_stack((u, u))
    )
    evaluated = traj.with_cost(cost)
    np.testing.assert_allclose(evaluated.signals["dJ"], [[6.0, 6.0]])
    # J(t_1) = ∫ g dt + h(x(t_1)) = 6 + 10: the terminal cost at the last sample
    np.testing.assert_allclose(evaluated.signals["J"], [[0.0, 16.0]])


# JAX 64-bit precision policy (S05)


def test_input_sets_intersect_like_sets():
    """``&`` on input sets: one flat member list, every member's rows at ``(x, t)``, the boxes met."""
    from minilink.core.sets import BoxInputSet, IntersectionInputSet

    box = BoxInputSet(BoxSet([-2.0, -1.0], [2.0, 1.0]))
    tight = BoxInputSet(BoxSet([-1.0, -3.0], [3.0, 0.5]))

    def speed_limit(u, x, t, params):
        """``|u₀| ≤ x₀``: a limit that reads the state."""
        return np.array([x[0] - u[0], x[0] + u[0]])

    class StateLimit(InputSet):
        def margin(self, u, x=None, t=0.0, params=None):
            return speed_limit(u, x, t, params)

    limit = StateLimit()
    U = (box & tight) & limit
    u = np.array([0.5, 0.2])
    x = np.array([0.8])

    assert isinstance(U, IntersectionInputSet)
    assert U.sets == (box, tight, limit)
    np.testing.assert_allclose(
        U.margin(u, x=x),
        np.concatenate((box.margin(u), tight.margin(u), speed_limit(u, x, 0.0, None))),
    )
    assert bool(U.contains(u, x=x)) and not bool(U.contains(u, x=np.array([0.1])))
    np.testing.assert_allclose(U.bounding_box().lower, [-1.0, -1.0])
    np.testing.assert_allclose(U.bounding_box().upper, [2.0, 0.5])
    assert U.dim == 2
    assert str(U) == "IntersectionInputSet of BoxInputSet, BoxInputSet, StateLimit"

    # The members' numbers by class name, a repeat numbered: an edit moves the member
    assert list(U.params) == ["BoxInputSet", "BoxInputSet_2", "StateLimit"]
    U.params["BoxInputSet_2"]["upper"] = np.array([3.0, 0.25])
    np.testing.assert_allclose(U.bounding_box().upper, [2.0, 0.25])

    # Members whose boxes do not intersect make the set empty
    far = BoxInputSet(BoxSet([5.0, 5.0], [6.0, 6.0]))
    with pytest.raises(ValueError, match="do not intersect: the set is empty"):
        (box & far).bounding_box()

    jax = pytest.importorskip("jax")
    both = box & tight
    np.testing.assert_allclose(
        np.asarray(jax.jit(both.margin)(jax.numpy.asarray(u))), both.margin(u)
    )


@pytest.mark.jax
def test_an_explicit_precision_choice_survives_the_next_jax_evaluator(monkeypatch):
    jax = pytest.importorskip("jax")
    from minilink.core.backends import configure_jax
    from minilink.dynamics.catalog.pendulum.pendulum import Pendulum

    # The variable restored by monkeypatch at teardown, the precision by finally
    monkeypatch.setenv("MINILINK_JAX_X64", "1")
    try:
        configure_jax(enable_x64=False)
        Pendulum().compile(backend="jax")
        assert jax.config.read("jax_enable_x64") is False
    finally:
        configure_jax(enable_x64=True)
