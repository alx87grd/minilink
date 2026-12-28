"""Lyapunov regions and Riccati equations."""

import unittest

import numpy as np
import pytest
from scipy.integrate import solve_ivp

from minilink import InvertedPendulum, LTISystem, VanDerPol
from minilink.analysis.lyapunov import (
    plot_region_of_attraction,
    region_of_attraction,
)
from minilink.analysis.riccati import riccati_step
from minilink.control.design import lqr
from minilink.core.backends import array_module
from minilink.core.system import DynamicSystem


class StableLinear(DynamicSystem):
    """``dx = A x`` with a Hurwitz ``A``: the region of attraction is the plane."""

    def __init__(self, a=-1.0, b=-2.0):
        super().__init__(state_dim=2, input_dim=1, output_dim=2)
        self.params = {"a": float(a), "b": float(b)}
        self.state.lower = np.array([-10.0, -10.0])
        self.state.upper = np.array([10.0, 10.0])

    def f(self, x, u, t=0.0, params=None):
        params = self.params if params is None else params
        xp = array_module(x)
        return xp.array([params["a"] * x[0], params["b"] * x[1]])

    def h(self, x, u, t=0.0, params=None):
        return x


class ReverseVanDerPol(VanDerPol):
    """Van der Pol run backwards: the origin is stable inside the limit cycle."""

    def f(self, x, u, t=0.0, params=None):
        return -super().f(x, u, t, params)


def saturated_pendulum(torque=2.0):
    """Inverted pendulum whose actuator cannot hold it far from upright."""
    plant = InvertedPendulum()
    plant.inputs["u"].lower = np.array([-torque])
    plant.inputs["u"].upper = np.array([torque])
    return plant


def saturated_loop():
    plant = saturated_pendulum()
    return lqr(plant, Q=np.eye(2), R=np.eye(1), x_bar=np.zeros(2)) @ plant


class TestRegionOfAttraction(unittest.TestCase):
    def test_reverse_van_der_pol_stays_inside_its_limit_cycle(self):
        # The region is bounded by the unstable limit cycle, about |x| = 2 for mu = 1
        sys = ReverseVanDerPol()
        sys.state.lower = np.array([-4.0, -4.0])
        sys.state.upper = np.array([4.0, 4.0])
        region = region_of_attraction(sys)

        self.assertLess(region.half_width.max(), 2.5)
        # A state well outside the cycle diverges, so it must not be in the region
        self.assertFalse(region.contains(np.array([3.0, 3.0])))

    def test_the_level_repeats(self):
        loop = saturated_loop()
        self.assertEqual(
            region_of_attraction(loop).level, region_of_attraction(loop).level
        )


def test_the_plot_draws_both_estimates_side_by_side():
    import matplotlib

    matplotlib.use("Agg")
    loop = saturated_loop()
    regions = {
        "Lyapunov": region_of_attraction(loop),
        "simulation": region_of_attraction(loop, method="simulation"),
    }

    ax = plot_region_of_attraction(loop, regions, show=False).axes
    legend = [text.get_text() for text in ax.get_legend().get_texts()]
    assert "Lyapunov" in legend and "simulation" in legend


def test_the_plot_draws_with_plotly():
    pytest.importorskip("plotly")
    sys = StableLinear()
    region = region_of_attraction(sys)

    drawn = plot_region_of_attraction(
        sys,
        region,
        basin=True,
        trajectories=[[2.0, 1.0]],
        renderer="plotly",
        show=False,
    )
    kinds = [type(trace).__name__ for trace in drawn.figure.data]
    assert kinds[0] == "Heatmap"  # the basin, a filled band
    assert "Contour" in kinds and kinds.count("Scatter") == 4
    names = {trace.name for trace in drawn.figure.data}
    assert {"converges in simulation", "region", "trajectory", "equilibrium"} <= names


def test_the_basin_on_numpy_is_simulated_on_a_coarser_plane(monkeypatch):
    """State by state, the basin takes a bounded number of simulations; the curves keep the plot's plane."""
    from minilink.analysis import lyapunov
    from minilink.core.compile import compiler

    monkeypatch.setattr(
        compiler, "compile_auto", lambda sys: ("numpy", sys.compile(backend="numpy"))
    )
    monkeypatch.setattr(lyapunov, "BASIN_POINTS_NUMPY", 9)
    monkeypatch.setattr(lyapunov, "PLOT_POINTS", 21)
    sys = StableLinear()
    drawn = plot_region_of_attraction(
        sys, region_of_attraction(sys), basin=True, show=False
    )
    basin, boundary = drawn.spec.panels[0].layers[:2]
    assert basin.z.shape == (9, 9) and np.all(basin.z)
    assert boundary.z.shape == (21, 21)


A = np.array([[0.0, 1.0], [-1.0, -0.5]])
B = np.array([[0.0], [1.0]])
Q = np.diag([1.0, 2.0])
R = np.array([[0.5]])


def test_backward_step_integrates_the_control_equation():
    R_inv = np.linalg.inv(R)
    S_f = np.diag([3.0, 1.0])
    dt = 0.7

    # -dS/dt = S A + Aᵀ S − S B R⁻¹ Bᵀ S + Q, from S(t_f) back to S(t_f − dt)
    def rhs(tau, s):
        S = s.reshape(2, 2)
        return (S @ A + A.T @ S - S @ B @ R_inv @ B.T @ S + Q).ravel()

    reference = solve_ivp(rhs, (0.0, dt), S_f.ravel(), rtol=1e-11, atol=1e-13).y[:, -1]
    S = riccati_step(A, B, Q, R_inv, S_f, dt)
    np.testing.assert_allclose(S, reference.reshape(2, 2), rtol=1e-7, atol=1e-9)


def test_the_region_stops_at_the_unstable_equilibria():
    class Cubic(DynamicSystem):  # ẋ = −x + x³: the basin of 0 is |x| < 1
        def f(self, x, u, t=0, params=None):
            return -x + x**3

    sys = Cubic(1)
    sys.state.lower, sys.state.upper = np.array([-3.0]), np.array([3.0])
    assert 0.9 < region_of_attraction(sys).half_width[0] < 1.01


@pytest.mark.parametrize("lower, upper", [(-0.1, 5.0), (-5.0, 0.1)])
def test_the_region_stays_in_the_state_box(lower, upper):
    sys = LTISystem([[-1.0]], [[1.0]], [[1.0]], [[0.0]])
    sys.state.lower, sys.state.upper = np.array([lower]), np.array([upper])
    region = region_of_attraction(sys, n_samples=200)
    np.testing.assert_allclose(region.half_width, 0.1, rtol=1e-6)
