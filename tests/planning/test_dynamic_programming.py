"""Value iteration."""

import unittest

import numpy as np
import pytest

from minilink.core.costs import QuadraticCost
from minilink.core.system import DynamicSystem
from minilink.planning import DynamicProgrammingPlanner
from minilink.planning.dynamic_programming import dp_jax, plotting
from minilink.planning.dynamic_programming.discretizer import StateSpaceGrid
from minilink.planning.dynamic_programming.lookup_policy import LookupPolicy
from minilink.planning.problems import PlanningProblem
from tests.helpers import GRID, regulation


class DoubleIntegrator(DynamicSystem):
    """Minimal double integrator: dx = [x[1], u[0]]."""

    def __init__(self):
        super().__init__(state_dim=2, input_dim=1, output_dim=2, expose_state=True)
        self.state.lower = np.array([-3.0, -3.0])
        self.state.upper = np.array([3.0, 3.0])
        self.inputs["u"].lower = np.array([-1.0])
        self.inputs["u"].upper = np.array([1.0])

    def f(self, x, u, t=0, params=None):
        return np.array([x[1], u[0]])


def make_problem():
    sys = DoubleIntegrator()
    cost = QuadraticCost.from_system(sys, x_bar=np.zeros(2))
    return PlanningProblem(sys, cost=cost, U=sys.input_box)


def make_pendulum_problem():
    from minilink.dynamics.catalog.pendulum.pendulum import Pendulum

    sys = Pendulum()
    sys.state.lower = np.array([-2.0, -2.0])
    sys.state.upper = np.array([2.0, 2.0])
    sys.inputs["u"].lower = np.array([-1.0])
    sys.inputs["u"].upper = np.array([1.0])
    return PlanningProblem(sys, cost=QuadraticCost.from_system(sys), U=sys.input_box)


# The backward step's engines: the loop, the table on NumPy, the table on JAX
ENGINES = {
    "loop": dict(method="loop"),
    "numpy": dict(method="table", backend="numpy"),
    "jax": dict(method="table", backend="jax"),
}


def solve(
    problem, *, precompute=True, record_history=False, x_grid=(31, 31), **opt_kwargs
):
    grid = StateSpaceGrid(
        problem, x_grid=x_grid, u_grid=(7,), dt=0.1, precompute=precompute
    )
    options = dict(gamma=0.95, tol=0.001, max_iterations=400, **opt_kwargs)
    planner = DynamicProgrammingPlanner(problem, grid=grid, **options)
    planner.solve(record_history=record_history)
    return (planner, planner.last_solution.record)


class TestStateSpaceGrid(unittest.TestCase):
    def test_nearest_lookups(self):
        grid = StateSpaceGrid(make_problem(), x_grid=(7, 7), u_grid=(5,), dt=0.1)
        node = grid.nearest_node([0.0, 0.0])
        self.assertTrue(np.allclose(grid.states[node], [0.0, 0.0]))
        action = grid.nearest_action([1.0])
        self.assertTrue(np.allclose(grid.inputs[action], [1.0]))

    def test_infinite_bounds_raise(self):
        sys = DoubleIntegrator()
        sys.state.upper = np.array([np.inf, 3.0])
        problem = PlanningProblem(sys, U=sys.input_box)
        with self.assertRaises(ValueError):
            StateSpaceGrid(problem, x_grid=(5, 5), u_grid=(3,), dt=0.1)


class TestControllerAndEvaluation(unittest.TestCase):
    def test_policy_evaluation_matches_optimal_value(self):
        problem = make_problem()
        planner, result = solve(problem)
        controller = LookupPolicy(planner.grid, result.pi)
        J_pi = planner.evaluate_policy(controller.action).params["values"].reshape(-1)
        failure_cost = planner.out_of_bound_cost
        feasible = result.J < 0.5 * failure_cost  # The cells clear of the failure_cost
        self.assertLess(np.max(np.abs(J_pi[feasible] - result.J[feasible])), 0.05)


class TestJaxPrecompute(unittest.TestCase):
    def _pendulum_grid(self):
        import pytest

        pytest.importorskip("jax")
        problem = make_pendulum_problem()
        grid = StateSpaceGrid(problem, x_grid=(11, 11), u_grid=(5,), dt=0.1)
        return (problem, grid)

    def test_jax_g_table_matches_numpy(self):
        problem, grid = self._pendulum_grid()
        np_planner = DynamicProgrammingPlanner(problem, grid=grid, backend="numpy")
        jax_planner = DynamicProgrammingPlanner(problem, grid=grid, backend="jax")
        G_np = np_planner.running_cost_table(0.0)
        G_jax = dp_jax.running_cost_table(jax_planner, 0.0)
        self.assertTrue(np.allclose(G_np, G_jax))


class TestBackends(unittest.TestCase):
    def test_the_loop_is_a_method_and_runs_on_numpy_only(self):
        problem = make_problem()
        grid = dict(x_grid=(5, 5), u_grid=(3,), dt=0.1)
        planner = DynamicProgrammingPlanner(problem, method="loop", **grid)
        self.assertEqual((planner.method, planner.backend), ("loop", "numpy"))
        with self.assertRaisesRegex(ValueError, "method='table' on JAX"):
            DynamicProgrammingPlanner(problem, method="loop", backend="jax", **grid)
        with self.assertRaisesRegex(ValueError, "Unknown backend 'loop'"):
            DynamicProgrammingPlanner(problem, backend="loop", **grid)

    def test_jax_one_sweep_at_a_time_matches_the_device_loop(self):
        """verbose or record_history run the JAX sweeps one at a time, to the same result."""
        import contextlib
        import io

        import pytest

        pytest.importorskip("jax")
        problem = make_pendulum_problem()

        def jax_solve(**workflow):
            grid = StateSpaceGrid(
                problem,
                x_grid=(21, 21),
                u_grid=(5,),
                dt=0.1,
                precompute=False,
            )
            planner = DynamicProgrammingPlanner(
                problem, grid=grid, backend="jax", gamma=0.95, tol=0.01
            )
            stdout = io.StringIO()
            with contextlib.redirect_stdout(stdout):
                planner.solve(**workflow)
            return planner.last_solution.record, stdout.getvalue()

        device, _ = jax_solve()
        recorded, _ = jax_solve(record_history=True)
        reported, report = jax_solve(verbose=True)

        for result in (recorded, reported):
            self.assertEqual(result.n_iterations, device.n_iterations)
            np.testing.assert_allclose(result.J, device.J, rtol=1e-12, atol=1e-9)
            np.testing.assert_array_equal(result.pi, device.pi)
        self.assertEqual(len(recorded.history), recorded.n_iterations + 1)
        self.assertIn("Bellman equation solved!", report)

    def test_time_varying_dynamics_on_a_grid_rebuilt_each_sweep(self):
        """precompute=False rebuilds the tables at each sweep's time: loop and table agree."""

        class DrivenIntegrator(DoubleIntegrator):
            def f(self, x, u, t=0, params=None):
                return np.array([x[1], u[0] + 0.5 * np.sin(2.0 * t)])

        sys = DrivenIntegrator()
        cost = QuadraticCost.from_system(sys, x_bar=np.zeros(2))

        def receding(backend, tf):
            # The sweeps end at the problem's t0 + horizon
            problem = PlanningProblem(
                sys, cost=cost, U=sys.input_box, horizon=1.0, t0=tf - 1.0
            )
            grid = StateSpaceGrid(
                problem,
                x_grid=(15, 15),
                u_grid=(5,),
                dt=0.1,
                precompute=False,
            )
            planner = DynamicProgrammingPlanner(problem, grid=grid, **ENGINES[backend])
            planner.solve_steps(6)
            return planner.last_solution.record

        loop = receding("loop", tf=1.0)
        table = receding("numpy", tf=1.0)
        np.testing.assert_allclose(loop.J, table.J)
        np.testing.assert_array_equal(loop.pi, table.pi)

        # The sweeps read the time: another horizon gives another cost-to-go
        shifted = receding("numpy", tf=0.0)
        self.assertFalse(np.allclose(shifted.J, table.J))


@pytest.mark.jax
@pytest.mark.parametrize("interpolation", ["linear", "nearest"])
def test_a_forced_pendulum_has_one_cost_to_go_on_numpy_and_jax(interpolation):
    """precompute=False on a finite horizon: both engines build each stage's tables at its time."""
    pytest.importorskip("jax")
    from minilink import Pendulum
    from minilink.core.backends import array_module

    class ForcedPendulum(Pendulum):
        def f(self, x, u, t=0.0, params=None):
            xp = array_module(x, t)
            return super().f(x, u + 2.0 * xp.sin(3.0 * t), t, params)

    plant = ForcedPendulum()
    plant.inputs["u"].lower = np.array([-5.0])
    plant.inputs["u"].upper = np.array([5.0])
    problem = PlanningProblem(
        plant,
        cost=QuadraticCost.from_system(plant),
        X=plant.state.box,
        U=plant.input_box,
        horizon=1.0,
        t0=0.7,
    )

    records = {}
    for backend in ("numpy", "jax"):
        grid = StateSpaceGrid(
            problem, x_grid=(11, 11), u_grid=(5,), dt=0.1, precompute=False
        )
        planner = DynamicProgrammingPlanner(
            problem, grid=grid, backend=backend, interpolation=interpolation
        )
        records[backend] = planner.solve().record

    for on_numpy, on_jax in zip(records["numpy"].schedule, records["jax"].schedule):
        np.testing.assert_allclose(on_jax, on_numpy, rtol=1e-9)
    assert records["jax"].frozen_at is None


class TestDynamicProgrammingPlotting(unittest.TestCase):
    def test_cost2go_colour_scale_tops_at_the_failure_cost_of_leaving(self):
        import matplotlib

        matplotlib.use("Agg")
        planner, _ = solve(make_problem(), out_of_bound_cost=50.0)
        ax = planner.plot_cost_to_go(show=False).axes
        self.assertEqual(ax.collections[0].get_clim()[1], 50.0)

        # An explicit jmax wins, and an infinite one hands the scale back to Matplotlib
        ax = planner.plot_cost_to_go(jmax=10.0, show=False).axes
        self.assertEqual(ax.collections[0].get_clim()[1], 10.0)
        ax = planner.plot_cost_to_go(jmax=np.inf, show=False).axes
        self.assertEqual(
            ax.collections[0].get_clim()[1],
            float(np.max(planner.last_solution.record.J)),
        )

    def test_animate_cost_to_go_colours_up_to_jmax(self):
        import matplotlib

        matplotlib.use("Agg")
        import matplotlib.pyplot as plt

        planner, result = solve(make_problem(), record_history=True)
        for jmax, top in ((7.0, 7.0), (None, float(np.max(result.history[-1][1])))):
            with self.subTest(jmax=jmax):
                plt.close("all")
                animation = plotting.animate_cost_to_go(
                    planner.grid, result, jmax=jmax, show=False
                )
                fig = plt.gcf()
                self.assertEqual(fig.axes[0].collections[0].get_clim(), (0.0, top))
                fig.canvas.draw()  # the first frame: the animation has rendered
                del animation
                plt.close(fig)

    def test_the_sweep_animations_draw_into_axes_and_refuse_another_renderer(self):
        import matplotlib

        matplotlib.use("Agg")
        import matplotlib.pyplot as plt

        planner, result = solve(make_problem(), record_history=True)
        for animate in (plotting.animate_cost_to_go, plotting.animate_control_law):
            with self.subTest(animate=animate.__name__):
                fig, ax = plt.subplots()
                drawn = animate(planner.grid, result, ax=ax)
                self.assertIs(drawn.figure, fig)
                with self.assertRaisesRegex(ValueError, "matplotlib alone"):
                    animate(planner.grid, result, renderer="plotly")
                plt.close(fig)

    def test_policy_evaluation_rejects_undeclared_block(self):
        from minilink.blocks.basic import Integrator

        planner, _ = solve(make_problem())
        with self.assertRaisesRegex(ValueError, "reads the state"):
            planner.evaluate_policy(Integrator())


class TestPolicyEvaluationField(unittest.TestCase):
    def test_the_policys_cost_to_go_is_a_grid_field_drawn_by_the_planner(self):
        import matplotlib

        matplotlib.use("Agg")
        from minilink.core.fields import GridField

        problem = make_problem()
        planner, result = solve(problem)
        J_pi = planner.evaluate_policy(planner.controller)
        self.assertIsInstance(J_pi, GridField)
        self.assertEqual(J_pi.method, planner.interpolation)
        x = np.zeros(2)
        self.assertAlmostEqual(
            float(J_pi(x)),
            float(planner.grid.interpolate(J_pi.params["values"].reshape(-1), [x])[0]),
        )
        # Past the grid, the failure cost, as on the solution's cost-to-go
        self.assertEqual(float(J_pi(np.array([1e3, 0.0]))), planner.out_of_bound_cost)
        drawn = planner.plot_cost_to_go(field=J_pi, jmax=10.0, show=False)
        self.assertIsNotNone(drawn.figure)
        J = J_pi.params["values"].reshape(-1)
        fig = planner.grid.plot_cost_to_go(J, is_3d=True, show=False).figure
        self.assertIsNotNone(fig)


class TestDpOneObjectSetup(unittest.TestCase):
    """DynamicProgrammingPlanner builds its grid from x_grid / u_grid / dt."""

    def test_success_reports_convergence(self):
        from minilink.planning.dynamic_programming.dp import DynamicProgrammingPlanner

        problem = make_problem()
        capped = DynamicProgrammingPlanner(
            problem, x_grid=(11, 11), u_grid=(3,), dt=0.05, max_iterations=2
        ).solve()
        self.assertFalse(capped.success)
        self.assertIn("max_iterations", str(capped.record))
        self.assertEqual(capped.record.n_iterations, 2)

        planner = DynamicProgrammingPlanner(
            problem, x_grid=(11, 11), u_grid=(3,), dt=0.05, tol=1.0, max_iterations=500
        )
        converged = planner.solve()
        self.assertTrue(converged.success)
        self.assertIn("converged", str(converged.record))
        self.assertLessEqual(converged.record.delta, 1.0)
        # the solution is the pair: the greedy lookup law and the interpolated cost-to-go
        self.assertIs(converged.controller, planner.controller)
        self.assertEqual(
            converged.cost_to_go(problem.x0), planner.cost_to_go(problem.x0)
        )
        self.assertIsNone(converged.trajectory)  # not rolled out unless asked

        fixed = DynamicProgrammingPlanner(
            problem, x_grid=(11, 11), u_grid=(3,), dt=0.05
        ).solve_steps(3)
        self.assertTrue(fixed.success)
        self.assertEqual(fixed.record.n_iterations, 3)
        self.assertEqual(fixed.dt, 0.05)  # the grid's step, the one its score runs on
        self.assertIsNone(fixed.trajectory)  # a feedback law: no plan


def exit_failure_cost(x, t):
    """A failure_cost of leaving that grows with the exit state: 200 + 50 |x|^2."""
    return 200.0 + 50.0 * (x[0] ** 2 + x[1] ** 2)


class TestInfeasibleCostPrice(unittest.TestCase):
    """Value iteration's out_of_bound_cost(x, t) failure costs each inadmissible pair at its successor."""

    def planner(self, failure_cost, backend="numpy", **kwargs):
        return DynamicProgrammingPlanner(
            make_pendulum_problem(),
            out_of_bound_cost=failure_cost,
            x_grid=(11, 11),
            u_grid=(5,),
            dt=0.1,
            gamma=0.95,
            tol=1e-3,
            max_iterations=200,
            **ENGINES[backend],
            **kwargs,
        )

    def test_numpy_table_charges_the_failure_cost_of_each_successor(self):
        planner = self.planner(exit_failure_cost)
        self.assertIs(planner.out_of_bound_cost, exit_failure_cost)
        x_next, action_ok, x_next_ok = planner.grid.transition(0.0)
        inadmissible = ~(action_ok & x_next_ok)
        self.assertTrue(np.any(inadmissible))

        G = planner.running_cost_table(0.0)
        expected = [exit_failure_cost(x, 0.0) for x in x_next[inadmissible]]
        np.testing.assert_allclose(G[inadmissible], expected)

        # A scalar failure_cost (an int like a float) keeps the scalar table
        scalar = self.planner(500)
        self.assertEqual(scalar.out_of_bound_cost, 500.0)
        G_scalar = scalar.running_cost_table(0.0)
        np.testing.assert_array_equal(G_scalar[~inadmissible], G[~inadmissible])
        self.assertTrue(np.all(G_scalar[inadmissible] == 500.0))

    def test_jax_table_charges_the_failure_cost(self):
        import pytest

        pytest.importorskip("jax")
        numpy_planner = self.planner(exit_failure_cost)
        jax_planner = self.planner(exit_failure_cost, "jax")
        G_np = numpy_planner.running_cost_table(0.0)
        G_jax = dp_jax.running_cost_table(jax_planner, 0.0)
        np.testing.assert_allclose(G_jax, G_np)

        numpy_planner.solve()
        jax_planner.solve()
        np.testing.assert_allclose(
            jax_planner.last_solution.record.J, numpy_planner.last_solution.record.J
        )
        self.assertLess(np.max(jax_planner.last_solution.record.J), 1.0e3)


def test_the_grid_and_its_planner_read_one_owner_of_the_sets():
    """A grid built on another problem's X or U is refused; a copy sharing the sets is accepted."""
    from minilink.core.sets import BoxSet

    problem = make_problem()
    grid = StateSpaceGrid(problem, x_grid=(5, 5), u_grid=(3,), dt=0.1)

    # The same sets on a derived problem: one owner still
    same_sets = problem.replace(discount_rate=0.5)
    DynamicProgrammingPlanner(same_sets, grid=grid)

    # Other sets: the loop and table engines, and the policy evaluation, would
    # read two owners
    other = problem.replace(U=BoxSet([-0.5], [0.5]))
    with pytest.raises(ValueError, match="another problem's X or U"):
        DynamicProgrammingPlanner(other, grid=grid)


def test_a_plot_of_several_slices_is_one_record_of_panels_side_by_side():
    planner, _ = solve(make_problem())
    both = planner.plot_cost_to_go(x_axis=[0, 1], y_axis=[1, 0], show=False)
    assert len(both.spec.panels) == 2 and len(both.axes) == 2
    laws = planner.plot_control_law(x_axis=[0, 1], y_axis=[1, 0], show=False)
    assert len(laws.spec.panels) == 2
    import matplotlib.pyplot as plt

    plt.close("all")


def _edge_problem():
    from minilink import Pendulum, PlanningProblem, QuadraticCost

    plant = Pendulum()
    plant.inputs["u"].lower[0], plant.inputs["u"].upper[0] = -2.0, 2.0
    return PlanningProblem(
        plant,
        cost=QuadraticCost.from_system(plant),
        x0=np.zeros(2),
        U=plant.input_box,
        X=plant.state.box,
    )


def test_clean_infeasible_set_flags_within_a_relative_tolerance_of_the_penalty():
    """``tol`` is relative to the penalty: ``J > (1 − tol) INF`` is pinned to ``INF`` and the nominal action."""
    from minilink.planning import DynamicProgrammingPlanner

    planner = DynamicProgrammingPlanner(
        _edge_problem(), x_grid=[15, 15], u_grid=[5], dt=0.1, max_iterations=30
    )
    record = planner.solve().record
    INF = planner.out_of_bound_cost
    record.J[0] = (1.0 - 1e-7) * INF
    record.J[1] = (1.0 - 1e-5) * INF

    planner.clean_infeasible_set(record=record)

    assert record.J[0] == INF
    assert record.J[1] == (1.0 - 1e-5) * INF


def test_a_planner_reused_at_another_horizon_sweeps_that_many_times():
    pytest.importorskip("jax")

    planner = DynamicProgrammingPlanner(regulation(), backend="jax", **GRID)
    planner.solve_steps(2)
    reused = planner.solve_steps(9).record.J
    fresh = DynamicProgrammingPlanner(regulation(), backend="numpy", **GRID)
    np.testing.assert_allclose(reused, fresh.solve_steps(9).record.J, rtol=1e-6)
