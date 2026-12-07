"""Value iteration: grid, planner backends, lookup controller and policy evaluation."""

import unittest

import numpy as np
import pytest

from minilink.core.costs import QuadraticCost, TimeCost
from minilink.core.diagram import DiagramSystem
from minilink.core.system import DynamicSystem
from minilink.planning.dynamic_programming import dp_jax, plotting
from minilink.planning.dynamic_programming.approximation import (
    LinearApproximator,
    QuadraticFeatures,
    RadialBasisFeatures,
)
from minilink.planning.dynamic_programming.discretizer import StateSpaceGrid
from minilink.planning.dynamic_programming.dp import (
    DynamicProgrammingPlanner,
)
from minilink.planning.dynamic_programming.lookup_policy import LookupPolicy
from minilink.planning.planner import require_solution
from minilink.planning.problems import PlanningProblem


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


def solve(problem, *, precompute=True, record_history=False, **opt_kwargs):
    grid = StateSpaceGrid(
        problem, x_grid=(31, 31), u_grid=(7,), dt=0.1, precompute=precompute
    )
    options = dict(gamma=0.95, tol=0.001, max_iterations=400, **opt_kwargs)
    planner = DynamicProgrammingPlanner(problem, grid=grid, **options)
    planner.solve(record_history=record_history)
    return (planner, planner.last_solution.record)


class TestStateSpaceGrid(unittest.TestCase):
    def test_ensure_jax_transition_builds_deferred_grid(self):
        import pytest

        pytest.importorskip("jax")
        problem = make_pendulum_problem()
        grid = StateSpaceGrid(
            problem, x_grid=(11, 11), u_grid=(5,), dt=0.1, precompute=False
        )
        self.assertFalse(grid.precomputed)
        DynamicProgrammingPlanner(
            problem,
            grid=grid,
            backend="jax",
            max_iterations=1,
        )
        self.assertTrue(grid.precomputed)
        self.assertEqual(grid.x_next.shape, (121, 5, 2))

    def test_jax_precompute_matches_numpy(self):
        import pytest

        pytest.importorskip("jax")
        from minilink.dynamics.catalog.pendulum.pendulum import Pendulum

        sys = Pendulum()
        sys.state.lower = np.array([-2.0, -2.0])
        sys.state.upper = np.array([2.0, 2.0])
        sys.inputs["u"].lower = np.array([-1.0])
        sys.inputs["u"].upper = np.array([1.0])
        problem = PlanningProblem(
            sys,
            cost=QuadraticCost.from_system(sys),
            U=sys.input_box,
        )
        grid_np = StateSpaceGrid(problem, x_grid=(11, 11), u_grid=(5,), dt=0.1)
        grid_jax = StateSpaceGrid(
            problem,
            x_grid=(11, 11),
            u_grid=(5,),
            dt=0.1,
            precompute_backend="jax",
        )
        self.assertTrue(np.allclose(grid_np.x_next, grid_jax.x_next))
        self.assertTrue(np.array_equal(grid_np.action_ok, grid_jax.action_ok))
        self.assertTrue(np.array_equal(grid_np.x_next_ok, grid_jax.x_next_ok))

    def test_dimensions_and_meshgrid_order(self):
        grid = StateSpaceGrid(make_problem(), x_grid=(5, 4), u_grid=(3,), dt=0.1)
        self.assertEqual(grid.n_nodes, 20)
        self.assertEqual(grid.n_actions, 3)
        self.assertEqual(grid.states.shape, (20, 2))
        values = np.arange(grid.n_nodes, dtype=float)
        self.assertTrue(np.array_equal(grid.grid_from_array(values).ravel(), values))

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


class TestValueIteration(unittest.TestCase):
    def test_converges(self):
        planner, result = solve(make_problem())
        self.assertLess(result.delta, 0.001)
        self.assertGreater(result.n_iterations, 1)

    def test_value_zero_at_goal_and_grows_with_distance(self):
        planner, result = solve(make_problem())
        grid = planner.grid
        goal = grid.nearest_node([0.0, 0.0])
        near = grid.nearest_node([0.5, 0.0])
        far = grid.nearest_node([2.0, 0.0])
        self.assertAlmostEqual(result.J[goal], 0.0, places=4)
        self.assertLess(result.J[near], result.J[far])

    def test_greedy_action_opposes_error(self):
        planner, result = solve(make_problem())
        grid = planner.grid
        for x, sign in [
            ([2.0, 0.0], -1),
            ([-2.0, 0.0], 1),
            ([0.0, 2.0], -1),
            ([0.0, -2.0], 1),
        ]:
            u = grid.inputs[result.pi[grid.nearest_node(x)]][0]
            self.assertEqual(np.sign(u), sign)

    def test_solve_steps_runs_fixed_count(self):
        problem = make_problem()
        grid = StateSpaceGrid(problem, x_grid=(21, 21), u_grid=(5,), dt=0.1)
        planner = DynamicProgrammingPlanner(problem, grid=grid)
        planner.solve_steps(5)
        result = planner.last_solution.record
        self.assertEqual(result.n_iterations, 5)

    def test_out_of_bound_penalty_and_cleanup(self):
        planner, result = solve(make_problem())
        penalty = planner.out_of_bound_cost
        flagged = (1.0 - 1e-6) * penalty
        self.assertTrue(np.any(result.J > flagged))
        planner.clean_infeasible_set()
        self.assertTrue(np.all(result.J[result.J > flagged] == penalty))

    def test_memory_mode_parity(self):
        problem = make_problem()
        _, fast = solve(problem, precompute=True)
        _, slow = solve(problem, precompute=False)
        self.assertTrue(np.allclose(fast.J, slow.J))
        self.assertTrue(np.array_equal(fast.pi, slow.pi))

    def test_deterministic(self):
        problem = make_problem()
        _, a = solve(problem)
        _, b = solve(problem)
        self.assertTrue(np.array_equal(a.J, b.J))
        self.assertTrue(np.array_equal(a.pi, b.pi))

    def test_record_history(self):
        planner, result = solve(make_problem(), record_history=True)
        self.assertEqual(len(result.history), result.n_iterations + 1)


class TestControllerAndEvaluation(unittest.TestCase):
    def test_the_controller_is_the_solutions_and_a_variant_is_built_from_the_tables(
        self,
    ):
        problem = make_problem()
        planner = DynamicProgrammingPlanner(
            problem, x_grid=(11, 11), u_grid=(3,), dt=0.1, max_iterations=20
        )
        planner.solve()
        self.assertIs(planner.controller, require_solution(planner).controller)
        nearest = LookupPolicy(
            planner.grid, planner.last_solution.record.pi, interpolation="nearest"
        )
        self.assertIsNot(nearest, planner.controller)
        np.testing.assert_array_equal(nearest.pi, planner.last_solution.record.pi)

    def test_verbs_before_solve_raise_the_no_solution_error(self):
        planner = DynamicProgrammingPlanner(
            make_problem(), x_grid=(5, 5), u_grid=(3,), dt=0.1
        )
        verbs = {
            "cost_to_go": lambda: planner.cost_to_go([0.0, 0.0]),
            "controller": lambda: planner.controller,
            "plot_cost_to_go": planner.plot_cost_to_go,
            "plot_control_law": planner.plot_control_law,
            "animate_cost_to_go": planner.animate_cost_to_go,
            "animate_control_law": planner.animate_control_law,
            "clean_infeasible_set": planner.clean_infeasible_set,
        }
        for name, verb in verbs.items():
            with self.subTest(verb=name):
                with self.assertRaisesRegex(ValueError, "No solution"):
                    verb()

    def test_closed_loop_reaches_goal(self):
        problem = make_problem()
        planner, result = solve(problem)
        planner.clean_infeasible_set()
        controller = LookupPolicy(planner.grid, result.pi)
        plant = problem.sys
        plant.x0 = np.array([2.0, 0.0])
        diagram = DiagramSystem()
        diagram.add_subsystem(controller, "controller")
        diagram.add_subsystem(plant, "plant")
        diagram.connect("plant", "x", "controller", "x")
        diagram.connect("controller", "u", "plant", "u")
        traj = diagram.compute_trajectory(tf=8.0, verbose=False)
        self.assertLess(np.linalg.norm(traj.x[:, -1]), 0.3)

    def test_policy_evaluation_matches_optimal_value(self):
        problem = make_problem()
        planner, result = solve(problem)
        controller = LookupPolicy(planner.grid, result.pi)
        J_pi = planner.evaluate_policy(controller.action).params["values"].reshape(-1)
        failure_cost = planner.out_of_bound_cost
        feasible = result.J < 0.5 * failure_cost  # The cells clear of the failure_cost
        self.assertLess(np.max(np.abs(J_pi[feasible] - result.J[feasible])), 0.05)

    def test_the_failure_cost_covers_the_sum_over_the_sweeps_horizon(self):
        from minilink.planning.dynamic_programming.discretizer import StateSpaceGrid
        from minilink.planning.dynamic_programming.dp import grid_failure_cost

        # An infinite horizon sweeps to convergence: Σₖ γᵏ dt = dt / (1 − γ); a finite
        # one sweeps N = tf / dt times: Σ_{k<N} γᵏ dt = dt (1 − γᴺ) / (1 − γ)
        sys = DoubleIntegrator()
        X, U = sys.state.box, sys.input_box.box
        cost = QuadraticCost.from_system(sys, x_bar=np.zeros(2))
        g_max = cost.g_max(X, U)
        for tf, N in ((np.inf, np.inf), (2.0, 20)):
            problem = PlanningProblem(
                sys, cost=cost, horizon=tf, X=sys.state.box, U=sys.input_box
            )
            grid = StateSpaceGrid(problem, x_grid=(3, 3), u_grid=(3,), dt=0.1)
            failure_cost = grid_failure_cost(grid, 0.9)
            self.assertGreaterEqual(
                failure_cost, g_max * 0.1 * (1.0 - 0.9**N) / (1.0 - 0.9) * (1 - 1e-12)
            )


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

    def test_jax_j0_matches_numpy(self):
        problem, grid = self._pendulum_grid()
        np_planner = DynamicProgrammingPlanner(problem, grid=grid, backend="numpy")
        jax_planner = DynamicProgrammingPlanner(problem, grid=grid, backend="jax")
        J0_np = np_planner.terminal_cost(0.0)
        J0_jax = dp_jax.terminal_cost(jax_planner, 0.0)
        self.assertTrue(np.allclose(J0_np, J0_jax))

    def test_jax_time_cost_g_table_matches_numpy(self):
        import pytest

        pytest.importorskip("jax")
        from minilink.dynamics.catalog.pendulum.pendulum import Pendulum

        sys = Pendulum()
        sys.state.lower = np.array([-2.0, -2.0])
        sys.state.upper = np.array([2.0, 2.0])
        sys.inputs["u"].lower = np.array([-1.0])
        sys.inputs["u"].upper = np.array([1.0])
        problem = PlanningProblem(
            sys,
            cost=TimeCost.from_system(sys, radius=0.1),
            U=sys.input_box,
        )
        grid = StateSpaceGrid(
            problem, x_grid=(11, 11), u_grid=(5,), dt=0.1, precompute=False
        )
        DynamicProgrammingPlanner(
            problem,
            grid=grid,
            backend="jax",
            max_iterations=1,
        )
        np_planner = DynamicProgrammingPlanner(problem, grid=grid, backend="numpy")
        jax_planner = DynamicProgrammingPlanner(problem, grid=grid, backend="jax")
        G_np = np_planner.running_cost_table(0.0)
        G_jax = dp_jax.running_cost_table(jax_planner, 0.0)
        self.assertTrue(np.allclose(G_np, G_jax))


class TestBackends(unittest.TestCase):
    @pytest.mark.slow
    def test_loop_matches_numpy(self):
        problem = make_problem()
        _, loop = solve(problem, method="loop")
        _, vectorized = solve(problem, backend="numpy")
        self.assertTrue(np.allclose(loop.J, vectorized.J))
        self.assertTrue(np.array_equal(loop.pi, vectorized.pi))

    def test_the_loop_is_a_method_and_runs_on_numpy_only(self):
        problem = make_problem()
        grid = dict(x_grid=(5, 5), u_grid=(3,), dt=0.1)
        planner = DynamicProgrammingPlanner(problem, method="loop", **grid)
        self.assertEqual((planner.method, planner.backend), ("loop", "numpy"))
        with self.assertRaisesRegex(ValueError, "method='table' on JAX"):
            DynamicProgrammingPlanner(problem, method="loop", backend="jax", **grid)
        with self.assertRaisesRegex(ValueError, "Unknown backend 'loop'"):
            DynamicProgrammingPlanner(problem, backend="loop", **grid)

    def test_jax_matches_numpy(self):
        import pytest

        pytest.importorskip("jax")
        problem = make_pendulum_problem()
        _, vectorized = solve(problem, backend="numpy", precompute=False)
        _, jax_result = solve(problem, backend="jax", precompute=False)
        feasible = vectorized.J < 100000.0
        gap = np.max(np.abs(jax_result.J[feasible] - vectorized.J[feasible]))
        self.assertLess(gap, 0.0001)
        self.assertGreater(np.mean(jax_result.pi == vectorized.pi), 0.98)

    def test_a_changed_option_rebuilds_the_cached_tables(self):
        """Solve, change an option the caches bake in, solve again: a fresh planner's tables."""
        cases = [("numpy", "out_of_bound_cost", 50.0)]
        try:
            import jax  # noqa: F401

            cases.append(("jax", "gamma", 0.9))
        except ModuleNotFoundError:
            pass
        problem = make_pendulum_problem()

        def planner_of(backend):
            grid = StateSpaceGrid(problem, x_grid=(11, 11), u_grid=(5,), dt=0.1)
            return DynamicProgrammingPlanner(
                problem, grid=grid, backend=backend, gamma=0.95
            )

        for backend, name, value in cases:
            with self.subTest(backend=backend):
                reused = planner_of(backend)
                reused.solve_steps(5)
                setattr(reused, name, value)
                reused.solve_steps(5)
                fresh = planner_of(backend)
                setattr(fresh, name, value)
                fresh.solve_steps(5)
                np.testing.assert_allclose(
                    reused.last_solution.record.J,
                    fresh.last_solution.record.J,
                    rtol=0,
                    atol=1e-12,
                )

    def test_value_iteration_is_the_algorithm_behind_every_verb(self):
        """solve_steps is value_iteration wrapped in a solution, on every backend."""
        backends = ["loop", "numpy"]
        try:
            import jax  # noqa: F401

            backends.append("jax")
        except ModuleNotFoundError:
            pass
        problem = make_pendulum_problem()
        for backend in backends:
            grid = StateSpaceGrid(
                problem,
                x_grid=(11, 11),
                u_grid=(5,),
                dt=0.1,
                precompute=False,
            )
            planner = DynamicProgrammingPlanner(
                problem,
                grid=grid,
                gamma=0.95,
                clean_infeasible=False,
                **ENGINES[backend],
            )
            sweeps = planner.value_iteration(4, stop_on_tol=False)
            solution = planner.solve_steps(4)
            self.assertEqual(sweeps["n_iterations"], 4, backend)
            np.testing.assert_array_equal(
                sweeps["J"], planner.last_solution.record.J, err_msg=backend
            )
            np.testing.assert_array_equal(sweeps["pi"], planner.last_solution.record.pi)
            self.assertTrue(solution.success)

    def test_jax_receding_horizon_matches_numpy(self):
        import pytest

        pytest.importorskip("jax")
        problem = make_pendulum_problem()
        results = {}
        for backend in ("numpy", "jax"):
            grid = StateSpaceGrid(
                problem,
                x_grid=(31, 31),
                u_grid=(7,),
                dt=0.1,
                precompute=False,
            )
            options = dict(backend=backend, gamma=0.95)
            planner = DynamicProgrammingPlanner(problem, grid=grid, **options)
            planner.solve_steps(15)
            results[backend] = planner.last_solution.record

        numpy_J, jax_J = results["numpy"].J, results["jax"].J
        self.assertEqual(results["jax"].n_iterations, 15)
        rel_gap = np.max(np.abs(jax_J - numpy_J) / np.maximum(np.abs(numpy_J), 1.0))
        self.assertLess(rel_gap, 1e-2)
        self.assertGreater(np.mean(results["jax"].pi == results["numpy"].pi), 0.98)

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


class TestDynamicProgrammingPlotting(unittest.TestCase):
    def test_plot_cost_to_go_smoke(self):
        import matplotlib

        matplotlib.use("Agg")
        planner, result = solve(make_problem())
        drawn = plotting.plot_cost_to_go(planner.grid, result.J, show=False)
        fig, ax = drawn.figure, drawn.axes
        self.assertIsNotNone(fig)
        self.assertIsNotNone(ax)

    def test_plot_policy_smoke(self):
        import matplotlib

        matplotlib.use("Agg")
        planner, result = solve(make_problem())
        drawn = plotting.plot_control_law(planner.grid, result.pi, show=False)
        fig, ax = drawn.figure, drawn.axes
        self.assertIsNotNone(fig)
        self.assertIsNotNone(ax)

    def test_planner_plot_delegates(self):
        import matplotlib

        matplotlib.use("Agg")
        problem = make_problem()
        planner, _ = solve(problem)
        result = planner.plot_cost_to_go(show=False)
        self.assertIsNotNone(result.figure)
        controller = planner.controller
        self.assertTrue(hasattr(controller, "action"))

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

    def test_batch_cost2go_draws_the_surfaces(self):
        import matplotlib

        matplotlib.use("Agg")
        import matplotlib.pyplot as plt

        planner, result = solve(make_problem())
        plt.close("all")
        plotting.plot_cost_to_go(
            planner.grid, result.J, x_axis=[0, 1], y_axis=[1, 0], is_3d=True, show=False
        )
        surfaces = [
            ax
            for num in plt.get_fignums()
            for ax in plt.figure(num).axes
            if ax.name == "3d"
        ]
        self.assertEqual(len(surfaces), 2)
        plt.close("all")

    def test_cost2go_colour_scale_has_no_default_for_a_charged_exit(self):
        self.assertIsNone(plotting.cost_scale_limit(exit_failure_cost))
        self.assertIsNone(plotting.cost_scale_limit(np.inf))
        self.assertEqual(plotting.cost_scale_limit(500), 500.0)

    def test_lookup_policy_smoke(self):
        planner, result = solve(make_problem())
        controller = LookupPolicy(planner.grid, result.pi)
        u = controller.action(planner.grid.states[0])
        self.assertEqual(u.shape, (1,))

    def test_plot_policy_trajectory_overlay(self):
        import matplotlib

        matplotlib.use("Agg")
        problem = make_problem()
        planner, result = solve(problem)
        planner.clean_infeasible_set()
        plant = problem.sys
        plant.x0 = np.array([2.0, 0.0])
        diagram = LookupPolicy(planner.grid, result.pi) @ plant
        trajectory = diagram.compute_trajectory(tf=8.0, verbose=False)
        ax = plotting.plot_control_law(
            planner.grid, result.pi, trajectory=trajectory, show=False
        ).axes
        self.assertGreaterEqual(len(ax.lines), 1)

    def test_lookup_controller_matmul_wires_state_feedback(self):
        problem = make_problem()
        planner, _ = solve(problem)
        diagram = planner.controller @ problem.sys
        self.assertEqual(diagram.connections["controller"]["x"], ("plant", "x"))
        self.assertEqual(diagram.connections["plant"]["u"], ("controller", "u"))
        self.assertNotIn("r", diagram.inputs)

    def test_lookup_controller_plot_control_law_smoke(self):
        import matplotlib

        matplotlib.use("Agg")
        problem = make_problem()
        planner, _ = solve(problem)
        controller = planner.controller
        res = controller.plot_control_law(grid_shape=(9, 9), show=False)
        self.assertIsNotNone(res.figure)

    def test_policy_evaluation_accepts_a_law_a_block_and_a_solution(self):
        problem = make_problem()
        planner, _ = solve(problem)
        controller = planner.controller
        J_callable = planner.evaluate_policy(controller.action).params["values"]
        J_block = planner.evaluate_policy(controller).params["values"]
        J_solution = planner.evaluate_policy(planner.last_solution).params["values"]
        np.testing.assert_allclose(J_block, J_callable)
        np.testing.assert_array_equal(J_solution, J_block)

    def test_policy_evaluation_rejects_undeclared_block(self):
        from minilink.blocks.basic import Integrator

        planner, _ = solve(make_problem())
        with self.assertRaisesRegex(ValueError, "reads the state"):
            planner.evaluate_policy(Integrator())


class TestFunctionApproximation(unittest.TestCase):
    def test_quadratic_features_recover_an_exact_quadratic(self):
        x_bar = np.array([1.0, -2.0])
        S = np.array([[2.0, 0.5], [0.5, 3.0]])
        b = np.array([0.3, -0.7])
        rng = np.random.default_rng(0)
        X = rng.uniform(-3.0, 3.0, size=(60, 2))
        dx = X - x_bar
        y = 4.0 + dx @ b + np.einsum("ij,jk,ik->i", dx, S, dx)

        features = QuadraticFeatures(x_bar)
        approx = LinearApproximator(features)
        w = approx.fit(X, y)

        c_hat, b_hat, S_hat = features.quadratic_form(w)
        self.assertAlmostEqual(c_hat, 4.0)
        np.testing.assert_allclose(b_hat, b, atol=1e-9)
        np.testing.assert_allclose(S_hat, S, atol=1e-9)
        np.testing.assert_allclose(approx(X), y, atol=1e-9)
        self.assertAlmostEqual(approx(X[0]), y[0])

    def test_radial_bases_on_a_grid_and_concatenation(self):
        rbf = RadialBasisFeatures.on_grid([-1.0, -1.0], [1.0, 1.0], (3, 5))
        self.assertEqual(rbf.n_features, 15)
        self.assertAlmostEqual(rbf.sigma, 1.0)  # largest mesh spacing
        self.assertAlmostEqual(rbf.phi(rbf.centers[4])[4], 1.0)
        both = QuadraticFeatures(np.zeros(2)) + rbf
        self.assertEqual(both.n_features, 6 + 15)
        self.assertEqual(both.matrix(rbf.centers).shape, (15, 21))

    def test_sgd_steps_move_toward_the_least_squares_weights(self):
        rng = np.random.default_rng(1)
        X = rng.uniform(-1.0, 1.0, size=(200, 1))
        y = 1.0 + 2.0 * X[:, 0]
        features = QuadraticFeatures(np.zeros(1))
        target = LinearApproximator(features).fit(X, y)

        online = LinearApproximator(features)
        for _ in range(20):
            for x_i, y_i in zip(X, y):
                online.sgd_step(x_i, y_i, eta=0.1)
        np.testing.assert_allclose(online.w, target, atol=1e-3)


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


class TestCostToGoInterpolation(unittest.TestCase):
    """The cost-to-go is read by the options' interpolation, linear by default."""

    def test_planner_solution_and_evaluator_follow_the_option(self):
        problem = make_problem()
        planner, result = solve(problem, interpolation="nearest")
        x = np.array([[0.13, -0.41]])
        nearest = float(planner.grid.interpolate(result.J, x, "nearest")[0])
        linear = float(planner.grid.interpolate(result.J, x, "linear")[0])
        self.assertNotEqual(nearest, linear)
        self.assertEqual(planner.cost_to_go(x[0]), nearest)
        self.assertEqual(planner.last_solution.cost_to_go(x[0]), nearest)
        self.assertEqual(planner.grid.field(result.J)(x[0]), linear)

        J_pi = planner.evaluate_policy(planner.controller)
        J = J_pi.params["values"].reshape(-1)
        self.assertEqual(J_pi.method, "nearest")
        self.assertEqual(
            float(J_pi(x[0])), float(planner.grid.interpolate(J, x, "nearest")[0])
        )

    def test_spline_is_refused_naming_cubic(self):
        """The cubic spline has one name, "cubic": "spline" is refused with it."""
        planner = DynamicProgrammingPlanner(
            make_problem(), x_grid=(5, 5), u_grid=(3,), dt=0.1, interpolation="spline"
        )
        J = np.zeros(planner.grid.n_nodes)
        x = np.zeros((1, 2))
        with self.assertRaisesRegex(ValueError, '"cubic"'):
            planner.solve()
        with self.assertRaisesRegex(ValueError, '"cubic"'):
            planner.grid.field(J, method="spline")
        with self.assertRaisesRegex(ValueError, '"cubic"'):
            planner.grid.interpolate(J, x, "spline")
        np.testing.assert_array_equal(planner.grid.interpolate(J, x, "cubic"), [0.0])


class TestDpOneObjectSetup(unittest.TestCase):
    """DynamicProgrammingPlanner builds its grid from x_grid / u_grid / dt."""

    def _problem(self):
        from minilink.dynamics.catalog.pendulum.pendulum import Pendulum

        plant = Pendulum()
        goal = np.array([np.pi, 0.0])
        return PlanningProblem(
            plant,
            cost=QuadraticCost.from_system(plant, Q=np.eye(2), R=np.eye(1), x_bar=goal),
            U=plant.input_box,
        )

    def test_shapes_and_dt_build_the_grid(self):
        from minilink.planning.dynamic_programming.dp import DynamicProgrammingPlanner

        planner = DynamicProgrammingPlanner(
            self._problem(), x_grid=(11, 11), u_grid=(3,), dt=0.05
        )
        self.assertEqual(planner.grid.x_grid_shape, (11, 11))
        self.assertEqual(planner.grid.u_grid_shape, (3,))
        self.assertAlmostEqual(planner.grid.dt, 0.05)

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

    def test_tf_is_the_problem_horizon_end(self):
        from minilink.planning.dynamic_programming.dp import DynamicProgrammingPlanner

        sys = DoubleIntegrator()
        cost = QuadraticCost.from_system(sys, x_bar=np.zeros(2))
        timed = PlanningProblem(sys, cost=cost, horizon=2.0, U=sys.input_box)
        planner = DynamicProgrammingPlanner(timed, x_grid=(5, 5), u_grid=(3,), dt=0.1)
        self.assertEqual(planner.tf, 2.0)
        later = DynamicProgrammingPlanner(
            timed.replace(t0=1.0), x_grid=(5, 5), u_grid=(3,), dt=0.1
        )
        self.assertEqual(later.tf, 3.0)  # t0 + horizon
        untimed = DynamicProgrammingPlanner(
            make_problem(), x_grid=(5, 5), u_grid=(3,), dt=0.1
        )
        self.assertEqual(untimed.tf, 0.0)

    def test_grid_and_shapes_are_exclusive(self):
        from minilink.planning.dynamic_programming.discretizer import StateSpaceGrid
        from minilink.planning.dynamic_programming.dp import DynamicProgrammingPlanner

        problem = self._problem()
        grid = StateSpaceGrid(problem, x_grid=(11, 11), u_grid=(3,), dt=0.05)
        with self.assertRaises(ValueError):
            DynamicProgrammingPlanner(problem, grid=grid, dt=0.05)
        with self.assertRaises(ValueError):
            DynamicProgrammingPlanner(problem, x_grid=(11, 11))


class TestCleanInfeasible(unittest.TestCase):
    """clean_infeasible runs after each DP solve."""

    def test_dp_solve_cleans_infeasible_by_default(self):
        planner, result = solve(make_problem())
        penalty = planner.out_of_bound_cost
        self.assertTrue(planner.clean_infeasible)
        saturated = result.J > (1.0 - 1e-6) * penalty
        self.assertTrue(np.all(result.J[saturated] == penalty))

    def test_dp_clean_infeasible_can_be_disabled(self):
        from minilink.planning.dynamic_programming.dp import DynamicProgrammingPlanner

        problem = make_problem()
        planner = DynamicProgrammingPlanner(
            problem,
            x_grid=(11, 11),
            u_grid=(3,),
            dt=0.05,
            max_iterations=5,
            clean_infeasible=False,
        )
        self.assertFalse(planner.clean_infeasible)
        from unittest import mock

        with mock.patch.object(
            DynamicProgrammingPlanner, "clean_infeasible_set"
        ) as cleanup:
            planner.solve()
        cleanup.assert_not_called()
        planner.clean_infeasible = True
        with mock.patch.object(
            DynamicProgrammingPlanner, "clean_infeasible_set"
        ) as cleanup:
            planner.solve()
        cleanup.assert_called_once()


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

    def test_a_given_mask_is_charged_as_given(self):
        for failure_cost in (300.0, exit_failure_cost):
            with self.subTest(failure_cost=failure_cost):
                planner = self.planner(failure_cost)
                grid = planner.grid
                g, cost_params = planner.problem.cost.g, planner.problem.cost.params
                x_next = grid.transition(0.0)[0]

                # Only the first pair is inadmissible, whatever the grid's own mask
                admissible = np.ones((grid.n_nodes, grid.n_actions), bool)
                admissible[0, 0] = False
                G = planner.running_cost_table(0.0, admissible)

                # The running cost of every pair, and the failure_cost on the masked one only
                expected = np.empty(admissible.shape)
                for s, x in enumerate(grid.states):
                    for a, u in enumerate(grid.inputs):
                        expected[s, a] = float(g(x, u, 0.0, cost_params)) * grid.dt
                expected[0, 0] = (
                    failure_cost(x_next[0, 0], 0.0)
                    if callable(failure_cost)
                    else failure_cost
                )
                np.testing.assert_allclose(G, expected)

    def test_a_constant_failure_cost_solves_like_the_scalar(self):
        for backend in ("numpy", "loop"):
            with self.subTest(backend=backend):
                scalar = self.planner(500.0, backend, clean_infeasible=False)
                constant = self.planner(
                    lambda x, t: 500.0, backend, clean_infeasible=False
                )
                scalar.solve_steps(30)
                constant.solve_steps(30)
                np.testing.assert_array_equal(
                    constant.last_solution.record.J, scalar.last_solution.record.J
                )
                np.testing.assert_array_equal(
                    constant.last_solution.record.pi, scalar.last_solution.record.pi
                )

    @pytest.mark.slow
    def test_loop_numpy_and_policy_evaluation_agree_on_the_failure_cost(self):
        table = self.planner(exit_failure_cost)
        loop = self.planner(exit_failure_cost, "loop")
        table.solve()
        loop.solve_steps(table.last_solution.record.n_iterations)
        np.testing.assert_allclose(
            loop.last_solution.record.J, table.last_solution.record.J
        )
        # the charged exits, not the 1e6 default, bound the cost-to-go
        self.assertLess(np.max(table.last_solution.record.J), 1.0e3)

        J_pi = table.evaluate_policy(table.controller.action).params["values"]
        J_pi = J_pi.reshape(-1)
        self.assertLess(np.max(np.abs(J_pi - table.last_solution.record.J)), 0.05)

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

    def test_jax_rejects_an_untraceable_failure_cost(self):
        import pytest

        pytest.importorskip("jax")
        planner = self.planner(lambda x, t: 100.0 + float(x[0] ** 2), "jax")
        with self.assertRaisesRegex(ValueError, "JAX-traceable"):
            planner.solve()


class TestDpFlatConstructor(unittest.TestCase):
    def test_flat_matches_options(self):
        sys = DoubleIntegrator()
        problem = PlanningProblem(
            sys=sys,
            x0=np.array([0.0, 0.0]),
            cost=QuadraticCost.from_system(sys),
            U=sys.input_box,
        )
        grid = StateSpaceGrid(problem, x_grid=(5, 5), u_grid=(3,), dt=0.1)
        nested = DynamicProgrammingPlanner(
            problem,
            grid=grid,
            gamma=0.9,
            tol=0.2,
            max_iterations=10,
        )
        flat = DynamicProgrammingPlanner(
            problem, grid=grid, gamma=0.9, tol=0.2, max_iterations=10
        )
        self.assertEqual(flat.gamma, nested.gamma)
        self.assertEqual(flat.tol, nested.tol)
        self.assertEqual(flat.max_iterations, nested.max_iterations)


def test_grid_exposes_the_boxes_it_spans():
    from minilink.planning.dynamic_programming.discretizer import StateSpaceGrid

    class DoubleIntegrator(DynamicSystem):
        def __init__(self):
            super().__init__(state_dim=2, input_dim=1, output_dim=2)
            self.state.lower = np.array([-2.0, -3.0])
            self.state.upper = np.array([2.0, 3.0])
            self.inputs["u"].lower = np.array([-1.0])
            self.inputs["u"].upper = np.array([1.0])

        def f(self, x, u, t=0, params=None):
            return np.array([x[1], u[0]])

    plant = DoubleIntegrator()
    problem = PlanningProblem(plant, U=plant.input_box)
    grid = StateSpaceGrid(problem, x_grid=(5, 5), u_grid=(3,), dt=0.1)
    np.testing.assert_allclose(grid.X.lower, [-2.0, -3.0])
    np.testing.assert_allclose(grid.X.upper, [2.0, 3.0])
    np.testing.assert_allclose(grid.U.box.lower, [-1.0])
    assert all(grid.X.contains(x) for x in grid.states)
    assert all(grid.U.contains(u) for u in grid.inputs)


def test_the_grid_steps_through_the_step_model_euler_by_default():
    """The successor map is the step model of one period: Euler by default, RK4 on request."""
    from minilink import Pendulum, PlanningProblem, QuadraticCost
    from minilink.analysis import discretize
    from minilink.planning.dynamic_programming.discretizer import StateSpaceGrid

    plant = Pendulum()
    problem = PlanningProblem(
        plant, cost=QuadraticCost.from_system(plant), U=plant.input_box
    )
    x, u = np.array([0.4, -0.3]), np.array([0.5])
    for solver in ("euler", "rk4"):
        grid = StateSpaceGrid(
            problem,
            x_grid=(5, 5),
            u_grid=(3,),
            dt=0.1,
            solver=solver,
            precompute=False,
        )
        expected = discretize(plant, 0.1, solver=solver).step(x, u)
        np.testing.assert_allclose(grid.successor(x, u, 0.0), expected, rtol=1e-14)
    euler = StateSpaceGrid(
        problem, x_grid=(5, 5), u_grid=(3,), dt=0.1, precompute=False
    )
    np.testing.assert_allclose(euler.successor(x, u, 0.0), x + 0.1 * plant.f(x, u))


def test_the_lookup_policys_command_never_leaves_the_grids_input_box():
    """Corners that all sit at the torque limit interpolate to the limit, never past it by rounding."""
    from minilink import (
        DynamicProgrammingPlanner,
        Pendulum,
        PlanningProblem,
        QuadraticCost,
    )

    plant = Pendulum()
    plant.inputs["u"].lower = np.array([-2.0])
    plant.inputs["u"].upper = np.array([2.0])
    problem = PlanningProblem(
        plant,
        cost=QuadraticCost.from_system(plant, R=0.01 * np.eye(1)),
        X=plant.state.box,
        U=plant.input_box,
        horizon=np.inf,
    )
    planner = DynamicProgrammingPlanner(
        problem, x_grid=(11, 11), u_grid=(3,), dt=0.1, max_iterations=20
    )
    planner.solve()
    policy = LookupPolicy(planner.grid, planner.last_solution.record.pi)

    rng = np.random.default_rng(0)
    for x in rng.uniform(plant.state.box.lower, plant.state.box.upper, size=(200, 2)):
        u = policy.action(x)
        assert np.all(u <= 2.0) and np.all(u >= -2.0)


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


def test_a_two_state_slice_follows_the_axes_asked_for():
    """``slice_2d`` is indexed ``[x_axis, y_axis]``: the swapped pair is the transposed table."""
    grid = StateSpaceGrid(make_problem(), x_grid=(5, 4), u_grid=(3,), dt=0.1)
    table = np.arange(20.0).reshape(5, 4)
    np.testing.assert_array_equal(grid.slice_2d(table), table)
    np.testing.assert_array_equal(grid.slice_2d(table, x_axis=1, y_axis=0), table.T)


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


def _sweeps(problem, **engine):
    from minilink.planning import DynamicProgrammingPlanner

    planner = DynamicProgrammingPlanner(
        problem,
        x_grid=[15, 15],
        u_grid=[5],
        dt=0.1,
        max_iterations=30,
        tol=1e-9,
        **engine,
    )
    return np.asarray(planner.solve().record.J, dtype=float)


def test_the_table_backup_is_the_loop_written_out_at_the_edge_of_the_feasible_set():
    """An inadmissible pair costs its penalty alone in the table as in the loop: the two agree on every node."""
    problem = _edge_problem()
    J_table = _sweeps(problem, method="table")
    J_loop = _sweeps(problem, method="loop")

    np.testing.assert_allclose(J_table, J_loop, rtol=0.0, atol=1e-9)


@pytest.mark.jax
def test_the_jax_backup_is_the_loop_written_out_at_the_edge_of_the_feasible_set():
    """The device backup masks the inadmissible pairs as the loop does."""
    problem = _edge_problem()
    J_jax = _sweeps(problem, backend="jax")
    J_loop = _sweeps(problem, method="loop")

    np.testing.assert_allclose(J_jax, J_loop, rtol=1e-9, atol=1e-9)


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


def test_two_feature_sets_added_stack_their_bases():
    """``φ(x) = [φ_1(x); φ_2(x)]``, the sizes summed, one row per state in ``Φ``."""
    from minilink.planning.dynamic_programming.approximation import (
        ConcatenatedFeatures,
        QuadraticFeatures,
        RadialBasisFeatures,
    )

    quadratic = QuadraticFeatures([0.0, 0.0])
    bumps = RadialBasisFeatures.on_grid([-1.0, -1.0], [1.0, 1.0], (2, 2))
    both = quadratic + bumps
    x = np.array([0.3, -0.4])

    assert isinstance(both, ConcatenatedFeatures)
    assert both.n_features == quadratic.n_features + bumps.n_features
    np.testing.assert_array_equal(
        both.phi(x), np.concatenate((quadratic.phi(x), bumps.phi(x)))
    )
    assert both.matrix(np.ones((3, 2))).shape == (3, both.n_features)
