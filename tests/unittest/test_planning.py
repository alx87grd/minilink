import contextlib
import io
import tempfile
import unittest
import numpy as np

from tests.unittest.planning_helpers import edited
from minilink.core.costs import QuadraticCost
from minilink.core.sets import BallSet, BoxSet, CallableSet, SingletonSet
from minilink.core.system import DynamicSystem
from minilink.core.trajectory import Trajectory
from minilink.dynamics.abstraction.mechanical import MechanicalSystem
from minilink.optimization.evaluators.compiler import compile_program_evaluator
from minilink.optimization.mathematical_program import MathematicalProgram
from minilink.planning.initial_guess import (
    default_initial_trajectory,
    mechanical_cubic_initial_trajectory,
)
from minilink.planning.problems import require_finite_horizon, PlanningProblem
from minilink.planning.trajectory_optimization.direct_collocation import (
    DirectCollocationTranscription,
)
from minilink.planning.trajectory_optimization.live_plot import (
    LiveTrajectoryPlotCallback,
)
from minilink.planning.trajectory_optimization.multiple_shooting import (
    MultipleShootingTranscription,
)
from minilink.planning.trajectory_optimization.planner import (
    TrajectoryOptimizationIteration,
    TrajectoryOptimizationPlanner,
)
from minilink.planning.trajectory_optimization.shooting import (
    ShootingTranscription,
)
from minilink.planning.planner import require_solution


class TestPlanningArchitecture(unittest.TestCase):
    def make_system(self):

        class TestPlant(DynamicSystem):
            def __init__(self):
                super().__init__(
                    state_dim=2, input_dim=1, output_dim=2, y_dependencies=()
                )
                self.state.lower = np.array([-1.0, -2.0])
                self.state.upper = np.array([1.0, 2.0])
                self.inputs["u"].lower = np.array([-3.0])
                self.inputs["u"].upper = np.array([4.0])
                self.x0 = np.array([0.1, -0.2])

            def f(self, x, u, t=0, params=None):
                return np.zeros(2)

            def h(self, x, u, t=0, params=None):
                return x

        return TestPlant()

    def test_the_state_box_and_the_input_box_are_the_declared_bounds(self):
        """``X=sys.state_box, U=sys.input_box``: the state's and the inputs' declared ranges as sets."""
        sys = self.make_system()

        np.testing.assert_array_equal(sys.state_box.lower, [-1.0, -2.0])
        np.testing.assert_array_equal(sys.state_box.upper, [1.0, 2.0])
        np.testing.assert_array_equal(sys.input_box.lower, [-3.0])
        np.testing.assert_array_equal(sys.input_box.upper, [4.0])

        problem = PlanningProblem(sys=sys, x0=sys.x0, X=sys.state_box, U=sys.input_box)
        np.testing.assert_array_equal(problem.X.upper, [1.0, 2.0])

    def make_single_integrator(self):

        class SingleIntegrator(DynamicSystem):
            def __init__(self):
                super().__init__(
                    state_dim=1, input_dim=1, output_dim=1, y_dependencies=()
                )
                self.state.lower = np.array([-10.0])
                self.state.upper = np.array([10.0])
                self.inputs["u"].lower = np.array([-10.0])
                self.inputs["u"].upper = np.array([10.0])

            def f(self, x, u, t=0, params=None):
                return np.array([u[0]])

            def h(self, x, u, t=0, params=None):
                return x

        return SingleIntegrator()

    def make_single_integrator_problem(self):
        sys = self.make_single_integrator()
        cost = QuadraticCost.from_system(
            sys, Q=np.zeros((1, 1)), R=np.eye(1), S=np.zeros((1, 1))
        )
        return PlanningProblem(
            sys=sys,
            horizon=1.0,
            x0=np.array([0.0]),
            Xf=SingletonSet(np.array([1.0])),
            cost=cost,
            X=sys.state.box,
            U=sys.input_box,
        )

    def test_box_and_boundary_sets(self):
        box = BoxSet(lower=np.array([-1.0, -2.0]), upper=np.array([1.0, 2.0]))
        self.assertTrue(box.contains(np.array([0.0, 0.0])))
        self.assertFalse(box.contains(np.array([2.0, 0.0])))
        np.testing.assert_allclose(
            box.margin(np.array([0.0, 0.0])), np.array([1.0, 2.0, 1.0, 2.0])
        )
        singleton = SingletonSet(np.array([1.0, 2.0]))
        np.testing.assert_allclose(
            singleton.residual(np.array([1.5, 1.0])), [0.5, -1.0]
        )
        self.assertTrue(singleton.contains(np.array([1.0, 2.0])))
        ball = BallSet(center=np.zeros(2), radius=1.0)
        self.assertTrue(ball.contains(np.array([0.5, 0.0])))
        self.assertFalse(ball.contains(np.array([2.0, 0.0])))

    def test_planning_problem_defaults(self):
        sys = self.make_system()
        problem = PlanningProblem(
            sys=sys, Xf=SingletonSet(np.array([0.0, 0.0])), U=sys.input_box
        )
        np.testing.assert_allclose(problem.x0, sys.x0)
        self.assertIsNone(problem.horizon)
        self.assertTrue(problem.X.contains(np.array([0.0, 0.0])))
        self.assertTrue(problem.U.contains(np.array([0.0])))
        self.assertFalse(problem.U.contains(np.array([10.0])))
        self.assertIsNotNone(problem.Xf)
        self.assertIsNone(problem.cost)

    def test_planning_problem_tf_validation_and_grid(self):
        sys = self.make_system()
        with self.assertRaisesRegex(ValueError, "horizon must be positive"):
            PlanningProblem(
                sys=sys,
                Xf=SingletonSet(np.array([0.0, 0.0])),
                horizon=0.0,
                U=sys.input_box,
            )
        infinite = PlanningProblem(
            sys=sys,
            Xf=SingletonSet(np.array([0.0, 0.0])),
            horizon=float("inf"),
            U=sys.input_box,
        )
        self.assertTrue(np.isposinf(infinite.horizon))
        with self.assertRaisesRegex(ValueError, "finite problem.horizon"):
            require_finite_horizon(infinite)
        problem = PlanningProblem(
            sys=sys,
            Xf=SingletonSet(np.array([0.0, 0.0])),
            cost=QuadraticCost.from_system(sys),
            horizon=2.0,
            U=sys.input_box,
        )
        transcription = DirectCollocationTranscription(n_steps=5)
        np.testing.assert_allclose(transcription.t(problem), np.linspace(0.0, 2.0, 6))
        self.assertAlmostEqual(transcription.dt(problem), 0.4)
        self.assertFalse(hasattr(transcription, "tf"))
        unset = PlanningProblem(
            sys=sys, Xf=SingletonSet(np.array([0.0, 0.0])), U=sys.input_box
        )
        with self.assertRaisesRegex(ValueError, "finite problem.horizon"):
            transcription.t(unset)

    def test_planning_problem_open_boundary_sets_and_the_goal_point(self):
        sys = self.make_system()
        X0 = BallSet(center=np.zeros(2), radius=0.5)
        Xf = BallSet(center=np.array([0.5, 0.0]), radius=0.25)
        x0 = np.array([0.1, -0.1])
        problem = PlanningProblem(sys=sys, x0=x0, X0=X0, Xf=Xf, U=sys.input_box)
        self.assertIs(problem.X0, X0)
        self.assertIs(problem.Xf, Xf)
        np.testing.assert_allclose(problem.x0, x0)
        np.testing.assert_allclose(problem.goal_point(), [0.5, 0.0])

    def test_planning_problem_derives_the_start_and_the_goal_from_singleton_sets(self):
        sys = self.make_system()
        x0 = np.array([0.25, -0.5])
        x_goal = np.array([0.75, 0.5])
        problem = PlanningProblem(
            sys=sys, X0=SingletonSet(x0), Xf=SingletonSet(x_goal), U=sys.input_box
        )
        np.testing.assert_allclose(problem.x0, x0)
        np.testing.assert_allclose(problem.goal_point(), x_goal)

        # A vector is the singleton at it
        vectors = PlanningProblem(sys=sys, X0=x0, Xf=x_goal, U=sys.input_box)
        self.assertIsInstance(vectors.X0, SingletonSet)
        self.assertIsInstance(vectors.Xf, SingletonSet)
        np.testing.assert_allclose(vectors.Xf.point, x_goal)

    def test_the_goal_point_falls_back_to_the_costs_target_then_the_start(self):
        sys = self.make_system()
        x_bar = np.array([0.3, 0.0])
        cost = QuadraticCost.from_system(sys, x_bar=x_bar)
        x0 = np.array([0.1, 0.1])
        with_cost = PlanningProblem(sys=sys, x0=x0, cost=cost)
        np.testing.assert_allclose(with_cost.goal_point(), x_bar)
        bare = PlanningProblem(sys=sys, x0=x0)
        np.testing.assert_allclose(bare.goal_point(), x0)

    def test_a_region_start_defaults_to_its_centre_else_the_plants_start(self):
        sys = self.make_system()
        box = BoxSet([0.0, 0.0], [1.0, 2.0])
        problem = PlanningProblem(sys=sys, X0=box)
        np.testing.assert_allclose(problem.x0, [0.5, 1.0])
        ball = BallSet(center=np.array([2.0, 0.0]), radius=0.1)
        np.testing.assert_allclose(PlanningProblem(sys=sys, X0=ball).x0, [2.0, 0.0])
        with self.assertRaisesRegex(ValueError, "give x0"):
            # An annulus with no bounding box: neither a centre nor sys.x0 = 0 in it
            annulus = CallableSet(lambda z, t, p: np.array([1.0 - z @ z, z @ z - 0.25]))
            PlanningProblem(sys=sys, X0=annulus)

    def test_assigning_the_start_moves_its_singleton_one_home_in_the_tree(self):
        sys = self.make_system()
        problem = PlanningProblem(sys=sys, x0=np.array([0.1, 0.0]))
        problem.x0 = np.array([0.2, 0.3])
        np.testing.assert_allclose(problem.X0.point, [0.2, 0.3])
        self.assertNotIn("X0", problem.params)
        np.testing.assert_allclose(problem.params["x0"], [0.2, 0.3])

    def test_planning_problem_rejects_a_start_outside_x0(self):
        sys = self.make_system()
        with self.assertRaisesRegex(ValueError, "x0 must belong to X0"):
            PlanningProblem(
                sys=sys,
                x0=np.array([1.0, 0.0]),
                X0=BallSet(center=np.zeros(2), radius=0.25),
                U=sys.input_box,
            )

    def test_planning_problem_boundary_types_are_validated(self):
        sys = self.make_system()
        problem = PlanningProblem(
            sys=sys,
            Xf=SingletonSet(np.array([0.0, 0.0])),
            U=sys.input_box,
        )
        self.assertIs(problem.params["plant"], sys.params)  # a view of the parts
        with self.assertRaises(TypeError):
            PlanningProblem(
                sys=sys, distributions={"plant": {"m": 1.0}}, U=sys.input_box
            )
        with self.assertRaises(TypeError):  # A problem keeps no free-form notes
            PlanningProblem(sys=sys, metadata={"tag": "demo"}, U=sys.input_box)

    def test_quadratic_cost_evaluates_trajectory(self):
        sys = self.make_system()
        cost = QuadraticCost.from_system(sys)
        traj = Trajectory(
            t=np.array([0.0, 1.0]),
            x=np.array([[0.0, 1.0], [0.0, 0.0]]),
            u=np.array([[0.0, 0.0]]),
        )
        evaluated = traj.with_cost(cost)
        self.assertTrue(evaluated.has_signal("dJ"))
        self.assertTrue(evaluated.has_signal("J"))
        self.assertGreaterEqual(float(evaluated.signals["J"][0, -1]), 0.0)

    def test_trajectory_save_load_roundtrip(self):
        traj = Trajectory(
            t=np.array([0.0, 1.0]),
            x=np.array([[0.0, 1.0]]),
            u=np.array([[1.0, 1.0]]),
            signals={"dx": np.array([[1.0, 1.0]])},
        )
        with tempfile.TemporaryDirectory() as tmp:
            path = f"{tmp}/traj.npz"
            traj.save(path)
            loaded = Trajectory.load(path)
        np.testing.assert_allclose(loaded.t, traj.t)
        np.testing.assert_allclose(loaded.x, traj.x)
        np.testing.assert_allclose(loaded.u, traj.u)
        np.testing.assert_allclose(loaded.signals["dx"], traj.signals["dx"])

    def test_mechanical_initial_guess_respects_boundary_state(self):
        sys = MechanicalSystem(dof=1)
        x0 = np.array([0.0, 0.5])
        x_goal = np.array([1.0, -0.25])
        problem = PlanningProblem(
            sys=sys, x0=x0, Xf=SingletonSet(x_goal), U=sys.input_box
        )
        guess = mechanical_cubic_initial_trajectory(problem, np.linspace(0.0, 2.0, 5))
        np.testing.assert_allclose(guess.x[:, 0], x0)
        np.testing.assert_allclose(guess.x[:, -1], x_goal)

    def test_planner_require_solution_before_solve(self):
        sys = self.make_system()
        cost = QuadraticCost.from_system(sys)
        problem = PlanningProblem(
            sys=sys,
            Xf=SingletonSet(np.array([0.0, 0.0])),
            cost=cost,
            horizon=1.0,
            U=sys.input_box,
        )
        planner = TrajectoryOptimizationPlanner(
            problem,
            transcription=DirectCollocationTranscription(n_steps=5),
        )
        with self.assertRaises(ValueError):
            require_solution(planner)
        with self.assertRaises(ValueError):
            planner.controller

    def test_mathematical_program_constraints_are_backend_neutral(self):
        program = MathematicalProgram(
            n_z=2,
            J=lambda z: z.T @ z,
            h=lambda z: np.array([z[0] + z[1] - 1.0]),
            g=lambda z: np.array([z[0], z[1]]),
            lower=np.zeros(2),
            upper=np.ones(2),
        )
        program_evaluator = compile_program_evaluator(
            program, sample_z=np.array([0.5, 0.5])
        )
        self.assertEqual(program.n_z, 2)
        self.assertEqual(program_evaluator.objective(np.array([1.0, 2.0])), 5.0)
        np.testing.assert_allclose(
            program_evaluator.equality_residual(np.array([0.25, 0.75])), [0.0]
        )
        np.testing.assert_allclose(
            program_evaluator.inequality_margin(np.array([0.25, 0.75])), [0.25, 0.75]
        )
        with self.assertRaises(ValueError):
            MathematicalProgram(n_z=2, J=lambda z: z @ z, lower=np.zeros(3))

    def test_solver_skeletons_validate_architecture_inputs(self):
        sys = self.make_system()
        cost = QuadraticCost.from_system(sys)
        problem = PlanningProblem(
            sys=sys,
            Xf=SingletonSet(np.array([0.0, 0.0])),
            cost=cost,
            horizon=1.0,
            U=sys.input_box,
        )
        to = TrajectoryOptimizationPlanner(
            problem,
            transcription=DirectCollocationTranscription(n_steps=5),
            backend="numpy",
        )
        self.assertEqual(to.transcription.n_steps, 5)
        self.assertEqual(to.backend, "numpy")
        guess = default_initial_trajectory(
            problem, to.transcription.initial_guess_time_grid(problem)
        )
        program = to.transcription.transcribe(problem, backend=to.backend)
        z0 = to.transcription.pack_initial_guess(problem, guess)
        program_evaluator = compile_program_evaluator(program, sample_z=z0)
        self.assertEqual(program.n_z, 18)  # (n + m) × 6 knots
        self.assertEqual(program_evaluator.n_h, 14)  # 2 × 5 defects + 4 boundary rows

    def test_direct_collocation_solves_single_integrator(self):
        problem = self.make_single_integrator_problem()
        planner = TrajectoryOptimizationPlanner(
            problem,
            transcription=DirectCollocationTranscription(n_steps=5),
            backend="numpy",
            options={"maxiter": 100, "ftol": 1e-09},
        )
        traj = planner.solve().trajectory
        self.assertTrue(planner.last_solution.record.optimization_result.success)
        np.testing.assert_allclose(traj.x[:, 0], [0.0], atol=1e-07)
        np.testing.assert_allclose(traj.x[:, -1], [1.0], atol=1e-07)
        residual_norm = np.linalg.norm(
            planner.last_optimizer.compiled.equality_residual(
                planner.last_solution.record.optimization_result.z
            )
        )
        self.assertLess(residual_norm, 1e-06)
        self.assertTrue(traj.has_signal("dx"))
        self.assertTrue(traj.has_signal("J"))

    def test_trajopt_solve_verbose_prints_planning_report(self):
        problem = self.make_single_integrator_problem()
        planner = TrajectoryOptimizationPlanner(
            problem,
            transcription=DirectCollocationTranscription(n_steps=5),
            backend="numpy",
            options={"maxiter": 100, "ftol": 1e-09},
        )
        stdout = io.StringIO()
        with contextlib.redirect_stdout(stdout):
            planner.solve(verbose=True)
        report = stdout.getvalue()
        self.assertIn("Trajectory Optimization Program", report)
        self.assertIn("transcription: DirectCollocationTranscription", report)
        self.assertIn("method='slsqp'", report)
        self.assertNotIn("===               Optimization Program", report)
        self.assertIn("terminal_error_inf:", report)

    def test_generic_trajopt_planner_solves_single_integrator(self):
        problem = self.make_single_integrator_problem()
        transcription = DirectCollocationTranscription(n_steps=5)
        planner = TrajectoryOptimizationPlanner(
            problem,
            transcription=transcription,
            backend="direct",
            options={"maxiter": 100, "ftol": 1e-09},
        )
        traj = planner.solve(record_history=True).trajectory
        warm_started = planner.solve(
            guess=planner.last_solution, record_history=True
        ).trajectory
        self.assertTrue(planner.last_solution.record.optimization_result.success)
        self.assertEqual(planner.last_program.metadata["backend"], "direct")
        self.assertGreater(len(planner.last_solution.record.history), 0)
        np.testing.assert_allclose(traj.x[:, -1], [1.0], atol=1e-07)
        np.testing.assert_allclose(warm_started.x[:, -1], [1.0], atol=1e-07)

    def test_shooting_solves_single_integrator(self):
        problem = self.make_single_integrator_problem()
        transcription = ShootingTranscription(n_steps=5)
        planner = TrajectoryOptimizationPlanner(
            problem,
            transcription=transcription,
            backend="numpy",
            options={"maxiter": 100, "ftol": 1e-09},
        )
        traj = planner.solve().trajectory
        self.assertTrue(planner.last_solution.record.optimization_result.success)
        self.assertEqual(planner.last_program.metadata["backend"], "numpy")
        self.assertEqual(planner.last_program.n_z, problem.sys.m * 6)  # 6 knots
        np.testing.assert_allclose(traj.x[:, 0], [0.0], atol=1e-07)
        np.testing.assert_allclose(traj.x[:, -1], [1.0], atol=1e-07)
        self.assertTrue(traj.has_signal("dx"))
        self.assertTrue(traj.has_signal("J"))

    def test_multiple_shooting_solves_single_integrator(self):
        problem = self.make_single_integrator_problem()
        transcription = MultipleShootingTranscription(n_steps=5)
        planner = TrajectoryOptimizationPlanner(
            problem,
            transcription=transcription,
            backend="numpy",
            options={"maxiter": 100, "ftol": 1e-09},
        )
        traj = planner.solve().trajectory
        self.assertTrue(planner.last_solution.record.optimization_result.success)
        self.assertEqual(planner.last_program.metadata["backend"], "numpy")
        self.assertEqual(planner.last_program.n_z, (problem.sys.n + problem.sys.m) * 6)
        np.testing.assert_allclose(traj.x[:, 0], [0.0], atol=1e-07)
        np.testing.assert_allclose(traj.x[:, -1], [1.0], atol=1e-07)
        self.assertTrue(traj.has_signal("dx"))
        self.assertTrue(traj.has_signal("J"))

    def test_plant_function_reads_the_plant_params_it_is_given(self):
        """The plant's ``f(x, u, t, plant)`` runs on the program tree's plant numbers, compiled or direct."""
        from minilink.blocks.basic import Integrator
        from minilink.planning.trajectory_optimization.transcription import (
            plant_function,
            program_tree,
        )

        sys = Integrator()
        problem = PlanningProblem(
            sys=sys,
            Xf=SingletonSet(np.array([1.0])),
            cost=QuadraticCost.from_system(sys),
            U=sys.input_box,
        )
        x = np.array([0.0])
        u = np.array([2.0])
        f = plant_function(problem, "numpy")
        np.testing.assert_allclose(f(x, u, 0.0, None), [2.0], atol=1e-12)

        # The plant's parameters, written through the problem's view, reach f
        problem.params = edited(problem.params, {"plant": {"k": 3.0}})
        plant = program_tree(problem, ())["plant"]
        for backend in ("numpy", "direct"):
            f = plant_function(problem, backend)
            np.testing.assert_allclose(f(x, u, 0.0, plant), [6.0], atol=1e-12)

    def test_shooting_packs_trajectory_guess_as_inputs_only(self):
        problem = self.make_single_integrator_problem()
        transcription = ShootingTranscription(n_steps=5)
        guess = default_initial_trajectory(
            problem, transcription.initial_guess_time_grid(problem)
        )
        program = transcription.transcribe(problem, backend="direct")
        z0 = transcription.pack_initial_guess(problem, guess)
        self.assertEqual(program.n_z, 6)  # N = 5 intervals, 6 input knots
        np.testing.assert_allclose(z0, guess.u.reshape(-1))
        self.assertEqual(program.metadata["backend"], "direct")

    def test_evaluator_forced_rk4_rollout_matches_integrator(self):
        sys = self.make_single_integrator()
        evaluator = sys.compile(backend="numpy", verbose=False)
        x = evaluator.rollout(
            np.array([0.0]), np.ones((5, 1)), 0.0, 0.25, hold="linear"
        )
        np.testing.assert_allclose(x.reshape(-1), np.linspace(0.0, 1.0, 5))

    def test_live_trajectory_plot_callback_reuses_artists(self):
        import matplotlib

        matplotlib.use("Agg")
        sys = self.make_single_integrator()
        traj0 = Trajectory(
            t=np.array([0.0, 1.0]), x=np.array([[0.0, 1.0]]), u=np.array([[1.0, 1.0]])
        )
        traj1 = Trajectory(
            t=np.array([0.0, 1.0]), x=np.array([[0.0, 0.9]]), u=np.array([[0.9, 0.9]])
        )
        callback = LiveTrajectoryPlotCallback(sys, signals=("x", "u"), pause=0.0)
        callback(
            TrajectoryOptimizationIteration(
                iteration=0,
                z=np.zeros(1),
                trajectory=traj0,
                J=1.0,
                max_equality_violation=0.0,
                min_inequality_margin=None,
            )
        )
        fig_id = id(callback.fig)
        line_ids = [id(line) for line in callback.lines]
        callback(
            TrajectoryOptimizationIteration(
                iteration=1,
                z=np.zeros(1),
                trajectory=traj1,
                J=0.5,
                max_equality_violation=0.0,
                min_inequality_margin=None,
            )
        )
        self.assertEqual(id(callback.fig), fig_id)
        self.assertEqual([id(line) for line in callback.lines], line_ids)

    def test_trajopt_a_solution_as_guess_passes_its_trajectory(self):

        class RecordingTranscription(DirectCollocationTranscription):
            def __init__(self, *, n_steps):
                super().__init__(n_steps=n_steps)
                self.guesses = []

            def pack_initial_guess(self, problem, guess):
                self.guesses.append(guess)
                return super().pack_initial_guess(problem, guess)

        problem = self.make_single_integrator_problem()
        transcription = RecordingTranscription(n_steps=5)
        planner = TrajectoryOptimizationPlanner(
            problem,
            transcription=transcription,
            options={"maxiter": 100, "ftol": 1e-09},
        )
        first = planner.solve()
        planner.solve(guess=first)
        self.assertIs(transcription.guesses[1], first.trajectory)

        # No solve reads the last one: a bare solve starts from the default again
        planner.solve()
        self.assertIsNot(transcription.guesses[2], first.trajectory)

    def test_trajopt_solve_on_params_is_a_solve_of_the_moved_problem(self):
        problem = self.make_single_integrator_problem()
        planner = TrajectoryOptimizationPlanner(
            problem,
            n_steps=5,
            transcription="direct_collocation",
            options={"maxiter": 100, "ftol": 1e-09},
        )
        moved = planner.solve(params=edited(planner.params, {"x0": np.array([0.4])}))
        np.testing.assert_allclose(moved.trajectory.x[:, 0], [0.4], atol=1e-9)
        np.testing.assert_allclose(planner.problem.x0, problem.x0)


import pytest
from minilink.blocks.basic import Integrator
from minilink.core.sets import CallableSet, InputSet
from minilink.planning.problems import PlanningProblem
from minilink.planning.search.extenders import KinodynamicExtender
from minilink.planning.search.rrt import RRTPlanner
from minilink.planning.trajectory_optimization.multiple_shooting import (
    MultipleShootingTranscription,
)
from minilink.planning.trajectory_optimization.planner import (
    TrajectoryOptimizationPlanner,
)
from tests.unittest.planning_helpers import make_holonomic_obstacle_problem


class _SingleIntegrator(DynamicSystem):
    def __init__(self):
        super().__init__(state_dim=1, input_dim=1, output_dim=1, y_dependencies=())
        self.state.lower = np.array([-10.0])
        self.state.upper = np.array([10.0])
        self.inputs["u"].lower = np.array([-10.0])
        self.inputs["u"].upper = np.array([10.0])

    def f(self, x, u, t=0, params=None):
        return np.array([u[0]])

    def h(self, x, u, t=0, params=None):
        return x


class _DoubleIntegrator(DynamicSystem):
    def __init__(self):
        super().__init__(state_dim=2, input_dim=1, output_dim=2, expose_state=True)
        self.state.lower = np.array([-3.0, -3.0])
        self.state.upper = np.array([3.0, 3.0])
        self.inputs["u"].lower = np.array([-1.0])
        self.inputs["u"].upper = np.array([1.0])

    def f(self, x, u, t=0, params=None):
        return np.array([x[1], u[0]])


def _trajopt_problem():
    sys = _SingleIntegrator()
    return PlanningProblem(
        sys=sys,
        horizon=1.0,
        x0=np.array([0.0]),
        cost=QuadraticCost.from_system(
            sys, Q=np.zeros((1, 1)), R=np.eye(1), S=np.zeros((1, 1))
        ),
        U=sys.input_box,
    )


class TestTrajoptFlatConstructor(unittest.TestCase):
    def test_flat_matches_nested(self):
        problem = _trajopt_problem()
        nested = TrajectoryOptimizationPlanner(
            problem,
            transcription=DirectCollocationTranscription(n_steps=5),
            backend="numpy",
            options={"maxiter": 20, "ftol": 0.001},
        )
        flat = TrajectoryOptimizationPlanner(
            problem,
            n_steps=5,
            transcription="direct_collocation",
            backend="numpy",
            options={"maxiter": 20, "ftol": 0.001},
        )
        self.assertIsInstance(flat.transcription, DirectCollocationTranscription)
        self.assertEqual(flat.transcription.n_steps, 5)
        self.assertEqual(flat.backend, nested.backend)
        self.assertEqual(flat.options, nested.options)

    def test_string_presets(self):
        problem = _trajopt_problem()
        dc = TrajectoryOptimizationPlanner(
            problem, n_steps=4, transcription="direct_collocation"
        )
        ms = TrajectoryOptimizationPlanner(
            problem, n_steps=4, transcription="multiple_shooting"
        )
        self.assertIsInstance(dc.transcription, DirectCollocationTranscription)
        self.assertIsInstance(ms.transcription, MultipleShootingTranscription)

    def test_n_steps_required_for_preset(self):
        problem = _trajopt_problem()
        with self.assertRaises(ValueError):
            TrajectoryOptimizationPlanner(problem, transcription="direct_collocation")

    def test_unknown_transcription(self):
        problem = _trajopt_problem()
        with self.assertRaises(ValueError):
            TrajectoryOptimizationPlanner(problem, n_steps=4, transcription="bogus")


@pytest.mark.parametrize(
    "backend", ["numpy", pytest.param("jax", marks=pytest.mark.jax)]
)
@pytest.mark.parametrize(
    "transcription",
    [
        DirectCollocationTranscription,
        ShootingTranscription,
        MultipleShootingTranscription,
    ],
    ids=["direct_collocation", "shooting", "multiple_shooting"],
)
def test_trajopt_counts_a_scalar_set_margin_as_one_constraint(transcription, backend):
    class MarginInputSet(InputSet):
        def __init__(self, margin_fn):
            self.margin_fn = margin_fn

        def margin(self, u, x=None, t=0.0, params=None):
            return self.margin_fn(u)

    def inequalities(margin_fn):
        sys = Integrator()
        problem = PlanningProblem(
            sys=sys,
            horizon=1.0,
            x0=np.array([0.0]),
            cost=QuadraticCost.from_system(sys),
            X=CallableSet(margin=lambda z, t, params: margin_fn(z)),
            U=MarginInputSet(margin_fn),
            Xf=CallableSet(margin=lambda z, t, params: margin_fn(z)),
        )
        program = transcription(n_steps=4).transcribe(problem, backend=backend)
        z = np.linspace(0.1, 0.5, program.n_z)
        if backend == "jax":
            import jax.numpy as jnp

            z = jnp.asarray(z)
        args = (z,) if program.params is None else (z, program.params)
        return np.asarray(program.g(*args))

    def scalar(z):
        if backend == "jax":
            return 2.0  # float() of a tracer does not trace; a constant does
        return 2.0 - float(z[0])

    def vector(z):
        return np.atleast_1d(scalar(z))

    g = inequalities(scalar)
    # 5 state knots + 5 input knots + 1 terminal state, one margin each (N = 4)
    assert g.shape == (11,)
    np.testing.assert_array_equal(g, inequalities(vector))


class TestRrtFlatConstructor(unittest.TestCase):
    def test_flat_matches_options(self):
        problem, _ = make_holonomic_obstacle_problem()
        extender = KinodynamicExtender(
            controls=[np.array([1.0, 0.0])], horizon=0.5, n_steps=4
        )
        nested = RRTPlanner(
            problem, extender, max_iterations=100, goal_bias=0.2, seed=1
        )
        flat = RRTPlanner(problem, extender, max_iterations=100, goal_bias=0.2, seed=1)
        self.assertEqual(flat.max_iterations, nested.max_iterations)
        self.assertEqual(flat.goal_bias, nested.goal_bias)
        self.assertEqual(flat.seed, nested.seed)


from minilink.core.sets import BallSet, BoxSet
from minilink.dynamics.catalog.vehicles.steering import KinematicBicycle
from minilink.planning.search.edge import Edge
from minilink.planning.search.extenders import KinodynamicExtender, SteeringExtender
from minilink.planning.search.metric import euclidean
from minilink.planning.search.rrt_star import RRTStarPlanner
from minilink.planning.search.steering import DubinsSteering, StraightLineSteering
from minilink.planning.search.tree import NEAREST_KD_TREE, Node, Tree
from tests.unittest.planning_helpers import (
    X_GOAL,
    X_START,
    make_holonomic_obstacle_problem,
)

COMPASS = [
    np.array([np.cos(a), np.sin(a)])
    for a in np.linspace(0.0, 2.0 * np.pi, 8, endpoint=False)
]


def test_tree_nearest_and_near():
    tree = Tree(Node(np.array([0.0, 0.0]), None, None, 0.0))
    tree.add(Node(np.array([1.0, 0.0]), tree.root, None, 1.0))
    tree.add(Node(np.array([5.0, 0.0]), tree.root, None, 5.0))
    assert tree.nearest(np.array([0.9, 0.0]), euclidean).x[0] == pytest.approx(1.0)
    near = tree.near(np.array([0.0, 0.0]), 1.5, euclidean)
    assert len(near) == 2


def test_kdtree_nearest_and_near_match_brute_force():
    rng = np.random.default_rng(0)
    brute = Tree(Node(np.array([0.0, 0.0]), None, None, 0.0))
    kd = Tree(
        Node(np.array([0.0, 0.0]), None, None, 0.0), nearest_method=NEAREST_KD_TREE
    )
    for _ in range(40):
        x = rng.uniform(-5.0, 5.0, size=2)
        node = Node(x, brute.root, None, float(np.linalg.norm(x)))
        brute.add(node)
        kd.add(Node(x, kd.root, None, float(np.linalg.norm(x))))
    for _ in range(30):
        query = rng.uniform(-5.0, 5.0, size=2)
        brute_nearest = brute.nearest(query, euclidean)
        kd_nearest = kd.nearest(query, euclidean)
        assert np.allclose(brute_nearest.x, kd_nearest.x)
        radius = float(rng.uniform(0.5, 3.0))
        brute_near = {
            tuple(np.asarray(node.x, dtype=float))
            for node in brute.near(query, radius, euclidean)
        }
        kd_near = {
            tuple(np.asarray(node.x, dtype=float))
            for node in kd.near(query, radius, euclidean)
        }
        assert brute_near == kd_near


def test_kinodynamic_reaches_goal_with_kdtree_backend():
    problem, X = make_holonomic_obstacle_problem()
    planner = RRTPlanner(
        problem,
        extender=KinodynamicExtender(controls=COMPASS, horizon=0.6, n_steps=6),
        seed=0,
        max_iterations=4000,
        nearest_method="kd_tree",
    )
    solution = planner.solve()
    traj = solution.trajectory
    assert solution.record.reached_goal and solution.success
    assert solution.record.reached_goal and solution.record.n_nodes == len(
        planner.tree.nodes
    )
    assert int(solution.controller.m) == 0  # open loop
    assert np.linalg.norm(traj.x[:, -1] - X_GOAL) < 0.5
    assert all((X.contains(traj.x[:, i]) for i in range(traj.x.shape[1])))


def test_an_open_loop_plan_on_no_horizon_is_scored_over_the_announced_default():
    """A plan with no finite horizon to score it over warns that the evaluation uses the default (the maintainer, 2026-11-11)."""
    from minilink import QuadraticCost

    problem, _ = make_holonomic_obstacle_problem()
    problem = problem.replace(cost=QuadraticCost(np.eye(2), np.eye(2)))
    assert problem.horizon_kind() == "infinite"
    planner = RRTPlanner(
        problem,
        extender=KinodynamicExtender(controls=COMPASS, horizon=0.6, n_steps=6),
        seed=0,
        max_iterations=4000,
    )
    solution = planner.solve()
    with pytest.warns(
        UserWarning, match="default horizon: the trajectory is scored over 10 s"
    ):
        report = problem.evaluate(solution, backend="numpy")
    assert report.n_trials == 1


def test_the_default_run_is_rounded_up_to_whole_periods_of_the_plan_s_step():
    """A ``dt``, here the plan's step, that does not divide the default 10 s evaluates the run rounded up to whole steps, announced; a finite horizon it does not divide is refused."""
    from minilink import QuadraticCost

    problem, _ = make_holonomic_obstacle_problem()
    problem = problem.replace(cost=QuadraticCost(np.eye(2), np.eye(2)))
    extender = KinodynamicExtender(controls=COMPASS, horizon=0.3, n_steps=7)
    planner = RRTPlanner(problem, extender=extender, seed=0, max_iterations=4000)
    solution = planner.solve()
    with pytest.warns(UserWarning, match=r"scored over 10.0286 s \(10 s rounded up"):
        report = problem.evaluate(solution, dt=solution.dt, backend="numpy")
    assert np.isfinite(report.J).all()

    finite = RRTPlanner(
        problem.replace(horizon=4.0), extender=extender, seed=0, max_iterations=4000
    )
    with pytest.raises(ValueError, match="must divide the horizon 4.0"):
        answer = finite.solve()
        finite.problem.evaluate(answer, dt=answer.dt, backend="numpy")


def test_kdtree_requires_euclidean_metric():
    sys = make_dubins_problem()
    problem = PlanningProblem(
        sys=sys,
        x0=np.array([-3.0, -3.0, 0.0]),
        Xf=SingletonSet(np.array([3.0, 3.0, np.pi / 2])),
        X=sys.state.box,
        U=sys.input_box,
    )
    dubins = DubinsSteering(
        wheelbase=sys.params["a"] + sys.params["b"], max_steering=0.5, speed=1.5
    )
    planner = RRTPlanner(
        problem,
        extender=SteeringExtender(dubins, max_distance=1.5, resolution=0.1),
        metric=dubins.distance,
        seed=0,
        nearest_method="kd_tree",
    )
    with pytest.raises(ValueError, match="metric=euclidean"):
        planner.solve()


def test_unknown_nearest_method_raises():
    problem, _ = make_holonomic_obstacle_problem()
    planner = RRTPlanner(
        problem,
        extender=KinodynamicExtender(controls=COMPASS, horizon=0.6, n_steps=6),
        seed=0,
        nearest_method="invalid",
    )
    with pytest.raises(ValueError, match="nearest_method"):
        planner.solve()


def test_kinodynamic_reaches_goal_and_stays_free():
    problem, X = make_holonomic_obstacle_problem()
    planner = RRTPlanner(
        problem,
        extender=KinodynamicExtender(controls=COMPASS, horizon=0.6, n_steps=6),
        seed=0,
        max_iterations=4000,
    )
    solution = planner.solve()
    traj = solution.trajectory
    assert solution.record.reached_goal
    assert np.linalg.norm(traj.x[:, -1] - X_GOAL) < 0.5
    assert all((X.contains(traj.x[:, i]) for i in range(traj.x.shape[1])))
    assert traj.x.shape[0] == 2
    assert traj.u.shape == traj.x.shape
    assert traj.t.shape[0] == traj.x.shape[1]


def test_kinodynamic_random_controls_reaches_goal():
    problem, _ = make_holonomic_obstacle_problem()
    problem = problem.replace(Xf=BallSet(problem.goal_point(), 0.6))
    planner = RRTPlanner(
        problem,
        extender=KinodynamicExtender(controls=12, horizon=0.6, n_steps=6),
        seed=1,
        max_iterations=6000,
    )
    solution = planner.solve()
    traj = solution.trajectory
    assert solution.record.reached_goal
    assert np.linalg.norm(traj.x[:, -1] - X_GOAL) < 0.6


def test_seeded_run_is_deterministic():
    problem, _ = make_holonomic_obstacle_problem()

    def run():
        return (
            RRTPlanner(
                problem,
                extender=KinodynamicExtender(controls=COMPASS, horizon=0.6, n_steps=6),
                seed=7,
                max_iterations=4000,
            )
            .solve()
            .trajectory
        )

    a, b = (run(), run())
    assert a.x.shape == b.x.shape
    assert np.allclose(a.x, b.x)


def test_steering_reaches_goal_and_stays_free():
    problem, X = make_holonomic_obstacle_problem()
    planner = RRTPlanner(
        problem,
        extender=SteeringExtender(
            StraightLineSteering(speed=1.0), max_distance=0.6, resolution=0.05
        ),
        seed=0,
        max_iterations=4000,
    )
    solution = planner.solve()
    traj = solution.trajectory
    assert solution.record.reached_goal
    assert np.linalg.norm(traj.x[:, -1] - X_GOAL) < 0.5
    assert all((X.contains(traj.x[:, i]) for i in range(traj.x.shape[1])))


def test_steering_edge_is_dynamically_feasible():
    problem, _ = make_holonomic_obstacle_problem()
    evaluator = problem.sys.compile(backend="numpy", verbose=False)
    (edge,) = list(
        SteeringExtender(
            StraightLineSteering(1.0), max_distance=0.6, resolution=0.05
        ).propose(X_START, X_GOAL, problem, np.random.default_rng(0))
    )
    x = np.asarray(edge.states[0], dtype=float)
    for k in range(len(edge.inputs)):
        dt = float(edge.times[k + 1] - edge.times[k])
        x = np.asarray(evaluator.step(x, edge.inputs[k], 0.0, dt=dt), dtype=float)
        assert np.allclose(x, edge.states[k + 1], atol=1e-06)


def make_dubins_problem():
    sys = KinematicBicycle()
    sys.state.lower = np.array([-6.0, -6.0, -np.pi])
    sys.state.upper = np.array([6.0, 6.0, np.pi])
    sys.inputs["u"].lower = np.array([0.0, -0.5])
    sys.inputs["u"].upper = np.array([1.5, 0.5])
    return sys


def test_dubins_connect_reaches_pose_exactly_and_distance_is_finite():
    dubins = DubinsSteering(wheelbase=1.0, max_steering=0.5, speed=1.0)
    x0 = np.array([0.0, 0.0, 0.0])
    x1 = np.array([2.0, 1.5, np.pi / 2])
    states, inputs, times, cost = dubins.connect(
        x0, x1, max_distance=1000.0, resolution=0.05
    )
    assert np.allclose(states[-1, :2], x1[:2], atol=1e-09)
    assert times.shape[0] == states.shape[0] == inputs.shape[0] + 1
    assert cost == pytest.approx(dubins.distance(x0, x1))


def test_dubins_edge_is_dynamically_feasible():
    sys = make_dubins_problem()
    evaluator = sys.compile(backend="numpy", verbose=False)
    dubins = DubinsSteering(
        wheelbase=sys.params["a"] + sys.params["b"], max_steering=0.5, speed=1.0
    )
    states, inputs, times, _ = dubins.connect(
        np.array([0.0, 0.0, 0.3]),
        np.array([3.0, -1.0, -0.6]),
        max_distance=1000.0,
        resolution=0.1,
    )
    x = np.asarray(states[0], dtype=float)
    for k in range(len(inputs)):
        dt = float(times[k + 1] - times[k])
        x = np.asarray(evaluator.step(x, inputs[k], 0.0, dt=dt), dtype=float)
        assert np.allclose(x, states[k + 1], atol=1e-06)


def test_dubins_rrt_reaches_goal_pose():
    sys = make_dubins_problem()
    x0 = np.array([-3.0, -3.0, 0.0])
    x_goal = np.array([3.0, 3.0, np.pi / 2])
    X = sys.state.box
    problem = PlanningProblem(
        sys=sys,
        x0=x0,
        X=X,
        Xf=BallSet(x_goal, 0.6),
        U=sys.input_box,
    )
    dubins = DubinsSteering(
        wheelbase=sys.params["a"] + sys.params["b"], max_steering=0.5, speed=1.5
    )
    planner = RRTPlanner(
        problem,
        extender=SteeringExtender(dubins, max_distance=1.5, resolution=0.1),
        metric=dubins.distance,
        seed=0,
        goal_bias=0.2,
        max_iterations=8000,
    )
    solution = planner.solve()
    traj = solution.trajectory
    assert solution.record.reached_goal
    assert np.linalg.norm(traj.x[:, -1] - x_goal) < 0.6
    assert all((X.contains(traj.x[:, i]) for i in range(traj.x.shape[1])))


def test_select_rejects_colliding_candidate_for_free_one():
    problem, _ = make_holonomic_obstacle_problem()
    planner = RRTPlanner(
        problem,
        extender=KinodynamicExtender(controls=COMPASS),
        seed=0,
    )
    x_rand = np.array([4.0, 4.0])
    colliding = Edge(
        states=np.array([[-0.1, -0.1], [0.0, 0.0]]),
        inputs=np.zeros((1, 2)),
        times=np.array([0.0, 0.1]),
        cost=0.1,
    )
    free = Edge(
        states=np.array([[-4.0, -4.0], [-3.5, -3.5]]),
        inputs=np.zeros((1, 2)),
        times=np.array([0.0, 0.1]),
        cost=0.1,
    )
    assert planner.nearest_free_edge([colliding, free], x_rand) is free


def test_reached_goal_false_on_budget_exhaustion():
    problem, _ = make_holonomic_obstacle_problem()
    planner = RRTPlanner(
        problem,
        extender=KinodynamicExtender(controls=COMPASS, horizon=0.6, n_steps=6),
        seed=0,
        max_iterations=10,
        goal_bias=0.0,
    )
    assert not planner.solve().record.reached_goal
    assert planner.solution_node is not None


def test_return_best_effort_false_raises():
    problem, _ = make_holonomic_obstacle_problem()
    planner = RRTPlanner(
        problem,
        extender=KinodynamicExtender(controls=COMPASS, horizon=0.6, n_steps=6),
        seed=0,
        max_iterations=5,
        goal_bias=0.0,
        return_best_effort=False,
    )
    with pytest.raises(RuntimeError, match="failed to reach goal"):
        planner.solve()


def test_free_state_sampling_stays_in_X():
    problem, X = make_holonomic_obstacle_problem()
    planner = RRTPlanner(
        problem,
        extender=KinodynamicExtender(controls=COMPASS),
        goal_bias=0.0,
    )
    rng = np.random.default_rng(42)
    samples = [planner.sample_free_state(rng) for _ in range(40)]
    assert all((X.contains(sample) for sample in samples))
    assert all((np.linalg.norm(sample) > 1.0 for sample in samples))


def test_edge_resolution_rejects_segment_through_obstacle():
    problem, _ = make_holonomic_obstacle_problem()
    planner_fine = RRTPlanner(
        problem,
        extender=KinodynamicExtender(controls=COMPASS),
        edge_resolution=0.05,
    )
    planner_coarse = RRTPlanner(
        problem,
        extender=KinodynamicExtender(controls=COMPASS),
        edge_resolution=None,
    )
    edge = Edge(
        states=np.array([[-2.0, 0.0], [2.0, 0.0]]),
        inputs=np.zeros((1, 2)),
        times=np.array([0.0, 4.0]),
        cost=4.0,
    )
    assert not planner_fine.edge_is_free(edge)
    assert planner_coarse.edge_is_free(edge)


class ShrinkingInputs(InputSet):
    """|uᵢ| ≤ 1 − |x₀| / 2, or ≤ ``u_max`` when its parameters give one."""

    def __init__(self, params=None):
        self.params = params

    def margin(self, u, x=None, t=0.0, params=None):
        params = self.params if params is None else params
        limit = 1.0 - 0.5 * abs(x[0]) if params is None else params["u_max"]
        return limit - np.abs(u)


def edge_inputs_problem(params=None):
    from minilink.dynamics.catalog.vehicles.steering import HolonomicMobileRobot

    sys = HolonomicMobileRobot()
    sys.state.lower = np.array([-6.0, -6.0])
    sys.state.upper = np.array([6.0, 6.0])
    return PlanningProblem(
        sys=sys,
        x0=np.zeros(2),
        Xf=SingletonSet(np.ones(2)),
        U=ShrinkingInputs(params),
    )


def straight_edge(x0, u0):
    return Edge(
        states=np.array([[x0, 0.0], [x0 + 0.1 * u0, 0.0]]),
        inputs=np.array([[u0, 0.0]]),
        times=np.array([0.0, 0.1]),
        cost=0.1,
    )


def test_edge_inputs_are_checked_at_their_states():
    planner = RRTPlanner(
        edge_inputs_problem(), extender=KinodynamicExtender(controls=COMPASS)
    )
    assert planner.edge_is_free(straight_edge(0.0, 0.6))  # |u| ≤ 1 at x₀ = 0
    assert not planner.edge_is_free(straight_edge(1.6, 0.6))  # |u| ≤ 0.2 at x₀ = 1.6


def test_edge_inputs_read_the_set_parameters():
    problem = edge_inputs_problem({"u_max": 0.3})
    assert problem.params["U"] == {"u_max": 0.3}
    planner = RRTPlanner(problem, extender=KinodynamicExtender(controls=COMPASS))
    assert planner.edge_is_free(straight_edge(0.0, 0.2))
    assert not planner.edge_is_free(straight_edge(0.0, 0.6))


def test_tree_rewire_and_propagate_cost():
    edge_ab = Edge(
        states=np.array([[0.0, 0.0], [1.0, 0.0]]),
        inputs=np.zeros((1, 2)),
        times=np.array([0.0, 1.0]),
        cost=1.0,
    )
    edge_bc = Edge(
        states=np.array([[1.0, 0.0], [2.0, 0.0]]),
        inputs=np.zeros((1, 2)),
        times=np.array([0.0, 1.0]),
        cost=1.0,
    )
    edge_rc = Edge(
        states=np.array([[0.0, 1.0], [2.0, 0.0]]),
        inputs=np.zeros((1, 2)),
        times=np.array([0.0, 2.0]),
        cost=2.0,
    )
    tree = Tree(Node(np.array([0.0, 0.0]), None, None, 0.0))
    a = tree.add(Node(np.array([1.0, 0.0]), tree.root, edge_ab, 1.0))
    b = tree.add(Node(np.array([2.0, 0.0]), a, edge_bc, 2.0))
    assert any((child is b for child in a.children))
    tree.rewire(b, tree.root, edge_rc)
    assert not any((child is b for child in a.children))
    assert any((child is b for child in tree.root.children))
    assert b.cost_to_come == pytest.approx(2.0)
    assert a.children == []


def test_plot_tree_and_animate_search_smoke():
    mpl = pytest.importorskip("matplotlib")
    mpl.use("Agg")
    problem, _ = make_holonomic_obstacle_problem()
    planner = RRTPlanner(
        problem,
        extender=KinodynamicExtender(controls=COMPASS),
        seed=0,
        max_iterations=2000,
    )
    planner.solve()
    drawn = planner.plot_tree(x_axis=0, y_axis=1, show=False)
    fig, ax = drawn.figure, drawn.axes
    assert fig is not None and ax is not None
    anim = planner.animate_search(x_axis=0, y_axis=1, step=20, show=False)
    assert anim is not None


def test_plot_tree_draws_on_plotly():
    pytest.importorskip("plotly")
    problem, _ = make_holonomic_obstacle_problem()
    planner = RRTPlanner(
        problem,
        extender=KinodynamicExtender(controls=COMPASS),
        seed=0,
        max_iterations=2000,
    )
    planner.solve()
    result = planner.plot_tree(renderer="plotly", show=False)
    assert result.renderer == "plotly"
    assert {trace.type for trace in result.figure.data} == {"scatter"}
    names = {trace.name for trace in result.figure.data}
    assert {"path", "start", "goal"} <= names

    # The tree's edges are one line, broken by NaN between edges
    edges = [n.edge.states for n in planner.tree.nodes if n.parent is not None]
    tree = result.spec.panels[0].layers[0]
    assert np.isnan(tree.x).sum() == len(edges) - 1


def make_steering_extender():
    return SteeringExtender(
        StraightLineSteering(speed=1.0), max_distance=0.6, resolution=0.05
    )


def path_cost(planner) -> float:
    node = planner.solution_node
    if node is None:
        return float("inf")
    return float(node.cost_to_come)


def test_rrt_star_reaches_goal():
    problem, X = make_holonomic_obstacle_problem()
    planner = RRTStarPlanner(
        problem,
        extender=make_steering_extender(),
        seed=0,
        max_iterations=4000,
    )
    solution = planner.solve()
    traj = solution.trajectory
    assert solution.record.reached_goal and solution.success
    assert solution.record.path_length == planner.solution_node.cost_to_come
    assert not solution.record.converged  # no post-goal optimization asked
    assert np.linalg.norm(traj.x[:, -1] - X_GOAL) < 0.5
    assert all((X.contains(traj.x[:, i]) for i in range(traj.x.shape[1])))


def test_rrt_star_reaches_goal_with_kdtree_backend():
    problem, X = make_holonomic_obstacle_problem()
    planner = RRTStarPlanner(
        problem,
        extender=make_steering_extender(),
        seed=0,
        max_iterations=4000,
        nearest_method="kd_tree",
    )
    solution = planner.solve()
    traj = solution.trajectory
    assert solution.record.reached_goal
    assert np.linalg.norm(traj.x[:, -1] - X_GOAL) < 0.5
    assert all((X.contains(traj.x[:, i]) for i in range(traj.x.shape[1])))


def test_rrt_star_improves_path_cost_over_rrt():
    problem, _ = make_holonomic_obstacle_problem()
    extender = make_steering_extender()
    star_costs = []
    rrt_costs = []
    for seed in range(12):
        options = dict(seed=seed, max_iterations=3000)
        rrt = RRTPlanner(problem, extender=extender, **options)
        rrt_record = rrt.solve().record
        star = RRTStarPlanner(problem, extender=extender, **options)
        star_record = star.solve().record
        if rrt_record.reached_goal and star_record.reached_goal:
            rrt_costs.append(path_cost(rrt))
            star_costs.append(path_cost(star))
    assert len(star_costs) >= 8
    assert np.mean(star_costs) <= np.mean(rrt_costs)
    assert sum((s <= r for s, r in zip(star_costs, rrt_costs))) >= 4


def test_rewire_false_is_at_least_as_costly():
    problem, _ = make_holonomic_obstacle_problem()
    extender = make_steering_extender()
    with_rewire = RRTStarPlanner(
        problem,
        extender=extender,
        seed=5,
        max_iterations=2500,
        rewire=True,
    )
    without_rewire = RRTStarPlanner(
        problem,
        extender=extender,
        seed=5,
        max_iterations=2500,
        rewire=False,
    )
    assert with_rewire.solve().record.reached_goal
    assert without_rewire.solve().record.reached_goal
    assert path_cost(with_rewire) <= path_cost(without_rewire) + 1e-09

    # Every node's cost-to-come is the length of its branch, after the rewirings too
    for node in with_rewire.tree.nodes:
        length, below = 0.0, node
        while below.parent is not None:
            length += below.edge.cost
            below = below.parent
        assert node.cost_to_come == pytest.approx(length)


def test_rrt_star_is_deterministic():
    problem, _ = make_holonomic_obstacle_problem()
    extender = make_steering_extender()
    options = dict(seed=11, max_iterations=2000)

    def run():
        planner = RRTStarPlanner(problem, extender=extender, **options)
        traj = planner.solve().trajectory
        return (traj, path_cost(planner))

    (traj_a, cost_a), (traj_b, cost_b) = (run(), run())
    assert np.allclose(traj_a.x, traj_b.x)
    assert cost_a == pytest.approx(cost_b)


def test_rrt_star_infers_rewire_eta_from_extender():
    problem, _ = make_holonomic_obstacle_problem()
    planner = RRTStarPlanner(
        problem,
        extender=make_steering_extender(),
        seed=0,
        max_iterations=10,
    )
    assert planner.max_connection() == pytest.approx(0.6)


def test_rrt_star_requires_rewire_eta_for_unknown_extender():
    problem, _ = make_holonomic_obstacle_problem()

    class DummyExtender:
        def propose(self, *args, **kwargs):
            return []

    planner = RRTStarPlanner(problem, extender=DummyExtender(), seed=0)
    with pytest.raises(ValueError, match="rewire_eta"):
        planner.max_connection()


def test_search_callback_sees_every_extension():
    """The user's callback sees every successful extension, none filtered."""
    calls = []

    class RecordingCallback:
        def __call__(self, step):
            calls.append(step)

    problem, _ = make_holonomic_obstacle_problem()
    planner = RRTPlanner(
        problem,
        extender=make_steering_extender(),
        seed=0,
        max_iterations=200,
    )
    record = planner.solve(callback=RecordingCallback()).record
    assert [step.iteration for step in calls] == list(range(1, record.n_iterations + 1))
    assert calls[-1].phase == "explore"


def test_the_live_plot_filters_for_itself():
    """LiveSearchPlot(after_goal_only=True) draws nothing before the goal; a callback beside it sees every extension."""
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    from minilink.planning import LiveSearchPlot

    _, ax = plt.subplots()
    seen = []
    lines_before_goal = []

    def record(step):
        seen.append(step.phase)
        if not step.reached_goal:
            lines_before_goal.append(len(ax.lines))

    problem, _ = make_holonomic_obstacle_problem()
    planner = RRTStarPlanner(
        problem,
        extender=make_steering_extender(),
        seed=1,
        max_iterations=2500,
        optimize_after_goal=True,
        convergence_patience=100,
    )
    live = LiveSearchPlot(every=25, pause=0.0, after_goal_only=True, ax=ax)
    solved = planner.solve(callback=[live, record]).record
    assert solved.reached_goal
    assert len(seen) == solved.n_iterations
    assert "explore" in seen and "optimize" in seen
    assert lines_before_goal and not any(lines_before_goal)
    assert ax.lines
    plt.close(ax.figure)


def test_live_plot_runs_beside_the_callback():
    """A solve with callback=[record, LiveSearchPlot(...)] hands every step to both."""
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    from minilink.planning import LiveSearchPlot

    calls = []
    problem, _ = make_holonomic_obstacle_problem()
    planner = RRTPlanner(
        problem, extender=make_steering_extender(), seed=0, max_iterations=10
    )
    _, ax = plt.subplots()
    planner.solve(callback=[calls.append, LiveSearchPlot(pause=0.0, ax=ax)])
    assert calls
    assert ax.lines
    plt.close(ax.figure)


@pytest.mark.slow
def test_optimize_after_goal_runs_longer_and_refines_cost():
    problem, _ = make_holonomic_obstacle_problem()
    extender = make_steering_extender()
    base = dict(seed=4, max_iterations=3500, goal_bias=0.05)
    first_hit = RRTStarPlanner(
        problem,
        extender=extender,
        **base,
        optimize_after_goal=False,
    )
    optimized = RRTStarPlanner(
        problem,
        extender=extender,
        **base,
        optimize_after_goal=True,
        cost_tol=0.05,
        convergence_patience=400,
    )
    first_record = first_hit.solve().record
    optimized_record = optimized.solve().record
    assert first_record.reached_goal
    assert optimized_record.reached_goal
    assert optimized_record.n_iterations > first_record.n_iterations
    assert path_cost(optimized) <= path_cost(first_hit) + 1e-09


def test_convergence_patience_stops_search():
    problem, _ = make_holonomic_obstacle_problem()
    planner = RRTStarPlanner(
        problem,
        extender=make_steering_extender(),
        seed=6,
        max_iterations=8000,
        optimize_after_goal=True,
        cost_tol=0.05,
        convergence_patience=50,
    )
    record = planner.solve().record
    assert record.reached_goal
    assert record.converged
    assert record.n_iterations < 8000


def test_record_history_for_animation():
    problem, _ = make_holonomic_obstacle_problem()
    planner = RRTStarPlanner(
        problem,
        extender=make_steering_extender(),
        seed=0,
        max_iterations=800,
    )
    history = planner.solve(record_history=True, history_stride=25).record.history
    assert len(history) >= 2
    assert history[0].iteration == 1
    assert all((frame.tree_edges for frame in history[1:]))


from dataclasses import dataclass
from minilink.core.backends import array_module
from minilink.core.geometry import Sphere
from minilink.core.kinematics import apply, translation
from minilink.dynamics.catalog.vehicles.steering import (
    HolonomicMobileRobot,
)
from minilink.planning.spatial.collision import (
    CollisionBody,
    mount,
    car_outline,
    disc,
    point_probe,
)
from minilink.planning.spatial.scene import Scene
from minilink.core.shaping import (
    inverse_barrier,
    occupancy,
    quadratic_hinge,
)
from minilink.core.fields import Field
from minilink.planning.spatial.workspace_fields import GaussianField


@dataclass(frozen=True)
class _ConstField(Field):
    val: float

    def value(self, x, u=None, t=0.0, params=None):
        return float(self.val)


class _TwoSphereBody(CollisionBody):
    """Two parts: one at the state position, one offset by +2 in x."""

    @property
    def shapes(self):
        return (Sphere(np.zeros(2), 0.1), Sphere(np.zeros(2), 0.2))

    def body_poses(self, x, u=None, t=0.0, params=None):

        def planar(tx, ty):
            return np.array([[1.0, 0.0, tx], [0.0, 1.0, ty], [0.0, 0.0, 1.0]])

        return (planar(x[0], x[1]), planar(x[0] + 2.0, x[1]))


def _holonomic_disc(radius=0.3):
    return mount(disc(radius), on=HolonomicMobileRobot())


def _holonomic_point():
    return mount(point_probe(), on=HolonomicMobileRobot())


def _kinematic_car_body(length=1.6, width=0.5):
    return mount(car_outline(length, width), on=KinematicBicycle())


def test_bind_disc_body_pose():
    body = _holonomic_disc(0.3)
    (T,) = body.body_poses(np.array([1.5, -2.0]))
    assert T.shape == (4, 4)
    assert apply(T, np.zeros(2)) == pytest.approx([1.5, -2.0])


class _Point3D(DynamicSystem):
    """Velocity-controlled point in 3-D whose ``body`` frame sits at its position."""

    def __init__(self):
        super().__init__(state_dim=3, input_dim=3, output_dim=3)

    def f(self, x, u, t=0, params=None):
        return np.asarray(u)

    def tf(self, x, u, t=0, params=None):
        return {"body": translation(x[0], x[1], x[2])}


def test_bind_disc_in_3d():
    body = mount(Sphere(np.zeros(3), 0.5), on=_Point3D())
    (T,) = body.body_poses(np.array([1.0, 2.0, 3.0]))
    assert T.shape == (4, 4)
    assert apply(T, np.zeros(3)) == pytest.approx([1.0, 2.0, 3.0])


def test_multibody_clearance_is_worst_case_over_parts():
    scene = Scene(obstacles=(Sphere([0.0, 0.0], 0.5),))
    value = scene.clearance_field(_TwoSphereBody()).value(np.array([1.0, 0.0]))
    assert np.ndim(value) == 0
    assert value == pytest.approx(min(1.0 - 0.5 - 0.1, 3.0 - 0.5 - 0.2))


def test_bound_disc_clearance_samples():
    scene = Scene(obstacles=(Sphere([2.0, 2.0], 0.5),))
    field = scene.clearance_field(_holonomic_disc(0.3))
    assert field.value(np.array([0.0, 0.0])) == pytest.approx(
        np.hypot(2.0, 2.0) - 0.5 - 0.3
    )
    assert field.value(np.array([2.0, 2.0])) == pytest.approx(-0.5 - 0.3)


def test_bound_car_clearance_depends_on_heading():
    from minilink.core.geometry import Box

    scene = Scene(
        obstacles=(Box([-3.0, -3.0], [-0.4, 3.0]), Box([0.4, -3.0], [3.0, 3.0]))
    )
    field = scene.clearance_field(_kinematic_car_body())
    assert field.value(np.array([0.0, 0.0, np.pi / 2])) > 0.0
    assert field.value(np.array([0.0, 0.0, 0.0])) < 0.0


def test_bound_frame_mismatch_raises():
    sys = HolonomicMobileRobot()
    body = mount(disc(0.1), on=sys, frame="missing")
    with pytest.raises(KeyError):
        body.body_poses(np.array([0.0, 0.0]))


class _TwoFramePlant:
    def __init__(self):
        self.params = {}

    def tf(self, x, u=None, t=0.0, params=None):
        from minilink.core.kinematics import translation

        return {
            "f1": translation(x[0], x[1], 0.0),
            "f2": translation(x[0] + 1.0, x[1], 0.0),
        }


def test_bind_multi_frame():
    scene = Scene(obstacles=(Sphere([0.0, 0.0], 0.5),))
    body = mount([("f1", disc(0.1)), ("f2", disc(0.2))], on=_TwoFramePlant())
    value = scene.clearance_field(body).value(np.array([0.0, 0.0]))
    assert value == pytest.approx(min(-0.5 - 0.1, 1.0 - 0.5 - 0.2))


def test_bound_jax_twin_margin_matches_and_differentiates():
    jax = pytest.importorskip("jax")
    import jax.numpy as jnp

    scene = Scene(obstacles=(Sphere([2.0, 2.0], 0.5),))
    sys = HolonomicMobileRobot()
    free = scene.clearance_field(mount(disc(0.3), on=sys)).as_set()
    x = np.array([0.0, 0.0])
    assert float(free.margin(jnp.array(x))[0]) == pytest.approx(
        float(free.margin(x)[0])
    )
    gradient = jax.grad(lambda q: jnp.sum(free.margin(q)))(jnp.array(x))
    assert np.asarray(gradient).shape == (2,)


def test_clearance_pipeline_in_3d():
    scene = Scene(obstacles=(Sphere([0.0, 0.0, 0.0], 1.0),))
    body = mount(Sphere(np.zeros(3), 0.5), on=_Point3D())
    field = scene.clearance_field(body)
    assert field.value(np.array([3.0, 0.0, 0.0])) == pytest.approx(3.0 - 1.0 - 0.5)
    free = field.as_set()
    assert free.contains(np.array([3.0, 0.0, 0.0]))
    assert not free.contains(np.array([0.5, 0.0, 0.0]))


def test_empty_scene_raises():
    scene = Scene()
    with pytest.raises(ValueError):
        scene.clearance(np.zeros(2))
    with pytest.raises(ValueError):
        scene.clearance_field(_holonomic_disc(0.3))


def test_gaussian_field_peak_and_decay():
    field = GaussianField(center=[1.0, 2.0], amplitude=3.0, sigma=0.5)
    assert field.density(np.array([1.0, 2.0])) == pytest.approx(3.0)
    assert field.density(np.array([2.0, 2.0])) == pytest.approx(
        3.0 * np.exp(-0.5 * (1.0 / 0.5) ** 2)
    )


def test_scene_cost_density_sums_workspace_fields():
    f1 = GaussianField(center=[0.0, 0.0], amplitude=1.0, sigma=1.0)
    f2 = GaussianField(center=[1.0, 0.0], amplitude=2.0, sigma=1.0)
    scene = Scene(workspace_fields=(f1, f2))
    p = np.array([0.0, 0.0])
    assert scene.cost_density(p) == pytest.approx(f1.density(p) + f2.density(p))


def test_cost_field_value_at_robot_position():
    center = np.array([2.0, 2.0])
    scene = Scene(
        workspace_fields=(GaussianField(center=center, amplitude=1.5, sigma=0.8),)
    )
    x = np.array([0.0, 0.0])
    assert scene.cost_field(_holonomic_disc(0.3)).value(x) == pytest.approx(
        scene.cost_density(x)
    )


def test_cost_field_as_cost_weight_and_peak():
    scene = Scene(
        workspace_fields=(GaussianField(center=[0.0, 0.0], amplitude=2.0, sigma=0.5),)
    )
    cost = scene.cost_field(_holonomic_disc(0.2)).as_cost(weight=4.0)
    at_peak = cost.g(np.array([0.0, 0.0]), np.zeros(1))
    far = cost.g(np.array([5.0, 0.0]), np.zeros(1))
    assert at_peak == pytest.approx(8.0)
    assert at_peak > far


def test_cost_field_as_constraint_keep_out_band():
    scene = Scene(
        workspace_fields=(GaussianField(center=[0.0, 0.0], amplitude=1.0, sigma=0.5),)
    )
    keep_out = scene.cost_field(_holonomic_point()).as_set(upper=0.2)
    assert keep_out.contains(np.array([2.0, 0.0]))
    assert not keep_out.contains(np.array([0.0, 0.0]))


def test_empty_workspace_fields_return_zero_density_and_cost_field():
    scene = Scene()
    assert scene.cost_density(np.zeros(2)) == pytest.approx(0.0)
    assert scene.cost_field(_holonomic_disc(0.3)).value(
        np.array([1.0, 2.0])
    ) == pytest.approx(0.0)


def test_fieldset_contains_matches_minkowski_sum():
    center, obstacle_r, robot_r = (np.array([2.0, 2.0]), 0.5, 0.3)
    scene = Scene(obstacles=(Sphere(center, obstacle_r),))
    free = scene.clearance_field(_holonomic_disc(robot_r)).as_set()
    rng = np.random.default_rng(0)
    for x in rng.uniform(-1.0, 5.0, size=(200, 2)):
        expected_free = np.linalg.norm(x - center) >= obstacle_r + robot_r
        assert free.contains(x) == expected_free


def test_sphere_radius_shifts_free_boundary():
    scene = Scene(obstacles=(Sphere([0.0, 0.0], 0.5),))
    x = np.array([0.65, 0.0])
    assert scene.clearance_field(_holonomic_point()).as_set().contains(x)
    assert not scene.clearance_field(_holonomic_disc(0.3)).as_set().contains(x)


def test_fieldset_bound_mechanics():
    f = _ConstField(0.5)
    assert f.as_set(lower=0.0).contains(np.zeros(1))
    assert not f.as_set(lower=None, upper=0.2).contains(np.zeros(1))
    assert f.as_set(lower=0.0, upper=1.0).contains(np.zeros(1))


def test_fieldset_requires_a_bound():
    with pytest.raises(ValueError):
        _ConstField(1.0).as_set(lower=None, upper=None)


def test_fieldcost_weight_and_shaping():
    f = _ConstField(2.0)
    assert f.as_cost(weight=3.0).g(np.zeros(2), np.zeros(1)) == pytest.approx(6.0)
    squared = f.as_cost(weight=1.0, shaping=lambda v: v**2)
    assert squared.g(np.zeros(2), np.zeros(1)) == pytest.approx(4.0)


def test_cross_export_constraint_and_barrier_cost():
    scene = Scene(obstacles=(Sphere([0.0, 0.0], 0.5),))
    field = scene.clearance_field(_holonomic_disc(0.3))
    free = field.as_set()

    def barrier(v):
        xp = array_module(v)
        return xp.maximum(0.2 - v, 0.0) ** 2

    cost = field.as_cost(weight=10.0, shaping=barrier)
    inside, far = (np.array([0.0, 0.0]), np.array([3.0, 0.0]))
    assert not free.contains(inside)
    assert free.contains(far)
    assert cost.g(inside, np.zeros(2)) > 1.0
    assert cost.g(far, np.zeros(2)) == pytest.approx(0.0)


def test_quadratic_hinge():
    s = quadratic_hinge(threshold=1.0)
    assert s(np.asarray(2.0)) == pytest.approx(0.0)
    assert s(np.asarray(0.0)) == pytest.approx(1.0)
    assert s(np.asarray(-1.0)) == pytest.approx(4.0)


def test_inverse_barrier_blows_up_at_contact():
    s = inverse_barrier(epsilon=0.1)
    assert s(np.asarray(1.0)) == pytest.approx(1.0)
    assert s(np.asarray(0.0)) == pytest.approx(100.0)
    assert s(np.asarray(-5.0)) == pytest.approx(100.0)


def test_occupancy_is_bounded_unit_interval():
    s = occupancy(scale=0.5)
    assert s(np.asarray(0.0)) == pytest.approx(0.5)
    assert s(np.asarray(5.0)) < 0.001
    assert s(np.asarray(-5.0)) > 1.0 - 0.001


def test_shaping_composes_with_clearance_field():
    scene = Scene(obstacles=(Sphere([0.0, 0.0], 0.5),))
    field = scene.clearance_field(_holonomic_disc(0.2))
    bounded = field.as_cost(weight=3.0, shaping=occupancy(scale=0.1))
    assert 0.0 <= bounded.g(np.array([0.0, 0.0]), np.zeros(2)) <= 3.0
    assert bounded.g(np.array([5.0, 0.0]), np.zeros(2)) < 0.01


def test_jax_twin_margin_matches_and_differentiates():
    jax = pytest.importorskip("jax")
    import jax.numpy as jnp

    scene = Scene(obstacles=(Sphere([2.0, 2.0], 0.5),))
    free = scene.clearance_field(_holonomic_disc(0.3)).as_set()
    x = np.array([0.0, 0.0])
    assert float(free.margin(jnp.array(x))[0]) == pytest.approx(
        float(free.margin(x)[0])
    )
    gradient = jax.grad(lambda q: jnp.sum(free.margin(q)))(jnp.array(x))
    assert np.asarray(gradient).shape == (2,)


def test_scene_plot_smoke():
    import os

    os.environ.setdefault("MPLBACKEND", "Agg")
    import matplotlib

    matplotlib.use("Agg", force=True)
    scene = Scene(
        obstacles=(Sphere([4.0, 0.0], 0.5),),
        workspace_fields=(GaussianField([2.0, 1.5], 2.0, 1.0),),
    )
    drawn = scene.plot(show=False)
    fig, ax = drawn.figure, drawn.axes
    assert fig is not None
    assert ax is not None
    drawn = scene.plot(show=False, body=_holonomic_disc(0.25), x=np.array([2.0, 0.0]))
    fig, ax = drawn.figure, drawn.axes
    assert len(ax.patches) >= 2
    ax = scene.plot(show=False, body=_holonomic_point(), x=np.array([2.0, 0.0])).axes
    assert len(ax.lines) >= 1


def test_drawn_shapes_span_their_bounds():
    """Each shape's outlines span shape_bounds: an inflated box grows, rounded."""
    from minilink.core.geometry import Box, Inflated, Union
    from minilink.planning.spatial.plotting import shape_bounds, shape_outlines

    box = Box([0.0, 0.0], [2.0, 1.0])
    shapes = [
        Sphere([1.0, 2.0], 0.5),
        box,
        Inflated(box, 0.3),
        Inflated(Sphere([1.0, 2.0], 0.5), 0.2),
        Union((Inflated(box, 0.4), Sphere([4.0, 0.0], 0.5))),
    ]
    for shape in shapes:
        outlines = shape_outlines(shape)
        x = np.concatenate([x for x, _ in outlines])
        y = np.concatenate([y for _, y in outlines])
        (x_lo, x_hi), (y_lo, y_hi) = shape_bounds(shape)
        np.testing.assert_allclose(
            [x.min(), x.max(), y.min(), y.max()], [x_lo, x_hi, y_lo, y_hi], atol=1e-9
        )


def test_the_cost_field_samples_the_point_probe_cost():
    from minilink.planning.spatial.plotting import sampled_costs

    scene = Scene(obstacles=(Sphere([2.0, 0.0], 0.5),))
    body = _holonomic_point()
    cost = scene.clearance_field(body).as_cost(
        weight=4.0, shaping=inverse_barrier(epsilon=0.1)
    )
    bounds = ((-1.0, 4.0), (-2.0, 2.0))
    xs, ys, Z = sampled_costs(
        [cost],
        bounds=bounds,
        grid_shape=(5, 4),
        state_dim=2,
        u=None,
        t=0.0,
        params=None,
    )
    p = np.array([xs[2], ys[1]])
    assert Z[1, 2] == pytest.approx(cost.g(p, np.zeros(1)))


def test_the_cost_field_of_an_obstacle_is_radially_symmetric():
    from minilink.planning.spatial.plotting import plot_cost_field

    scene = Scene(obstacles=(Sphere([2.0, 0.0], 0.5),))
    cost = scene.clearance_field(_holonomic_point()).as_cost(weight=1.0)
    bounds = ((0.0, 4.0), (-2.0, 2.0))
    heatmap = (
        plot_cost_field([cost], bounds=bounds, grid_shape=(41, 21), renderer=None)
        .spec.panels[0]
        .layers[0]
    )
    xs, ys, Z = heatmap.x, heatmap.y, heatmap.z
    row = Z[int(np.argmin(np.abs(ys))), :]
    left = row[xs < 2.0]
    right = row[xs > 2.0]
    assert np.allclose(left, right[::-1], rtol=0.0, atol=1e-12)
    assert heatmap.cmap == "turbo" and heatmap.vmin == 0.0


def test_a_cost_field_takes_the_scene_and_draws_its_surface(tmp_path):
    import os

    os.environ.setdefault("MPLBACKEND", "Agg")
    import matplotlib

    matplotlib.use("Agg", force=True)
    import matplotlib.pyplot as plt

    from minilink.planning.spatial.plotting import plot_cost_field

    scene = Scene(obstacles=(Sphere([1.0, 0.0], 0.4),))
    body = _holonomic_point()
    bounds = ((-1.0, 3.0), (-1.0, 1.0))
    path = scene.clearance_field(body).as_cost(weight=1.0)
    corridor = scene.clearance_field(body).as_cost(weight=2.0)
    obstacle = scene.clearance_field(body).as_cost(weight=3.0)
    costs = [path, corridor, obstacle]
    flat = plot_cost_field(
        costs,
        bounds=bounds,
        grid_shape=(16, 14),
        log_scale=True,
        title="2D",
        show=False,
    )
    both = scene.plot(ax=flat.axes, bounds=bounds, show_density=False, title="")
    surface = plot_cost_field(
        costs,
        bounds=bounds,
        grid_shape=(16, 14),
        log_scale=True,
        is_3d=True,
        title="3D",
        show=False,
    )
    assert flat.axes.get_title() == "2D" and surface.axes.get_title() == "3D"
    assert len(flat.figure.axes) == 2 and len(surface.figure.axes) == 2
    assert both.figure is flat.figure and len(both.spec.panels[0].layers) > 1
    assert flat.save(tmp_path / "flat.png").exists()
    assert surface.save(tmp_path / "surface.png").exists()
    plt.close("all")


def test_the_spatial_plots_draw_on_plotly():
    pytest.importorskip("plotly")
    from minilink.planning.spatial.plotting import (
        plot_cost_field,
        plot_track,
    )

    scene = Scene(
        obstacles=(Sphere([4.0, 0.0], 0.5),),
        workspace_fields=(GaussianField([2.0, 1.5], 2.0, 1.0),),
    )
    drawn = scene.plot(renderer="plotly", show=False, show_clearance_contour=True)
    types = [trace.type for trace in drawn.figure.data]
    assert types[0] == "heatmap" and "contour" in types
    assert any(getattr(trace, "fill", None) == "toself" for trace in drawn.figure.data)

    track = ReferenceTrack(from_waypoints([[0, 0], [5, 1], [10, 0]]), half_width=0.8)
    drawn = plot_track(track, renderer="plotly", show=False, show_waypoints=False)
    assert [trace.name for trace in drawn.figure.data] == ["corridor", None, "path"]

    cost = scene.clearance_field(_holonomic_point()).as_cost(weight=1.0)
    bounds = ((0.0, 6.0), (-2.0, 2.0))
    drawn = plot_cost_field(
        [cost],
        bounds=bounds,
        grid_shape=(12, 8),
        log_scale=True,
        renderer="plotly",
        show=False,
    )
    assert [trace.type for trace in drawn.figure.data] == ["heatmap"]
    drawn = plot_cost_field(
        [cost],
        bounds=bounds,
        grid_shape=(12, 8),
        is_3d=True,
        renderer="plotly",
        show=False,
    )
    assert [trace.type for trace in drawn.figure.data] == ["surface"]


import os
from minilink.dynamics.catalog.vehicles.steering import HolonomicMobileRobot
from minilink.planning.spatial.collision import mount, disc, point_probe
from minilink.core.geometry.paths import PolylinePath, from_waypoints
from minilink.core.shaping import quadratic_excess
from minilink.planning.spatial.track import ReferenceTrack

_HOLONOMIC = HolonomicMobileRobot()


def _disc(radius=0.3):
    return mount(disc(radius), on=_HOLONOMIC)


def _point():
    return mount(point_probe(), on=_HOLONOMIC)


def test_polyline_distance_to_segment():
    path = PolylinePath([[0.0, 0.0], [10.0, 0.0]])
    assert path.distance(np.array([5.0, 2.0])) == pytest.approx(2.0)
    assert path.distance(np.array([-1.0, 0.0])) == pytest.approx(1.0)
    assert path.distance(np.array([11.0, 0.0])) == pytest.approx(1.0)


def test_polyline_project_and_at_roundtrip():
    path = PolylinePath([[0.0, 0.0], [3.0, 4.0], [3.0, 9.0]])
    s, closest = path.project(np.array([3.0, 4.0]))
    assert s == pytest.approx(5.0)
    assert closest == pytest.approx([3.0, 4.0])
    assert path.at(5.0) == pytest.approx([3.0, 4.0])
    assert path.total_length == pytest.approx(10.0)


def test_polyline_at_and_tangent_take_a_vector_of_arc_lengths():
    path = PolylinePath([[0.0, 0.0], [3.0, 4.0], [3.0, 9.0], [3.0, 9.0]])
    s = np.array([-1.0, 0.0, 2.5, 5.0, 7.0, 10.0, 12.0])
    points = path.at(s)
    tangents = path.tangent(s)
    assert points.shape == tangents.shape == (s.size, 2)
    for k, s_k in enumerate(s):
        np.testing.assert_allclose(points[k], path.at(s_k), rtol=0, atol=1e-15)
        np.testing.assert_allclose(tangents[k], path.tangent(s_k), rtol=0, atol=1e-15)


def test_the_paths_import_from_core_geometry_alone():
    """The path names live on minilink.core.geometry; planning.spatial keeps the scene names."""
    import minilink.core.geometry as geometry
    import minilink.planning.spatial as spatial

    paths = {"PolylinePath", "ReferencePath", "circuit_waypoints", "from_waypoints"}

    assert paths <= set(geometry.__all__)
    assert not paths & set(spatial.__all__)
    assert not any(hasattr(spatial, name) for name in paths)
    assert {"ReferenceTrack", "Scene", "mount"} <= set(spatial.__all__)


def test_from_waypoints_default_is_polyline():
    path = from_waypoints([[0, 0], [1, 0], [1, 1]])
    assert isinstance(path, PolylinePath)
    assert path.distance(np.array([0.5, 0.5])) == pytest.approx(0.5)


def test_corridor_margin_inside_and_outside():
    track = ReferenceTrack(from_waypoints([[0, 0], [10, 0]]), half_width=1.5)
    assert track.corridor_margin(np.array([5.0, 1.0])) == pytest.approx(0.5)
    assert track.corridor_margin(np.array([5.0, 2.0])) == pytest.approx(-0.5)


def test_corridor_field_subtracts_robot_radius():
    track = ReferenceTrack(from_waypoints([[0, 0], [10, 0]]), half_width=1.0)
    field = track.corridor_field(_disc(0.3))
    assert field.value(np.array([5.0, 1.0])) == pytest.approx(-0.3)


def test_path_distance_field_uses_robot_probes():
    track = ReferenceTrack(from_waypoints([[0, 0], [10, 0]]), half_width=2.0)
    field = track.distance_field(_disc(0.3))
    assert field.value(np.array([5.0, 1.0])) == pytest.approx(0.7)


def test_corridor_field_as_constraint():
    track = ReferenceTrack(from_waypoints([[0, 0], [10, 0]]), half_width=1.0)
    inside = track.corridor_field(_point()).as_set(lower=0.0)
    assert inside.contains(np.array([5.0, 0.5]))
    assert not inside.contains(np.array([5.0, 2.0]))


def test_path_distance_as_soft_cost():
    track = ReferenceTrack(from_waypoints([[0, 0], [10, 0]]), half_width=1.0)
    cost = track.distance_field(_point()).as_cost(
        weight=2.0, shaping=quadratic_excess(threshold=0.0)
    )
    on_path = np.array([5.0, 0.0])
    off_path = np.array([5.0, 2.0])
    assert cost.g(on_path, np.zeros(1)) == pytest.approx(0.0)
    assert cost.g(off_path, np.zeros(1)) == pytest.approx(2.0 * 2.0**2)


def test_obstacle_and_corridor_compose():
    scene = Scene(obstacles=(Sphere([5.0, 0.0], 0.5),))
    track = ReferenceTrack(from_waypoints([[0, 0], [10, 0]]), half_width=1.0)
    body = _point()
    free = scene.clearance_field(body).as_set() & track.corridor_field(body).as_set(
        lower=0.0
    )
    assert free.contains(np.array([1.0, 0.2]))
    assert not free.contains(np.array([5.0, 0.0]))
    assert not free.contains(np.array([1.0, 2.0]))


def test_jax_path_project_sample_tangent_match_numpy():
    jax = pytest.importorskip("jax")
    import jax.numpy as jnp

    path = PolylinePath([[0.0, 0.0], [3.0, 4.0], [3.0, 9.0]])
    p = np.array([3.0, 4.0])
    s_np, q_np = path.project(p)
    s_jax, q_jax = path.project(jnp.array(p))
    assert float(s_jax) == pytest.approx(float(s_np))
    assert np.asarray(q_jax) == pytest.approx(q_np)
    assert np.asarray(path.at(jnp.array(5.0))) == pytest.approx(path.at(5.0))
    assert np.asarray(path.tangent(jnp.array(5.0))) == pytest.approx(path.tangent(5.0))
    grad = jax.grad(lambda q: path.project(q)[0])(jnp.array(p, dtype=float))
    assert np.asarray(grad).shape == (2,)


def test_jax_path_distance_matches():
    jax = pytest.importorskip("jax")
    import jax.numpy as jnp

    track = ReferenceTrack(from_waypoints([[0, 0], [10, 0]]), half_width=1.0)
    field = track.corridor_field(_point())
    x = np.array([4.0, 0.3])
    np_val = float(field.value(x))
    jax_val = float(field.value(jnp.array(x)))
    assert jax_val == pytest.approx(np_val)
    grad = jax.grad(lambda q: field.value(q))(jnp.array(x))
    assert np.asarray(grad).shape == (2,)


def test_jax_path_distance_has_a_gradient_on_the_path():
    """On the path the distance is zero and its derivative zero, never NaN."""
    jax = pytest.importorskip("jax")
    import jax.numpy as jnp

    for closed in (False, True):
        path = PolylinePath([[0.0, 0.0], [10.0, 0.0], [10.0, 10.0]], closed=closed)
        on_path = np.array(jax.grad(path.distance)(jnp.array([5.0, 0.0])))
        off_path = np.array(jax.grad(path.distance)(jnp.array([5.0, 1.0])))

        assert on_path == pytest.approx([0.0, 0.0], abs=0.0)
        assert off_path == pytest.approx([0.0, 1.0], abs=1e-12)


def test_plot_track_smoke():
    os.environ.setdefault("MPLBACKEND", "Agg")
    import matplotlib

    matplotlib.use("Agg", force=True)
    track = ReferenceTrack(from_waypoints([[0, 0], [5, 1], [10, 0]]), half_width=0.8)
    drawn = track.plot(show=False)
    fig, ax = drawn.figure, drawn.axes
    assert fig is not None
    assert len(ax.lines) >= 1


class TestTrajoptSuccessSemantics(unittest.TestCase):
    """S09: success means the plan satisfies the constraints, not the solver's mood."""

    def _pendulum_problem(self, u_max, tf=3.0):
        from minilink.dynamics.catalog.pendulum.pendulum import Pendulum

        plant = Pendulum()
        plant.inputs["u"].lower = np.array([-u_max])
        plant.inputs["u"].upper = np.array([u_max])
        goal = np.array([np.pi, 0.0])
        return PlanningProblem(
            plant,
            x0=np.zeros(2),
            Xf=SingletonSet(goal),
            horizon=tf,
            cost=QuadraticCost.from_system(plant, Q=np.eye(2), R=np.eye(1), x_bar=goal),
            U=plant.input_box,
        )

    def test_feasible_plan_records_violations_and_succeeds(self):
        plan = TrajectoryOptimizationPlanner(
            self._pendulum_problem(20.0),
            n_steps=20,
            transcription="direct_collocation",
            backend="numpy",
        ).solve()
        md = plan.record
        self.assertTrue(md.success)
        self.assertTrue(md.feasible)
        self.assertIsNotNone(md.max_equality_violation)
        self.assertLessEqual(md.max_equality_violation, 1e-5)
        self.assertLessEqual(md.max_bound_violation, 1e-5)

    def test_unactuated_swing_up_is_reported_infeasible(self):
        plan = TrajectoryOptimizationPlanner(
            self._pendulum_problem(0.0, tf=1.0),
            n_steps=10,
            transcription="direct_collocation",
            backend="numpy",
        ).solve()
        md = plan.record
        self.assertFalse(md.feasible)
        self.assertFalse(md.success)
        self.assertGreater(md.max_equality_violation, 1e-3)

    def test_solver_success_on_an_infeasible_plan_is_not_success(self):
        from dataclasses import replace
        from unittest import mock

        from minilink.optimization.optimizer import Optimizer

        original_solve = Optimizer.solve

        def lying_solve(optimizer, *args, **kwargs):
            result = original_solve(optimizer, *args, **kwargs)
            return replace(result, success=True, message="solver claims success")

        with mock.patch.object(Optimizer, "solve", lying_solve):
            plan = TrajectoryOptimizationPlanner(
                self._pendulum_problem(0.0, tf=1.0),
                n_steps=10,
                transcription="direct_collocation",
                backend="numpy",
            ).solve()
        self.assertEqual(plan.record.message, "solver claims success")
        self.assertTrue(plan.record.optimizer_success)
        self.assertFalse(plan.record.feasible)
        self.assertFalse(plan.success)


class TestTextbookOptions(unittest.TestCase):
    """live_plot builds the trajopt callback."""

    def test_trajopt_live_plot_builds_a_callback(self):
        from minilink.dynamics.catalog.pendulum.pendulum import Pendulum
        from minilink.planning.trajectory_optimization.live_plot import (
            LiveTrajectoryPlotCallback,
        )

        plant = Pendulum()
        goal = np.array([np.pi, 0.0])
        problem = PlanningProblem(
            plant,
            x0=np.zeros(2),
            Xf=SingletonSet(goal),
            horizon=1.0,
            cost=QuadraticCost.from_system(plant, Q=np.eye(2), R=np.eye(1), x_bar=goal),
            U=plant.input_box,
        )
        planner = TrajectoryOptimizationPlanner(
            problem, n_steps=5, transcription="direct_collocation"
        )
        self.assertIsNotNone(
            planner.build_callback(
                None, planner.problem, "numpy", [], None, live_plot=True
            )
        )
        self.assertIsNone(
            planner.build_callback(None, planner.problem, "numpy", [], None)
        )
        self.assertTrue(callable(LiveTrajectoryPlotCallback))

    def test_trajopt_live_plot_composes_with_a_user_callback(self):
        from unittest import mock

        from minilink.dynamics.catalog.pendulum.pendulum import Pendulum

        plant = Pendulum()
        goal = np.array([np.pi, 0.0])
        problem = PlanningProblem(
            plant,
            x0=np.zeros(2),
            Xf=SingletonSet(goal),
            horizon=1.0,
            cost=QuadraticCost.from_system(plant, Q=np.eye(2), R=np.eye(1), x_bar=goal),
            U=plant.input_box,
        )
        seen = []
        planner = TrajectoryOptimizationPlanner(
            problem, n_steps=5, transcription="direct_collocation"
        )
        live = mock.MagicMock()
        with mock.patch(
            "minilink.planning.trajectory_optimization.live_plot."
            "LiveTrajectoryPlotCallback",
            return_value=live,
        ):
            progress = planner.build_callback(
                mock.MagicMock(),
                planner.problem,
                "numpy",
                [],
                None,
                callback=seen.append,
                live_plot=True,
            )
            planner.iteration_from_z = lambda *a, **k: "iteration"
            progress(np.zeros(3), 0.0, 0.0)
        self.assertEqual(seen, ["iteration"])
        live.assert_called_once_with("iteration")

    def test_trajopt_takes_a_list_of_callbacks(self):
        from minilink.dynamics.catalog.pendulum.pendulum import Pendulum

        plant = Pendulum()
        goal = np.array([np.pi, 0.0])
        problem = PlanningProblem(
            plant,
            x0=np.zeros(2),
            Xf=SingletonSet(goal),
            horizon=1.0,
            cost=QuadraticCost.from_system(plant, Q=np.eye(2), R=np.eye(1), x_bar=goal),
            U=plant.input_box,
        )
        planner = TrajectoryOptimizationPlanner(
            problem, n_steps=5, transcription="direct_collocation"
        )
        first, second = [], []
        planner.solve(callback=[first.append, second.append])
        self.assertGreater(len(first), 0)
        self.assertEqual(first, second)

    def test_the_live_plot_of_a_tuning_program_updates_its_figure(self):
        pytest.importorskip("jax")  # gd needs the gradient a JAX compile gives
        import matplotlib

        from minilink import IntegralImpedance, Optimizer
        from minilink.dynamics.catalog.pendulum.pendulum import Pendulum
        from minilink.planning import live_plot

        matplotlib.use("Agg")
        plant = Pendulum()
        ctl = IntegralImpedance(Kp=1.0, Ki=0.0, Kd=1.0)
        problem = PlanningProblem(
            plant,
            x0=np.array([0.5, 0.0]),
            horizon=0.5,
            cost=QuadraticCost.from_system(plant, Q=np.eye(2), R=0.01 * np.eye(1)),
        )
        pe = problem.compile(ctl, dt=0.1)
        wrt = ["controller.Kp", "controller.Kd"]
        program = pe.program(wrt)
        cb = live_plot(pe, program, every=1, pause=0.0)
        Optimizer(
            program,
            method="gd",
            learning_rate=0.1,
            max_iterations=2,
        ).solve(callback=cb)
        self.assertIsNotNone(cb.plotter.fig)
        self.assertGreater(len(cb.plotter.lines), 0)


def test_rrt_default_extender_is_bang_bang_from_input_bounds():
    """``RRTPlanner(problem)`` needs no extender: corners of ``problem.U`` plus its centre."""
    from minilink.planning.search.extenders import bang_bang_controls

    problem, X = make_holonomic_obstacle_problem()
    planner = RRTPlanner(problem, seed=0, max_iterations=50)
    assert isinstance(planner.extender, KinodynamicExtender)
    controls = planner.extender.candidate_controls(problem, np.random.default_rng(0))
    lower, upper = problem.U.box.lower, problem.U.box.upper
    assert len(controls) == 1 + 2**lower.size
    assert any(np.allclose(u, 0.5 * (lower + upper)) for u in controls)
    assert any(np.allclose(u, lower) for u in controls)
    assert any(np.allclose(u, upper) for u in controls)
    assert bang_bang_controls(problem.U)[0].shape == lower.shape


def test_rrt_star_defaults_its_extender_and_metric_like_rrt():
    """``RRTStarPlanner(problem)`` takes RRTPlanner's defaults: the bang-bang extender, euclidean."""
    from minilink.planning.search.metric import euclidean

    problem, _ = make_holonomic_obstacle_problem()
    star = RRTStarPlanner(problem, seed=0, max_iterations=50)
    plain = RRTPlanner(problem, seed=0, max_iterations=50)
    assert isinstance(star.extender, KinodynamicExtender)
    assert star.metric is euclidean and plain.metric is euclidean
    rng = np.random.default_rng(0)
    star_controls = star.extender.candidate_controls(problem, rng)
    plain_controls = plain.extender.candidate_controls(problem, rng)
    np.testing.assert_array_equal(star_controls, plain_controls)


def test_collocation_bounds_are_the_boxes_only():
    """A box ``X`` is lowered to the decision bounds; ``X = box & free`` puts none and is a constraint."""
    from minilink.core.sets import CallableSet
    from minilink.planning.trajectory_optimization.direct_collocation import (
        constrained_roles,
    )
    from minilink.planning.trajectory_optimization.direct_collocation import (
        DirectCollocationTranscription,
    )

    class DoubleIntegrator(DynamicSystem):
        def __init__(self):
            super().__init__(state_dim=2, input_dim=1, output_dim=2)
            self.state.lower = np.array([-2.0, -3.0])
            self.state.upper = np.array([2.0, 3.0])
            self.inputs["u"].lower = np.array([-1.0])
            self.inputs["u"].upper = np.array([1.0])

        def f(self, x, u, t=0, params=None):
            return np.array([x[1], u[0]])

    sys = DoubleIntegrator()
    cost = QuadraticCost.from_system(sys)
    free = CallableSet(lambda z, t, params: np.reshape(1.0 - abs(z[0]), (1,)))
    boxed = PlanningProblem(
        sys,
        x0=np.zeros(2),
        Xf=SingletonSet(np.ones(2)),
        cost=cost,
        horizon=1.0,
        X=sys.state.box,
        U=sys.input_box,
    )
    mixed = PlanningProblem(
        sys,
        x0=np.zeros(2),
        Xf=SingletonSet(np.ones(2)),
        cost=cost,
        horizon=1.0,
        X=sys.state.box & free,
        U=sys.input_box,
    )
    transcription = DirectCollocationTranscription(n_steps=4)
    lower_boxed, upper_boxed = transcription.decision_bounds(boxed)
    lower_mixed, upper_mixed = transcription.decision_bounds(mixed)
    n_state_knots = 2 * transcription.n_knots

    # A box is lowered to the bounds; a box met with another set is a constraint
    assert np.all(np.isfinite(lower_boxed)) and np.all(np.isfinite(upper_boxed))
    assert np.all(np.isinf(lower_mixed[:n_state_knots]))
    assert np.all(np.isinf(upper_mixed[:n_state_knots]))
    np.testing.assert_allclose(lower_mixed[n_state_knots:], lower_boxed[n_state_knots:])
    assert "X" in constrained_roles(mixed) and "X" not in constrained_roles(boxed)


def test_box_probes_stay_at_the_solver_boundary():
    """RULES 4.3: a tool asks a set for its bounding box; only the NLP lowering may probe a box type."""
    import ast
    import pathlib

    import minilink

    root = pathlib.Path(minilink.__file__).parent
    lowering = {
        "planning/trajectory_optimization/direct_collocation.py",
        "planning/trajectory_optimization/shooting.py",
        "planning/dynamic_programming/discretizer.py",
        "core/inspect.py",  # the printer names the set's type; reporting, not math
    }
    offenders = []
    for path in sorted(root.rglob("*.py")):
        rel = path.relative_to(root).as_posix()
        if rel.startswith("experimental/") or rel in lowering:
            continue
        for node in ast.walk(ast.parse(path.read_text(encoding="utf-8"))):
            if not (
                isinstance(node, ast.Call)
                and getattr(node.func, "id", None) == "isinstance"
            ):
                continue
            if len(node.args) == 2:
                names = {
                    n.id for n in ast.walk(node.args[1]) if isinstance(n, ast.Name)
                }
                if names & {"BoxSet", "BoxInputSet"}:
                    offenders.append(f"{rel}:{node.lineno}")
    assert offenders == [], offenders


def test_a_track_draws_and_overlays_its_corridor_at_half_width_from_the_centerline():
    from minilink.planning import TrackCorridorOverlay, plot_track

    track = ReferenceTrack(from_waypoints([[0, 0], [10, 0]]), half_width=1.5)

    # The overlay: both edges and the centerline, in the world frame, at y = ±w and 0
    geometry = TrackCorridorOverlay(track, n_samples=5).get_kinematic_geometry()
    edges = [line.pts[:, 1] for line in geometry["world"]]
    np.testing.assert_allclose(edges, [[1.5] * 5, [-1.5] * 5, [0.0] * 5])
    wide = TrackCorridorOverlay(track, n_samples=5, line_scale=4.0)
    np.testing.assert_allclose(
        [line.linewidth for line in wide.get_kinematic_geometry()["world"]],
        [4.0 * line.linewidth for line in geometry["world"]],
    )

    # The plot: the same three polylines on one axes
    import matplotlib.pyplot as plt

    drawn = plot_track(track, show=False)
    fig, ax = drawn.figure, drawn.axes
    assert len(ax.get_lines()) >= 3
    plt.close(fig)


def test_an_output_port_limit_meets_the_input_box_in_one_U():
    """A limit the model publishes, ``P = F v ≤ P_max``, held with the input box by trajectory optimization."""
    from minilink import DynamicSystem, PlanningProblem, QuadraticCost
    from minilink.core.fields import OutputField
    from minilink.core.sets import IntersectionInputSet
    from minilink.planning import TrajectoryOptimizationPlanner

    class Cart(DynamicSystem):
        """``m v̇ = F``, its drive power ``P = F v`` an output port."""

        def __init__(self):
            super().__init__(state_dim=2, input_dim=1)
            self.params = {"m": 1.0}
            self.inputs["u"].lower = np.array([-4.0])
            self.inputs["u"].upper = np.array([4.0])
            self.add_output_port("power", function=self.power, labels=["P"])

        def f(self, x, u, t=0.0, params=None):
            params = self.params if params is None else params
            xp = array_module(x)

            m = params["m"]

            dx = xp.stack([x[1], u[0] / m])

            return dx

        def power(self, x, u, t=0.0, params=None):
            xp = array_module(x)

            P = xp.stack([u[0] * x[1]])

            return P

    P_max = 0.3  # [W]
    cart = Cart()
    power = OutputField(cart, "power", "P")
    U = cart.input_box & power.as_input_set(upper=P_max)
    cost = QuadraticCost.from_system(
        cart, Q=np.diag([1.0, 0.1]), R=np.eye(1), x_bar=np.array([2.0, 0.0])
    )
    problem = PlanningProblem(cart, x0=np.zeros(2), cost=cost, horizon=3.0, U=U)

    planner = TrajectoryOptimizationPlanner(
        problem, n_steps=15, transcription="direct_collocation"
    )
    plan = planner.solve().trajectory

    # The box bounds the decision, the power is a margin row: both held at every knot
    assert isinstance(U, IntersectionInputSet)
    assert np.all(np.abs(plan.u) <= 4.0 + 1e-6)
    assert np.max(plan.u[0] * plan.x[1]) <= P_max + 1e-6
    assert np.max(plan.u[0] * plan.x[1]) == pytest.approx(P_max, abs=1e-3)
    assert power(np.array([0.0, 2.0]), np.array([3.0])) == pytest.approx(6.0)

    # The evaluator reads the same U: a law that overdrives the cart fails on it
    from minilink.blocks import Step

    evaluation = problem.evaluate(Step(final_value=[3.0], step_time=0.0), dt=0.01)
    assert bool(evaluation.failed[0])
    assert float(evaluation.feasibility_margin[0]) < 0.0


def test_least_margins_names_the_limit_a_run_broke_and_agrees_with_the_evaluation():
    """Per set, after the run; their least is the evaluation's single feasibility margin."""
    from minilink import DynamicSystem, PlanningProblem, QuadraticCost
    from minilink.blocks import Step
    from minilink.core.fields import OutputField
    from minilink.planning import least_margins

    class Cart(DynamicSystem):
        """``m v̇ = F``, its drive power ``P = F v`` an output port."""

        def __init__(self):
            super().__init__(state_dim=2, input_dim=1)
            self.params = {"m": 1.0}
            self.inputs["u"].lower = np.array([-4.0])
            self.inputs["u"].upper = np.array([4.0])
            self.add_output_port("power", function=self.power, labels=["P"])

        def f(self, x, u, t=0.0, params=None):
            params = self.params if params is None else params
            xp = array_module(x)

            m = params["m"]

            dx = xp.stack([x[1], u[0] / m])

            return dx

        def power(self, x, u, t=0.0, params=None):
            xp = array_module(x)

            P = xp.stack([u[0] * x[1]])

            return P

    cart = Cart()
    lane = BoxSet([-1.0, -10.0], [5.0, 10.0])
    box = cart.input_box
    power = OutputField(cart, "power", "P").as_input_set(upper=0.3)
    cost = QuadraticCost.from_system(cart, x_bar=np.array([2.0, 0.0]))
    problem = PlanningProblem(
        cart, x0=np.zeros(2), cost=cost, horizon=1.0, X=lane, U=box & power
    )

    evaluation = problem.evaluate(
        Step(final_value=[3.0], step_time=0.0), dt=0.01, trajectories=True
    )
    run = evaluation.trajectories[0]
    margins = least_margins({"lane": lane, "box": box, "power": power}, run)

    # The power broke, the box and the lane held: P = 3 v, v = 3 t, so P(1 s) = 9 W
    assert list(margins) == ["lane", "box", "power"]
    assert all(type(m) is float for m in margins.values())
    assert margins["lane"] > 0.0 and margins["box"] == pytest.approx(1.0)
    assert margins["power"] == pytest.approx(0.3 - 9.0, abs=1e-6)
    assert min(margins.values()) == evaluation.feasibility_margin[0]

    # A logged plant run reads the same; the plant's run of the loop is the one read
    plant_run = run.of("plant")
    logged = Trajectory(plant_run.t, plant_run.x, plant_run.u)
    assert least_margins({"power": power}, logged)["power"] == margins["power"]

    # On JAX, the same numbers from the run's own arrays
    jax = pytest.importorskip("jax")
    on_jax = Trajectory(*(jax.numpy.asarray(a) for a in (logged.t, logged.x, logged.u)))
    assert float(least_margins({"power": power}, on_jax)["power"]) == pytest.approx(
        margins["power"], rel=1e-12
    )


def test_an_output_field_reads_one_entry_of_a_port_and_moves_with_the_model():
    """By label or by index; the model's numbers are the field's; a wrong port or entry is refused."""
    from minilink.catalog import DrivetrainBicycle
    from minilink.core.fields import OutputField

    car = DrivetrainBicycle()
    x = np.zeros(car.n)
    x[3] = 10.0
    x[5] = 0.4
    u = np.array([0.0, 0.05])

    phi_r = OutputField(car, "grip", "phi_r")
    LTR_y = OutputField(car, "ltr", 1)

    assert phi_r(x, u) == pytest.approx(car.grip(x, u)[1])
    assert LTR_y(x, u) == pytest.approx(car.ltr(x, u)[1])
    assert phi_r.params is car.params
    assert phi_r.dim == car.n

    # The model's numbers move the field, and a tree passed is read in their place
    before = float(LTR_y(x, u))
    car.params["h_cg"] = 2.0 * car.params["h_cg"]
    assert float(LTR_y(x, u)) == pytest.approx(2.0 * before)
    halved = dict(car.params, h_cg=0.5 * car.params["h_cg"])
    assert float(LTR_y(x, u, params=halved)) == pytest.approx(before)

    with pytest.raises(ValueError, match="no output port 'gps'"):
        OutputField(car, "gps")
    with pytest.raises(ValueError, match="no entry 'phi_x'"):
        OutputField(car, "grip", "phi_x")
    with pytest.raises(ValueError, match="out of range"):
        OutputField(car, "grip", 2)

    # A port that reads the input is read with it: an input set, never a state set
    from minilink.catalog import DynamicBicycle

    bicycle = DynamicBicycle()
    phi_r = OutputField(bicycle, "grip", "phi_r")
    x_b = np.zeros(bicycle.n)
    x_b[3] = 10.0
    u_b = np.array([10.0 / bicycle.params["r_r"], 0.05])
    assert phi_r.as_input_set(upper=0.9).margin(u_b, x_b) == pytest.approx(
        0.9 - bicycle.grip(x_b, u_b)[1:]
    )
    with pytest.raises(ValueError, match="reads the input"):
        phi_r.as_set(upper=0.9).margin(x_b)


def test_a_field_has_four_conversions_and_a_gradient():
    from minilink.core.fields import Field

    class Energy(Field):
        def value(self, x, u=None, t=0.0, params=None):
            return 0.5 * x[0] ** 2 + (0.0 if u is None else u[0])

    V = Energy()
    x, u = np.array([2.0]), np.array([0.5])
    assert V.as_set(upper=1.0).contains(np.array([1.0]))
    assert not V.as_set(upper=1.0).contains(np.array([2.0]))
    assert V.as_input_set(upper=2.5).contains(u, x)
    assert V.as_cost(weight=3.0).g(x, u) == pytest.approx(7.5)
    assert V.as_terminal_cost(weight=3.0).h(x) == pytest.approx(6.0)
    assert V.as_terminal_cost().g(x, u) == 0.0
    np.testing.assert_allclose(V.gradient(x), [2.0], rtol=1e-8)


@pytest.mark.optional
@pytest.mark.jax
def test_a_field_gradient_is_jax_grad_on_jax_arrays():
    jnp = pytest.importorskip("jax.numpy")
    from minilink.core.fields import Field

    class Bowl(Field):
        def value(self, x, u=None, t=0.0, params=None):
            return x @ x

    np.testing.assert_allclose(Bowl().gradient(jnp.array([1.0, -2.0])), [2.0, -4.0])


def test_a_set_as_a_cost_is_its_margin_through_a_hinge():
    from minilink.core.shaping import quadratic_hinge

    box = BoxSet([-1.0], [1.0])
    cost = box.as_cost(weight=2.0)
    assert cost.g(np.array([0.5]), np.zeros(0)) == 0.0
    assert cost.g(np.array([1.5]), np.zeros(0)) == pytest.approx(2.0 * 0.5**2)
    identity = box.as_cost(shaping=lambda v: v)
    assert identity.g(np.array([0.25]), np.zeros(0)) == pytest.approx(0.75)
    assert box.as_cost(shaping=quadratic_hinge(0.5)).g(
        np.array([0.75]), np.zeros(0)
    ) == pytest.approx(0.25**2)


def test_a_field_set_in_an_intersection_survives_a_params_write():
    plant = Integrator()
    X = BoxSet([-5.0], [5.0]) & _ConstField(0.5).as_set(lower=0.0)
    problem = PlanningProblem(plant, X=X, horizon=1.0)

    problem.params = problem.params  # a frozen field set has no numbers to write
    assert problem.X.contains(np.zeros(1))


# --- the planner's compiled face ---


def face_swing_up():
    from minilink import Pendulum

    plant = Pendulum()
    goal = np.array([np.pi, 0.0])
    return PlanningProblem(
        plant,
        horizon=2.0,
        x0=np.zeros(2),
        Xf=SingletonSet(goal),
        cost=QuadraticCost.from_system(plant, x_bar=goal, R=0.1 * np.eye(1)),
        U=plant.input_box,
    )


@pytest.mark.parametrize(
    "backend", ["numpy", pytest.param("jax", marks=pytest.mark.jax)]
)
def test_the_compiled_face_reproduces_the_planners_solve(backend):
    planner = TrajectoryOptimizationPlanner(
        face_swing_up(),
        n_steps=11,
        transcription="direct_collocation",
        backend=backend,
        options={"maxiter": 60},
    )
    solved = planner.solve()
    pv = planner.compile()

    # pv.solution(pv.solve()) is planner.solve(), number for number
    z, status = pv.solve()
    face = pv.solution(z, status=status)
    np.testing.assert_array_equal(face.trajectory.x, solved.trajectory.x)
    np.testing.assert_array_equal(face.trajectory.u, solved.trajectory.u)
    assert face.record.J == solved.record.J
    assert pv.n_z == 3 * 12 + 1 and z[-1] == 0.0  # the 12 knots, then the origin
    assert set(pv.params) >= {"x0", "t0", "plant", "cost"}

    # The plan's command is its input at t; shifted, it is the same plan read later
    np.testing.assert_allclose(pv.command(z, None, 0.0), solved.trajectory.u[:, 0])
    shifted = pv.shift(z, 0.4)
    assert shifted[-1] == 0.4
    np.testing.assert_allclose(
        pv.command(shifted, None, 0.4), pv.command(z, None, 0.8), atol=1e-12
    )
    x, u = pv.prediction(z, 0.0)
    np.testing.assert_allclose(x, solved.trajectory.x[:, 0], atol=1e-12)

    # A solve at other values is checked on the program it was solved on: the
    # record of a planner built at that start, on the same z
    start = edited(pv.params, {"x0": np.array([0.05, 0.0])})
    moved, moved_status = pv.solve(start)
    record = pv.solution(moved, start, moved_status).record
    at_start = TrajectoryOptimizationPlanner(
        face_swing_up().replace(x0=start["x0"]),
        n_steps=11,
        transcription="direct_collocation",
        backend=backend,
        options={"maxiter": 60},
    ).compile()
    oracle = at_start.solution(moved, None, moved_status).record
    assert record.max_equality_violation == pytest.approx(
        oracle.max_equality_violation, rel=1e-9, abs=1e-12
    )

    # A guess packs back to z, and an unknown path is refused
    np.testing.assert_allclose(pv.pack(face)[:-1], z[:-1], atol=1e-12)
    with pytest.raises(ValueError, match="known entries"):
        pv.solve(edited(pv.params, {"plant": {"nu": 1.0}}))


@pytest.mark.jax
def test_the_native_face_solves_a_family_of_starts_in_one_vmap():
    import jax
    import jax.numpy as jnp

    from minilink import Pendulum

    plant = Pendulum()
    problem = PlanningProblem(
        plant,
        horizon=2.0,
        x0=np.array([0.5, 0.0]),
        cost=QuadraticCost.from_system(plant, R=0.1 * np.eye(1)),
        U=plant.input_box,
    )
    planner = TrajectoryOptimizationPlanner(
        problem,
        transcription=ShootingTranscription(n_steps=11),
        backend="jax",
        method="adam",
        n_iterations=200,
        learning_rate=0.05,
    )
    pv = planner.compile()

    starts = jnp.asarray([[0.5, 0.0], [0.2, 0.1], [-0.4, 0.0]])
    zs, status = jax.vmap(lambda x: pv.solve(edited(pv.params, {"x0": x})))(starts)
    assert zs.shape == (3, pv.n_z)
    for x, z in zip(starts, zs):
        alone, _ = pv.solve(edited(pv.params, {"x0": np.asarray(x)}))
        np.testing.assert_allclose(z, alone, rtol=1e-12)

    # One jitted solve, and the cost lower than at the initial guess
    solve = jax.jit(lambda x: pv.solve(edited(pv.params, {"x0": x}))[0])
    np.testing.assert_allclose(solve(starts[1]), zs[1], rtol=1e-12)
    J0 = float(pv.optimizer.compiled.objective(pv.initial()[:-1]))
    assert float(status["J"][0]) < J0


def test_every_planner_has_one_tree_shape():
    pytest.importorskip("jax")
    from minilink import (
        Pendulum,
        PlanningProblem,
        ReinforcementLearningPlanner,
        TrajectoryOptimizationPlanner,
    )
    from minilink.planning import MPPIPlanner

    plant = Pendulum()
    cost = QuadraticCost.from_system(plant, R=0.1 * np.eye(1))
    problem = PlanningProblem(
        plant, cost=cost, horizon=1.0, x0=np.array([0.5, 0.0]), U=plant.input_box
    )
    planners = [
        TrajectoryOptimizationPlanner(problem, n_steps=10, method="adam"),
        MPPIPlanner(problem, dt=0.1, n_rollouts=16),
        ReinforcementLearningPlanner(
            problem, dt=0.1, n_rollouts=2, n_steps_per_update=8, hidden=(4,)
        ),
    ]
    for planner in planners:
        tree = planner.params
        assert isinstance(tree["method"], dict) and "seed" in tree
    trajopt, mppi, rl = (planner.params for planner in planners)
    assert {"learning_rate", "b1", "b2", "eps"} <= set(trajopt["method"])
    assert trajopt["seed"] is None and trajopt["cost"] is not None
    assert {"temperature", "noise", "alpha"} <= set(mppi["method"])
    assert "cost" in mppi and "discount_rate" in mppi
    assert "gamma" in rl["method"] and rl["seed"] == 0


def test_an_unseeded_search_is_reproducible():
    """RRT's seed defaults to 0, as every other planner's: two runs grow one tree."""
    problem, _ = make_holonomic_obstacle_problem()
    extender = KinodynamicExtender(controls=COMPASS, horizon=0.6, n_steps=6)
    trees = []
    for _ in range(2):
        planner = RRTPlanner(problem, extender=extender, max_iterations=200)
        planner.solve()
        trees.append(np.array([node.x for node in planner.tree.nodes]))

    np.testing.assert_array_equal(trees[0], trees[1])


def test_an_open_loop_plan_is_scored_on_its_own_step():
    # The trajectory-optimization and RRT plans carry the step of their own knots
    trajopt_problem = _trajopt_problem()
    plan = TrajectoryOptimizationPlanner(trajopt_problem, n_steps=4).solve()
    assert plan.dt == pytest.approx(plan.trajectory.t[1] - plan.trajectory.t[0])
    assert np.isfinite(trajopt_problem.evaluate(plan, backend="numpy").objective)

    problem, _ = make_holonomic_obstacle_problem()
    problem = problem.replace(cost=QuadraticCost.from_system(problem.sys))
    planner = RRTPlanner(
        problem,
        extender=KinodynamicExtender(controls=COMPASS),
        seed=0,
        max_iterations=300,
    )
    path = planner.solve()
    assert path.dt == pytest.approx(np.median(np.diff(path.trajectory.t)))
    assert np.isfinite(problem.evaluate(path, backend="numpy").objective)


@pytest.mark.jax
def test_a_native_planner_takes_its_cap_as_a_keyword_and_refuses_options():
    from minilink import Pendulum

    plant = Pendulum()
    problem = PlanningProblem(
        plant,
        horizon=1.0,
        x0=np.array([0.3, 0.0]),
        cost=QuadraticCost.from_system(plant, R=0.1 * np.eye(1)),
        U=plant.input_box,
    )
    planner = TrajectoryOptimizationPlanner(
        problem,
        transcription=ShootingTranscription(n_steps=5),
        backend="jax",
        method="gd",
        max_iterations=3,
        learning_rate=0.01,
    )
    assert planner.solve().record.n_iterations == 3
    assert planner.params["method"] == {"learning_rate": 0.01}  # the cap is structure
    with pytest.raises(ValueError, match="max_iterations="):
        TrajectoryOptimizationPlanner(
            problem, n_steps=5, method="adam", options={"maxiter": 3}
        )


def test_an_rrt_path_of_the_root_alone_has_no_cost():
    """A search that adds no edge leaves the root alone: its ``J`` is ``NaN``."""
    from minilink import QuadraticCost
    from minilink.planning.search.rrt import path_cost_of

    problem, _ = make_holonomic_obstacle_problem()
    problem = problem.replace(cost=QuadraticCost(np.eye(2), np.eye(2)))
    root = Trajectory(t=np.zeros(1), x=np.zeros((2, 1)), u=np.zeros((0, 1)))

    assert np.isnan(path_cost_of(problem, root))


def test_rrt_records_its_path_length_and_its_cost_on_the_problem():
    """The tree grows on edge length (``path_length``); ``J`` is the path's cost on the problem."""
    from minilink import BallSet, KinodynamicExtender, Pendulum, PlanningProblem
    from minilink import QuadraticCost, RRTPlanner

    plant = Pendulum()
    plant.state.lower = np.array([-2.0 * np.pi, -8.0])
    plant.state.upper = np.array([2.0 * np.pi, 8.0])
    x_up = np.array([np.pi, 0.0])
    cost = QuadraticCost.from_system(plant, x_bar=x_up, Q=np.eye(2), R=0.1 * np.eye(1))
    problem = PlanningProblem(
        plant,
        x0=np.zeros(2),
        cost=cost,
        X=plant.state.box,
        U=plant.input_box,
        Xf=BallSet(x_up, 0.3),
        horizon=5.0,
    )
    torques = [np.array([tau]) for tau in (-5.0, -2.0, 0.0, 2.0, 5.0)]
    extender = KinodynamicExtender(controls=torques, horizon=0.3, n_steps=6)
    planner = RRTPlanner(problem, extender=extender, seed=0, max_iterations=3000)
    solution = planner.solve()

    record = solution.record
    assert record.path_length == planner.solution_node.cost_to_come
    expected = solution.trajectory.with_cost(cost).signals["J"][0, -1]
    assert record.J == pytest.approx(float(expected), rel=1e-12)
    assert record.J != pytest.approx(record.path_length)


def test_the_dubins_shortest_path_drives_straight_or_turns_half_a_circle():
    """Straight ahead the path is the distance; a U-turn of radius r is the half circle πr."""
    from minilink.planning.search.dubins import shortest_path

    word, segments, length = shortest_path((0.0, 0.0, 0.0), (5.0, 0.0, 0.0), 1.0)
    assert length == pytest.approx(5.0)
    assert sum(arc for sign, arc in segments if sign == 0.0) == pytest.approx(5.0)

    radius = 2.0
    word, segments, length = shortest_path(
        (0.0, 0.0, 0.0), (0.0, 2.0 * radius, np.pi), radius
    )
    assert length == pytest.approx(np.pi * radius)
    assert word[0] == "L"
    assert sum(arc for _, arc in segments) == pytest.approx(length)


@pytest.mark.parametrize(
    "backend", ["numpy", pytest.param("jax", marks=pytest.mark.jax)]
)
@pytest.mark.parametrize("name", ["g", "h"])
def test_a_cost_that_is_not_a_scalar_is_refused_naming_its_shape(name, backend):
    """A cost of shape ``(1,)`` is refused at the planner, on both backends."""
    from minilink import (
        CostFunction,
        DynamicProgrammingPlanner,
        Pendulum,
        PlanningProblem,
        TrajectoryOptimizationPlanner,
    )
    from minilink.core.backends import array_module

    class OneEntryCost(CostFunction):
        def g(self, x, u, t=0.0, params=None):
            xp = array_module(x, u)
            value = x @ x + u @ u
            return xp.reshape(value, (1,)) if name == "g" else value

        def h(self, x, t=0.0, params=None):
            xp = array_module(x)
            value = x @ x
            return xp.reshape(value, (1,)) if name == "h" else value

    plant = Pendulum()
    problem = PlanningProblem(
        plant, cost=OneEntryCost(), X=plant.state.box, U=plant.input_box, horizon=1.0
    )
    message = rf"the cost's {name} returns an array of shape \(1,\)"
    with pytest.raises(ValueError, match=message):
        TrajectoryOptimizationPlanner(problem, n_steps=5, backend=backend)
    with pytest.raises(ValueError, match=message):
        DynamicProgrammingPlanner(
            problem, x_grid=(5, 5), u_grid=(3,), dt=0.1, backend=backend
        )


@pytest.mark.parametrize("goal, max_iterations", [(0.0, 5), (np.pi, 0)])
@pytest.mark.parametrize("planner_name", ["RRTPlanner", "RRTStarPlanner"])
def test_a_tree_search_ending_at_its_root_is_scored(planner_name, goal, max_iterations):
    """A path of the start alone holds the plant's nominal input, so the judge runs it."""
    import minilink
    from minilink import Pendulum, PlanningProblem, QuadraticCost
    from minilink.core.sets import BallSet

    plant = Pendulum()
    problem = PlanningProblem(
        plant,
        x0=np.zeros(2),
        Xf=BallSet([goal, 0.0], 0.3),
        cost=QuadraticCost.from_system(plant),
        X=plant.state.box,
        U=plant.input_box,
        horizon=1.0,
    )
    planner = getattr(minilink, planner_name)(
        problem, seed=0, max_iterations=max_iterations
    )
    solution = planner.solve()

    assert solution.trajectory.u.shape[0] == plant.m
    assert problem.evaluate(solution).mean == pytest.approx(0.0, abs=1e-12)
