"""Problems, sampling planners, spatial constraints, options."""

import os
import unittest
from dataclasses import dataclass
from unittest import mock

import numpy as np
import pytest

from minilink import Impedance, Optimizer, Pendulum, Uniform
from minilink.core.backends import array_module, configure_jax
from minilink.core.costs import QuadraticCost
from minilink.core.fields import Field
from minilink.core.geometry import Sphere
from minilink.core.geometry.paths import PolylinePath, from_waypoints
from minilink.core.kinematics import apply, translation
from minilink.core.sets import BallSet, BoxSet, CallableSet, InputSet, SingletonSet
from minilink.core.shaping import (
    inverse_barrier,
    occupancy,
    quadratic_excess,
    quadratic_hinge,
)
from minilink.core.system import DynamicSystem
from minilink.core.trajectory import Trajectory
from minilink.dynamics.abstraction.mechanical import MechanicalSystem
from minilink.dynamics.catalog.equations.integrators import DoubleIntegrator
from minilink.dynamics.catalog.vehicles.steering import (
    HolonomicMobileRobot,
    KinematicBicycle,
)
from minilink.optimization.evaluators.compiler import compile_program_evaluator
from minilink.planning.initial_guess import (
    default_initial_trajectory,
    mechanical_cubic_initial_trajectory,
)
from minilink.planning.problems import PlanningProblem, require_finite_horizon
from minilink.planning.search.edge import Edge
from minilink.planning.search.extenders import KinodynamicExtender, SteeringExtender
from minilink.planning.search.rrt import RRTPlanner
from minilink.planning.search.rrt_star import RRTStarPlanner
from minilink.planning.search.steering import DubinsSteering, StraightLineSteering
from minilink.planning.spatial.collision import (
    CollisionBody,
    car_outline,
    disc,
    mount,
    point_probe,
)
from minilink.planning.spatial.scene import Scene
from minilink.planning.spatial.track import ReferenceTrack
from minilink.planning.spatial.workspace_fields import GaussianField
from minilink.planning.step_model import step_model_of
from minilink.planning.trajectory_optimization.direct_collocation import (
    DirectCollocationTranscription,
)
from minilink.planning.trajectory_optimization.live_plot import (
    LiveTrajectoryPlotCallback,
)
from minilink.planning.trajectory_optimization.planner import (
    TrajectoryOptimizationIteration,
    TrajectoryOptimizationPlanner,
)
from minilink.planning.trajectory_optimization.shooting import (
    ShootingTranscription,
)
from tests.helpers import (
    X_GOAL,
    make_holonomic_obstacle_problem,
)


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


COMPASS = [
    np.array([np.cos(a), np.sin(a)])
    for a in np.linspace(0.0, 2.0 * np.pi, 8, endpoint=False)
]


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


def make_dubins_problem():
    sys = KinematicBicycle()
    sys.state.lower = np.array([-6.0, -6.0, -np.pi])
    sys.state.upper = np.array([6.0, 6.0, np.pi])
    sys.inputs["u"].lower = np.array([0.0, -0.5])
    sys.inputs["u"].upper = np.array([1.5, 0.5])
    return sys


def test_a_dubins_path_ends_at_the_pose_and_is_the_shortest():
    """Any two poses: the path ends at the second; it is never under the distance."""
    dubins = DubinsSteering(wheelbase=1.0, max_steering=0.5, speed=1.0)
    rng = np.random.default_rng(0)
    for scale in (1.0, 3.0, 10.0):
        for _ in range(20):
            x0, x1 = rng.uniform(-1, 1, (2, 3)) * [scale, scale, np.pi]
            states, inputs, times, cost = dubins.connect(
                x0, x1, max_distance=1000.0, resolution=0.05
            )
            np.testing.assert_allclose(states[-1, :2], x1[:2], atol=1e-9)
            assert np.cos(states[-1, 2] - x1[2]) == pytest.approx(1.0)
            assert times.shape[0] == states.shape[0] == inputs.shape[0] + 1
            assert np.linalg.norm(x1[:2] - x0[:2]) <= cost
            assert cost == pytest.approx(dubins.distance(x0, x1))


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


def test_bound_car_clearance_depends_on_heading():
    from minilink.core.geometry import Box

    scene = Scene(
        obstacles=(Box([-3.0, -3.0], [-0.4, 3.0]), Box([0.4, -3.0], [3.0, 3.0]))
    )
    field = scene.clearance_field(_kinematic_car_body())
    assert field.value(np.array([0.0, 0.0, np.pi / 2])) > 0.0
    assert field.value(np.array([0.0, 0.0, 0.0])) < 0.0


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


def test_empty_workspace_fields_return_zero_density_and_cost_field():
    scene = Scene()
    assert scene.cost_density(np.zeros(2)) == pytest.approx(0.0)
    assert scene.cost_field(_holonomic_disc(0.3)).value(
        np.array([1.0, 2.0])
    ) == pytest.approx(0.0)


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


def test_scene_plot_smoke():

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


_HOLONOMIC = HolonomicMobileRobot()


def _disc(radius=0.3):
    return mount(disc(radius), on=_HOLONOMIC)


def _point():
    return mount(point_probe(), on=_HOLONOMIC)


def test_from_waypoints_default_is_polyline():
    path = from_waypoints([[0, 0], [1, 0], [1, 1]])
    assert isinstance(path, PolylinePath)
    assert path.distance(np.array([0.5, 0.5])) == pytest.approx(0.5)


def test_corridor_field_subtracts_robot_radius():
    track = ReferenceTrack(from_waypoints([[0, 0], [10, 0]]), half_width=1.0)
    field = track.corridor_field(_disc(0.3))
    assert field.value(np.array([5.0, 1.0])) == pytest.approx(-0.3)


def test_path_distance_as_soft_cost():
    track = ReferenceTrack(from_waypoints([[0, 0], [10, 0]]), half_width=1.0)
    cost = track.distance_field(_point()).as_cost(
        weight=2.0, shaping=quadratic_excess(threshold=0.0)
    )
    on_path = np.array([5.0, 0.0])
    off_path = np.array([5.0, 2.0])
    assert cost.g(on_path, np.zeros(1)) == pytest.approx(0.0)
    assert cost.g(off_path, np.zeros(1)) == pytest.approx(2.0 * 2.0**2)


class TestTextbookOptions(unittest.TestCase):
    """live_plot builds the trajopt callback."""

    def test_trajopt_live_plot_composes_with_a_user_callback(self):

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


def test_a_track_draws_and_overlays_its_corridor_at_half_width_from_the_centerline():
    from minilink.planning import TrackCorridorOverlay, plot_track

    track = ReferenceTrack(from_waypoints([[0, 0], [10, 0]]), half_width=1.5)

    # The overlay: both edges and the centerline, in the world frame, at y = ±w and 0
    geometry = TrackCorridorOverlay(track, n_samples=5).get_kinematic_geometry()
    edges = [line.pts[:, 1] for line in geometry["world"]]
    np.testing.assert_allclose(edges, [[1.5] * 5, [-1.5] * 5, [0.0] * 5])

    # The plot: the same three polylines on one axes
    import matplotlib.pyplot as plt

    drawn = plot_track(track, show=False)
    fig, ax = drawn.figure, drawn.axes
    assert len(ax.get_lines()) >= 3
    plt.close(fig)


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


class JaxSingleIntegrator(DynamicSystem):
    def __init__(self):
        super().__init__(state_dim=1, input_dim=1, output_dim=1, y_dependencies=())
        self.state.lower = np.array([-10.0])
        self.state.upper = np.array([10.0])
        self.inputs["u"].lower = np.array([-10.0])
        self.inputs["u"].upper = np.array([10.0])

    def f(self, x, u, t=0, params=None):
        return array_module(u).array([u[0]])

    def h(self, x, u, t=0, params=None):
        return x


@pytest.mark.jax
class TestJaxDirectCollocation(unittest.TestCase):
    def setUp(self):
        configure_jax(enable_x64=True)

    def make_single_integrator_problem(self, cost_cls=QuadraticCost):
        sys = JaxSingleIntegrator()
        cost = cost_cls.from_system(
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

    def test_jax_direct_collocation_accepts_traceable_terminal_set(self):
        base = self.make_single_integrator_problem()
        problem = PlanningProblem(
            sys=base.sys,
            horizon=1.0,
            x0=np.array([0.0]),
            Xf=BallSet(center=np.array([1.0]), radius=0.1),
            cost=base.cost,
            U=base.sys.input_box,
        )
        tr = DirectCollocationTranscription(n_steps=5)
        guess = default_initial_trajectory(problem, tr.initial_guess_time_grid(problem))
        program = tr.transcribe(problem, backend="jax")
        z0 = tr.pack_initial_guess(problem, guess)
        program_evaluator = compile_program_evaluator(
            program, backend=program.backend, sample_z=z0
        )
        self.assertEqual(program_evaluator.n_g, 1)
        self.assertTrue(program_evaluator.has_jacobian_g)


class PowerLimit(InputSet):
    """The power ``P = k u ẋ`` bounded, ``P ≤ P_max``: a set of the input and the state."""

    def margin(self, u, x=None, t=0.0, params=None):
        xp = array_module(u, x)

        k = 2.0
        P_max = 5.0

        # P_max − k u v ≥ 0
        margin = xp.reshape(P_max - k * u[0] * x[1], (1,))

        return margin


def power_limited_cart():
    """A cart ``ẍ = u`` from rest toward ``x̄ = 2``, its power bounded, no state set."""
    plant = DoubleIntegrator()
    cost = QuadraticCost.from_system(
        plant, x_bar=np.array([2.0, 0.0]), Q=np.eye(2), R=0.1 * np.eye(1)
    )
    problem = PlanningProblem(
        plant, x0=np.zeros(2), cost=cost, U=PowerLimit(), horizon=2.0
    )

    return problem


def test_numpy_single_shooting_solves_a_problem_without_a_state_set():
    """The whole state space constrains nothing: no row of infinite margins, so SLSQP moves off u = 0."""
    problem = power_limited_cart()

    solution = TrajectoryOptimizationPlanner(
        problem, n_steps=10, transcription="single_shooting", backend="numpy"
    ).solve()

    record = solution.record
    assert record.optimizer_success
    assert record.success
    assert record.J < 6.0  # the plan at u = 0 costs 8.0
    assert np.max(np.abs(solution.trajectory.u)) > 1.0


def test_the_goal_point_is_the_costs_target_else_the_start():
    sys, x0 = Pendulum(), np.array([0.1, 0.1])
    cost = QuadraticCost.from_system(sys, x_bar=np.array([0.3, 0.0]))
    with_cost = PlanningProblem(sys, x0=x0, cost=cost)
    np.testing.assert_allclose(with_cost.goal_point(), [0.3, 0.0])
    np.testing.assert_allclose(PlanningProblem(sys, x0=x0).goal_point(), x0)


def test_a_continuous_problem_needs_a_period_for_its_step_model():
    sys = Pendulum()
    cost = QuadraticCost.from_system(sys)
    problem = PlanningProblem(sys, x0=np.zeros(2), cost=cost)
    assert step_model_of(problem, 0.05).period == 0.05
    assert step_model_of(problem.discretize(0.05)).period == 0.05
    with pytest.raises(ValueError, match="period"):
        step_model_of(problem)


def test_a_dubins_segment_lasts_its_length_over_its_speed():
    steering = DubinsSteering(wheelbase=1.0, max_steering=0.5, speed=4.0)
    _, _, times, cost = steering.connect(
        np.zeros(3), np.array([8.0, 0.0, 0.0]), max_distance=50.0, resolution=0.5
    )
    assert cost == pytest.approx(8.0) and times[-1] == pytest.approx(2.0)


def test_the_excess_is_paid_above_its_threshold():
    penalty = quadratic_excess(0.5)
    np.testing.assert_allclose(penalty(np.array([-1.0, 0.5, 2.0])), [0.0, 0.0, 2.25])


class TestPlanningProblemShortcuts:
    """PlanningProblem.evaluate and .compare score as the compiled loop J does."""

    def test_compare_scores_each_entry_as_evaluate_does(self):
        plant = Pendulum()
        cost = QuadraticCost.from_system(plant, R=0.1 * np.eye(1))
        problem = PlanningProblem(
            plant,
            x0=[1.0, 0.0],
            horizon=2.0,
            cost=cost,
            distributions={"plant": {"m": Uniform(0.9, 1.1)}},
        )
        entries = {
            "Soft": Impedance(Kp=2.0, Kd=1.0),
            "Stiff": Impedance(Kp=10.0, Kd=3.0),
        }

        comparison = problem.compare(dt=0.05, n_trials=4, backend="numpy", **entries)

        assert list(comparison.evaluations) == ["Soft", "Stiff"]
        assert comparison.problem is problem
        for name, ctrl in entries.items():
            alone = problem.evaluate(ctrl, dt=0.05, n_trials=4, backend="numpy")
            assert np.allclose(comparison.evaluations[name].J, alone.J)

    def test_the_tuning_program_of_J_solves(self):
        plant = Pendulum()
        cost = QuadraticCost.from_system(plant, R=0.1 * np.eye(1))
        problem = PlanningProblem(plant, x0=[1.0, 0.0], horizon=2.0, cost=cost)
        J = problem.compile(Impedance(Kp=1.0, Kd=1.0), dt=0.05, backend="numpy")
        wrt = ["controller.Kp", "controller.Kd"]
        bounds = {"controller.Kp": (0.0, 30.0), "controller.Kd": (0.0, 15.0)}

        program = J.program(wrt, bounds=bounds)
        best = Optimizer(program, method="slsqp").solve()

        assert best.success and best.J < program.J(program.z0)
        assert np.isclose(program.J(best.z), J(program.unpack(best.z)))


def test_a_solve_times_itself_on_its_record():
    import numpy as np

    from minilink import (
        DynamicProgrammingPlanner,
        LQRPlanner,
        Pendulum,
        PlanningProblem,
        QuadraticCost,
    )
    from minilink.dynamics.catalog.equations import DoubleIntegrator
    from minilink.planning.search.extenders import KinodynamicExtender
    from minilink.planning.search.rrt import RRTPlanner
    from tests.helpers import make_holonomic_obstacle_problem

    plant = DoubleIntegrator()
    plant.state.lower, plant.state.upper = np.array([-2.0, -2.0]), np.array([2.0, 2.0])
    plant.inputs["u"].lower, plant.inputs["u"].upper = np.array([-1.0]), np.array([1.0])
    grid_problem = PlanningProblem(
        plant,
        x0=[1.0, 0.0],
        cost=QuadraticCost.from_system(plant),
        X=plant.state.box,
        U=plant.input_box,
    )
    grid = dict(x_grid=(5, 5), u_grid=(3,), dt=0.2)
    pendulum = Pendulum()
    regulator = PlanningProblem(
        pendulum, x0=[0.1, 0.0], cost=QuadraticCost.from_system(pendulum)
    )
    search_problem, _ = make_holonomic_obstacle_problem()
    extender = KinodynamicExtender(controls=[[1.0, 0.0]], horizon=0.5, n_steps=2)

    solutions = (
        DynamicProgrammingPlanner(grid_problem, gamma=0.9, **grid).solve(),
        DynamicProgrammingPlanner(grid_problem, gamma=0.9, **grid).solve_steps(3),
        LQRPlanner(regulator).solve(),
        RRTPlanner(search_problem, extender=extender, max_iterations=5).solve(),
    )
    for solution in solutions:
        solve_time_s = solution.record.solve_time_s
        assert isinstance(solve_time_s, float) and solve_time_s >= 0.0
        assert "solved in" in str(solution.record)
