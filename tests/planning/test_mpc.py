"""Model predictive control."""

import unittest

import matplotlib
import numpy as np
import pytest

from minilink import (
    LTISystem,
    PlanningProblem,
    QuadraticCost,
    TrajectoryOptimizationPlanner,
)
from minilink.control import ModelPredictiveController
from minilink.core.backends import configure_jax, require_jax_numpy
from minilink.core.system import DynamicSystem
from minilink.planning.initial_guess import default_initial_trajectory
from minilink.planning.trajectory_optimization.direct_collocation import (
    DirectCollocationTranscription,
)
from minilink.planning.trajectory_optimization.mpc import (
    mpc_animation_overlays,
    mpc_plans_from_rollout,
)
from tests.helpers import edited

matplotlib.use("Agg")


DT = 0.2  # the MPC's period in the loop tests


class JaxSingleIntegrator(DynamicSystem):
    def __init__(self):
        super().__init__(state_dim=1, input_dim=1, output_dim=1, y_dependencies=())
        self.state.lower = np.array([-10.0])
        self.state.upper = np.array([10.0])
        self.inputs["u"].lower = np.array([-10.0])
        self.inputs["u"].upper = np.array([10.0])

    def f(self, x, u, t=0, params=None):
        jnp = require_jax_numpy()
        return jnp.array([u[0]])

    def h(self, x, u, t=0, params=None):
        return x


@pytest.mark.jax
class TestTwoReplanningRoutes(unittest.TestCase):
    """Offline, ``planner.solve(params=)`` with the new start in the tree; in real time, the compiled face."""

    def setUp(self):
        configure_jax(enable_x64=True)

    def make_problem(self, x0=0.0):
        sys = JaxSingleIntegrator()
        cost = QuadraticCost.from_system(
            sys, Q=np.zeros((1, 1)), R=np.eye(1), S=np.zeros((1, 1))
        )
        return PlanningProblem(
            sys=sys,
            horizon=1.0,
            x0=np.array([x0]),
            cost=cost,
            U=sys.input_box,
        )

    def make_planner(self, problem):
        transcription = DirectCollocationTranscription(n_steps=5)
        return TrajectoryOptimizationPlanner(
            problem,
            transcription=transcription,
            backend="jax",
            options={"maxiter": 50, "ftol": 0.0001},
        )

    def test_a_set_and_the_start_time_bind_like_a_rebuild(self):
        from minilink.core.sets import BallSet

        def problem_of(radius, t0=0.0):
            sys = JaxSingleIntegrator()
            cost = QuadraticCost.from_system(
                sys, Q=np.eye(1), R=0.1 * np.eye(1), x_bar=np.array([2.0])
            )
            return PlanningProblem(
                sys=sys,
                horizon=1.0,
                t0=t0,
                x0=np.array([0.0]),
                cost=cost,
                X=BallSet(np.zeros(1), radius),
                U=sys.input_box,
            )

        pv = self.make_planner(problem_of(1.0)).compile()
        self.assertIn("X", pv.params)  # a set read as margins is a leaf
        tree = edited(pv.params, {"X": {"radius": 0.5}, "t0": 3.0})
        z, status = pv.solve(tree)
        plan = pv.solution(z, params=tree, status=status)
        rebuilt = self.make_planner(problem_of(0.5, t0=3.0)).solve()
        np.testing.assert_allclose(plan.trajectory.x, rebuilt.trajectory.x, atol=1e-6)
        np.testing.assert_allclose(plan.trajectory.t, 3.0 + np.linspace(0.0, 1.0, 6))
        self.assertLessEqual(plan.trajectory.x.max(), 0.5 + 1e-6)

        # A moved ball takes its own bounds: none of the compile-time box stays
        def moved(center):
            problem = problem_of(1.0)
            problem.X = BallSet(np.array([center]), 1.0)
            return problem

        start = np.array([1.5])
        tree = edited(pv.params, {"X": {"center": [1.0]}, "x0": start})
        z, status = pv.solve(tree)
        plan = pv.solution(z, params=tree, status=status)
        rebuilt = self.make_planner(moved(1.0)).solve(
            params=edited(self.make_planner(moved(1.0)).params, {"x0": start})
        )
        self.assertTrue(plan.success)
        np.testing.assert_allclose(plan.trajectory.x, rebuilt.trajectory.x, atol=1e-6)

    def test_a_guess_seeds_the_face(self):
        problem = self.make_problem(0.0)
        pv = self.make_planner(problem).compile()
        guess = default_initial_trajectory(
            problem, pv.planner.transcription.initial_guess_time_grid(problem)
        )
        tree = edited(pv.params, {"x0": np.array([0.05])})
        z, status = pv.solve(tree, pv.pack(guess, tree))
        plan = pv.solution(z, params=tree, status=status)
        np.testing.assert_allclose(plan.trajectory.x[:, 0], [0.05], atol=1e-05)
        self.assertIsNotNone(plan.record.optimization_result.z)


class SingleIntegrator(DynamicSystem):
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


def integrator_planner(x0=0.5, goal=2.0, backend="jax"):
    """The single integrator brought to ``goal`` over 1 s on 6 collocation knots (5 periods of 0.2 s)."""
    if backend == "jax":
        configure_jax(enable_x64=True)
    sys = JaxSingleIntegrator() if backend == "jax" else SingleIntegrator()
    cost = QuadraticCost.from_system(
        sys, Q=np.eye(1), R=0.1 * np.eye(1), x_bar=np.array([goal])
    )
    problem = PlanningProblem(
        sys=sys, horizon=1.0, x0=np.array([x0]), cost=cost, U=sys.input_box
    )
    return TrajectoryOptimizationPlanner(
        problem,
        n_steps=5,
        transcription="direct_collocation",
        backend=backend,
        options={"maxiter": 100, "ftol": 1e-10},
    )


@pytest.mark.jax
class TestTheDelayedMPC(unittest.TestCase):
    def setUp(self):
        self.planner = integrator_planner()
        self.mpc = ModelPredictiveController(self.planner, delay=True)
        self.pv = self.mpc.pv

    def test_the_face_predicts_the_start_for_a_users_compensation(self):
        pv = self.pv
        x, u = np.array([0.5]), np.array([1.5])

        # x̂(t + Δ) = x + Δ u under a held input: the integrator is exact
        x_hat = pv.predict_start(x, u, 0.0, DT)
        np.testing.assert_allclose(x_hat, x + DT * u, atol=1e-12)

    def test_the_plans_of_a_run_are_read_back_on_their_knots(self):
        mpc = self.mpc
        plant = self.planner.problem.sys
        loop = (mpc % DT) @ plant
        run = loop.compute_trajectory(tf=1.0, dt=DT / 4)
        plans = mpc_plans_from_rollout(run, mpc, loop=loop)
        # One plan per solve, labelled by its origin
        assert [round(t, 9) for t, _ in plans] == [0.0, 0.2, 0.4, 0.6, 0.8]
        t_k, plan = plans[1]
        np.testing.assert_allclose(plan.t, plan.t[0] + mpc.pv.offsets)
        with pytest.raises(ValueError, match="loop="):
            mpc_plans_from_rollout(run, mpc)


def tree_at(pv, x0, t0):
    """The planner's tree with the measured start and the plan's origin, as a tick binds them."""
    return {**pv.params, "x0": x0, "t0": t0}


@pytest.mark.jax
class TestThePureMPCAndTheFollower(unittest.TestCase):
    def test_the_cold_form_solves_from_the_default_guess_at_each_tick(self):
        planner = integrator_planner()
        mpc = ModelPredictiveController(planner, warm_start=False)
        assert list(mpc.subsystems) == ["solve", "command", "memory"]
        pv = mpc.pv
        solve = mpc.subsystems["solve"]
        y = np.array([0.8])
        z_prev, _ = pv.solve(edited(pv.params, {"x0": np.array([0.5]), "t0": 0.2}))
        P, z0 = solve.solve_inputs(np.zeros(0), np.concatenate([y, z_prev]), 0.4)
        np.testing.assert_array_equal(z0, pv.initial(tree_at(pv, y, 0.4)))
        with pytest.raises(TypeError, match="clock"):
            planner.problem.compile(mpc, dt=DT)

    def test_a_planner_with_a_start_law_is_refused(self):
        from minilink import Uniform

        planner = integrator_planner()
        problem = planner.problem.replace(x0=Uniform([0.0], [1.0]))
        planner = TrajectoryOptimizationPlanner(
            problem, n_steps=5, transcription="direct_collocation", backend="jax"
        )
        with pytest.raises(ValueError, match="point start"):
            ModelPredictiveController(planner)


class TestTheMPCOnANumPyPlanner(unittest.TestCase):
    def test_the_numpy_program_is_rebuilt_each_tick(self):
        planner = integrator_planner(backend="numpy")
        mpc = ModelPredictiveController(planner, delay=True)
        plant = planner.problem.sys
        loop = (mpc % DT) @ plant
        loop.subsystems["plant"].x0 = np.array([0.5])
        run = loop.compute_rollout(5, dt=DT / 4)
        p0, p1 = loop.state_index["plant"]
        assert abs(run.x[p0:p1, -1][0] - 2.0) < 0.6


@pytest.mark.jax
class TestTheMPCsSeamFixes(unittest.TestCase):
    def test_an_unwired_bound_port_reads_the_trees_value(self):
        planner = integrator_planner()
        mpc = ModelPredictiveController(planner, inputs={"x0": "y", "cost.x_bar": "r"})
        np.testing.assert_array_equal(mpc.inputs["r"].nominal_value, [2.0])
        with pytest.raises(ValueError, match="'cost' names a part"):
            ModelPredictiveController(planner, inputs={"x0": "y", "cost": "c"})

    def test_a_faces_z_seeds_the_offline_solve(self):
        planner = integrator_planner()
        pv = planner.compile()
        z, _ = pv.solve()
        warm = planner.solve(guess=z)
        np.testing.assert_allclose(
            warm.trajectory.x, pv.solution(z).trajectory.x, atol=1e-6
        )


@pytest.mark.jax
def test_the_overlays_rebuild_the_plants_trail_of_a_trajectory_without_roles():
    from minilink.core.trajectory import Trajectory

    planner = integrator_planner()
    mpc = ModelPredictiveController(planner, delay=False)
    loop = (mpc % 0.2) @ planner.problem.sys
    loop.subsystems["plant"].x0 = np.array([0.5])
    rollout = loop.compute_rollout(5)

    # The states alone, as a logged trajectory: the loop names the plant's slice
    bare = Trajectory(t=rollout.t, x=rollout.x, u=rollout.u)
    assert len(mpc_animation_overlays(bare, mpc, loop=loop)) == len(
        mpc_animation_overlays(rollout, mpc, loop=loop)
    )


@pytest.mark.jax
def test_the_traced_default_guess_follows_the_traced_start():
    # The review's D-4: a traced loop's first tick starts from the host's guess
    jax = pytest.importorskip("jax")
    configure_jax(enable_x64=True)
    pv = integrator_planner().compile()
    P = tree_at(pv, np.array([1.3]), 0.4)
    host = pv.initial(P)
    traced = jax.jit(lambda x, t: pv.initial(edited(pv.params, {"x0": x, "t0": t})))(
        np.array([1.3]), 0.4
    )
    np.testing.assert_allclose(np.asarray(traced), host, rtol=0, atol=1e-12)
    assert host[0] == 1.3 and host[-1] == 0.4


def test_shift_rereads_the_plan_once_at_the_new_time():
    plant = LTISystem([[0.0]], [[1.0]])
    problem = PlanningProblem(
        plant, x0=[0.0], cost=QuadraticCost.from_system(plant), horizon=1.0
    )
    pv = TrajectoryOptimizationPlanner(problem, n_steps=5, backend="numpy").compile()
    # x and u knots 0 … 5 from t = 1, moved one knot: 1 … 5, the last held
    z = np.concatenate([np.arange(6.0), 10.0 + np.arange(6.0), [1.0]])
    moved = pv.shift(z, 1.2)
    np.testing.assert_allclose(moved, [1, 2, 3, 4, 5, 5, 11, 12, 13, 14, 15, 15, 1.2])


def test_a_failed_solve_keeps_the_last_plan(monkeypatch):
    plant = LTISystem([[0.0]], [[1.0]])
    problem = PlanningProblem(
        plant, x0=[0.0], cost=QuadraticCost.from_system(plant), horizon=1.0
    )
    planner = TrajectoryOptimizationPlanner(problem, n_steps=5, backend="numpy")
    solver = ModelPredictiveController(planner).subsystems["solve"]
    failed = {"success": False, "n_iterations": 1, "J": np.nan}
    monkeypatch.setattr(
        type(solver.pv), "solve", lambda pv, P, z0: (np.full(pv.n_z, np.nan), failed)
    )
    z_prev = 0.1 * np.arange(solver.pv.n_z)
    z = solver.compute_z(None, np.concatenate([[0.3], z_prev]), 0.2)
    np.testing.assert_array_equal(z, z_prev)
