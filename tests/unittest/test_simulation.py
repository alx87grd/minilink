import unittest
import warnings
import contextlib
import io
from types import SimpleNamespace
from unittest.mock import patch
import numpy as np
import pytest
from minilink.core.backends import array_module
from minilink.core.system import DEFAULT_STEP, DynamicSystem
from minilink.core.backends import BACKEND_AUTO
from minilink.simulation.simulator import Simulator
from minilink.core.system import AUTO_DT_SCALE


def _have_jax() -> bool:
    try:
        import jax

        return True
    except ImportError:
        return False


class StableLinearSystem(DynamicSystem):
    def __init__(self):
        super().__init__(state_dim=1, input_dim=1, output_dim=1, y_dependencies=())
        self.name = "StableLinearSystem"
        self.x0 = np.array([1.0])

    def f(self, x, u, t=0, params=None):
        xp = array_module(x)
        return xp.array([-x[0] + u[0]])

    def h(self, x, u, t=0, params=None):
        xp = array_module(x)
        return xp.array([x[0]])


class TwoPortLinearSystem(DynamicSystem):
    def __init__(self):
        super().__init__(state_dim=1, output_dim=1, y_dependencies=())
        self.name = "TwoPortLinearSystem"
        self.add_input_port("left", nominal_value=1.0)
        self.add_input_port("right", nominal_value=2.0)
        self.x0 = np.array([0.0])

    def f(self, x, u, t=0, params=None):
        xp = array_module(x)
        return xp.array([-x[0] + u[0] + 2.0 * u[1]])

    def h(self, x, u, t=0, params=None):
        xp = array_module(x)
        return xp.array([x[0]])


class DiscontinuousLinearSystem(StableLinearSystem):
    def __init__(self):
        super().__init__()
        self.solver_info["discontinuous_behavior"] = True


class TestNewSimulator(unittest.TestCase):
    def test_a_diagram_x0_set_by_the_user_is_kept(self):
        from minilink import Pendulum, StateFeedback

        K = np.array([[10.0, 2.0]])
        loop = StateFeedback(K) @ Pendulum()
        loop.x0 = np.array([0.5, -0.2])
        traj = loop.compute_trajectory(tf=0.05, verbose=False)
        np.testing.assert_allclose(traj.x[:, 0], [0.5, -0.2])
        np.testing.assert_allclose(loop.x0, [0.5, -0.2])

        plant = Pendulum()
        loop = StateFeedback(K) @ plant
        plant.x0 = np.array([0.7, 0.0])  # set on the block after composition
        traj = loop.compute_trajectory(tf=0.05, verbose=False)
        np.testing.assert_allclose(traj.x[:, 0], [0.7, 0.0])

    @pytest.mark.filterwarnings("ignore:Discontinuous feedback")
    def test_default_solver_auto_selects_euler_for_discontinuous_system(self):
        sim = Simulator(
            DiscontinuousLinearSystem(),
            tf=1.0,
            n_samples=5,
            verbose=False,
        )
        self.assertEqual(sim.solver_mode, "euler")

    def test_large_grid_numpy_stays_scipy(self):
        sim = Simulator(
            StableLinearSystem(),
            tf=1.0,
            n_samples=10000,
            backend="numpy",
            verbose=False,
        )
        self.assertEqual(sim.solver_mode, "scipy")

    def test_default_compile_backend_is_numpy(self):
        sim = Simulator(StableLinearSystem(), tf=1.0, n_samples=5, verbose=False)
        self.assertEqual(sim.backend, "numpy")

    @pytest.mark.optional
    @pytest.mark.jax
    @unittest.skipUnless(_have_jax(), "jax not installed")
    def test_compile_backend_auto_resolves_to_jax_when_available(self):
        sim = Simulator(
            StableLinearSystem(),
            tf=1.0,
            n_samples=5,
            backend=BACKEND_AUTO,
            verbose=False,
        )
        self.assertEqual(sim.backend, "jax")

    @pytest.mark.optional
    @pytest.mark.jax
    @unittest.skipUnless(_have_jax(), "jax not installed")
    def test_a_large_uniform_jax_grid_stays_scipy(self):
        sim = Simulator(
            StableLinearSystem(),
            tf=1.0,
            n_samples=10000,
            backend="jax",
            verbose=False,
        )
        self.assertEqual(sim.solver_mode, "scipy")

    @pytest.mark.optional
    @pytest.mark.jax
    @unittest.skipUnless(_have_jax(), "jax not installed")
    @pytest.mark.filterwarnings("ignore:Discontinuous feedback")
    def test_discontinuous_jax_large_grid_stays_euler(self):
        sim = Simulator(
            DiscontinuousLinearSystem(),
            tf=1.0,
            n_samples=10000,
            backend="jax",
            verbose=False,
        )
        self.assertEqual(sim.solver_mode, "euler")

    @pytest.mark.filterwarnings("ignore:Discontinuous feedback")
    def test_discontinuous_auto_dt_is_the_scaled_time_constant(self):
        sim = Simulator(
            DiscontinuousLinearSystem(),
            tf=0.01,
            verbose=False,
        )
        self.assertAlmostEqual(sim.t[1] - sim.t[0], DEFAULT_STEP)

    def test_discontinuous_auto_solver_emits_warning(self):
        with pytest.warns(UserWarning, match="Discontinuous feedback"):
            Simulator(
                DiscontinuousLinearSystem(),
                tf=1.0,
                n_samples=5,
                verbose=False,
            )

    def test_discontinuous_forced_rk4_emits_substep_warning(self):
        with pytest.warns(UserWarning, match="sub-step"):
            Simulator(
                DiscontinuousLinearSystem(),
                tf=1.0,
                n_samples=5,
                solver="rk4",
                verbose=False,
            )

    def test_discontinuous_forced_scipy_stiff_emits_adaptive_warning(self):
        with pytest.warns(UserWarning, match="adaptive stepping"):
            Simulator(
                DiscontinuousLinearSystem(),
                tf=1.0,
                n_samples=5,
                solver="scipy_stiff",
                verbose=False,
            )

    def test_coarse_dt_warning_falls_back_to_the_system_default(self):
        sys = DiscontinuousLinearSystem()
        del sys.solver_info["smallest_time_constant"]
        with patch("minilink.core.system.DEFAULT_STEP", 0.002):
            with pytest.warns(UserWarning, match=r"consider dt <= 0\.002"):
                Simulator(sys, tf=1.0, dt=0.01, solver="euler", verbose=False)

    def test_smooth_system_emits_no_discontinuous_warning(self):
        with warnings.catch_warnings(record=True) as caught:
            warnings.simplefilter("always", UserWarning)
            Simulator(StableLinearSystem(), tf=1.0, n_samples=5, verbose=False)
        discontinuous_msgs = [
            w.message for w in caught if "Discontinuous feedback" in str(w.message)
        ]
        self.assertEqual(discontinuous_msgs, [])

    def test_invalid_time_grid_arguments_raise_value_error(self):
        sys = StableLinearSystem()
        with self.assertRaises(ValueError):
            Simulator(sys, tf=0.0, n_samples=5, verbose=False)
        with self.assertRaises(ValueError):
            Simulator(sys, tf=1.0, n_samples=1, verbose=False)
        with self.assertRaises(ValueError):
            Simulator(sys, tf=1.0, dt=0.0, verbose=False)

    def test_invalid_x0_shape_raises_value_error(self):
        with self.assertRaises(ValueError):
            Simulator(
                StableLinearSystem(),
                x0=np.array([[1.0]]),
                tf=1.0,
                n_samples=5,
                verbose=False,
            )

    def test_a_failed_scipy_solve_raises_with_scipys_message(self):
        failed_solution = SimpleNamespace(
            success=False,
            status=-1,
            message="integration failed",
            nfev=12,
            njev=0,
            nlu=0,
            t=np.array([0.0]),
            y=np.array([[1.0]]),
        )
        sim = Simulator(StableLinearSystem(), tf=1.0, n_samples=5, verbose=False)
        with patch(
            "minilink.simulation.solvers.scipy_ivp.solve_ivp",
            return_value=failed_solution,
        ):
            with self.assertRaises(RuntimeError) as ctx:
                sim.solve()
        self.assertIn("integration failed", str(ctx.exception))

    def test_the_verbose_panel_prints_the_solvers_counters(self):
        sim = Simulator(
            StableLinearSystem(), tf=0.2, n_samples=3, solver="euler", verbose=True
        )
        with contextlib.redirect_stdout(io.StringIO()) as panel:
            traj = sim.solve()
        self.assertIn("integration_stats: {'solver': 'euler'", panel.getvalue())
        self.assertIn("'nfev': 2", panel.getvalue())
        self.assertEqual(traj.x.shape, (1, 3))
        self.assertEqual(traj.u.shape, (1, 3))

    def test_solve_with_u_validates_shape(self):
        sim = Simulator(
            StableLinearSystem(), tf=0.2, n_samples=3, solver="euler", verbose=False
        )
        bad_u = np.zeros((3, 1))
        with self.assertRaises(ValueError):
            sim.solve(u=bad_u)

    def test_solve_with_u_accepts_callable_full_input(self):
        sim = Simulator(
            StableLinearSystem(), tf=0.2, n_samples=3, solver="euler", verbose=False
        )
        traj = sim.solve(u=lambda t: 10.0 * t)
        np.testing.assert_allclose(traj.u, np.array([[0.0, 1.0, 2.0]]))

    def test_solve_with_u_accepts_constant_vector(self):
        sim = Simulator(
            TwoPortLinearSystem(), tf=0.2, n_samples=3, solver="euler", verbose=False
        )
        traj = sim.solve(u=np.array([3.0, 4.0]))
        np.testing.assert_allclose(traj.u, np.array([[3.0, 3.0, 3.0], [4.0, 4.0, 4.0]]))

    def test_solve_with_u_accepts_scalar_on_one_named_port(self):
        sim = Simulator(
            TwoPortLinearSystem(), tf=0.2, n_samples=3, solver="euler", verbose=False
        )
        traj = sim.solve(u=5.0, port="left")
        np.testing.assert_allclose(traj.u[0, :], np.array([5.0, 5.0, 5.0]))
        np.testing.assert_allclose(traj.u[1, :], np.array([2.0, 2.0, 2.0]))

    def test_solve_with_u_supports_fixed_step_rk4(self):
        sim = Simulator(
            StableLinearSystem(),
            tf=0.2,
            n_samples=3,
            solver="rk4",
            verbose=False,
        )
        u_traj = np.zeros((1, 3))
        traj = sim.solve(u=u_traj)
        self.assertEqual(sim.solver_mode, "rk4")
        np.testing.assert_allclose(traj.u, u_traj)
        np.testing.assert_allclose(traj.x[:, 0], [1.0])
        self.assertLess(traj.x[0, -1], 1.0)

    def test_wrapper_compute_trajectory_uses_new_simulator_path(self):
        sys = StableLinearSystem()
        traj = sys.compute_trajectory(
            tf=0.2, n_samples=3, solver="euler", show=False, verbose=False
        )
        self.assertIs(sys.traj, traj)
        self.assertEqual(traj.x.shape, (1, 3))
        self.assertEqual(traj.u.shape, (1, 3))
        self.assertEqual(traj.t.shape, (3,))

    def test_wrapper_compute_trajectory_with_u_accepts_full_input_trajectory(self):
        sys = StableLinearSystem()
        u_traj = np.array([[0.0, 0.5, 1.0]])
        traj = sys.compute_trajectory(
            u=u_traj, tf=0.2, n_samples=3, solver="euler", show=False, verbose=False
        )
        self.assertIs(sys.traj, traj)
        np.testing.assert_allclose(traj.u, u_traj)

    def test_wrapper_compute_trajectory_with_u_samples_callable_on_one_named_port(self):
        sys = TwoPortLinearSystem()
        traj = sys.compute_trajectory(
            u=lambda t: 10.0 * t,
            port="left",
            tf=0.2,
            n_samples=3,
            solver="euler",
            show=False,
            verbose=False,
        )
        np.testing.assert_allclose(traj.u[0, :], np.array([0.0, 1.0, 2.0]))
        np.testing.assert_allclose(traj.u[1, :], np.array([2.0, 2.0, 2.0]))


def test_last_stats_hold_the_latest_solve_counts_of_f():
    # RK4 evaluates f four times per step; the adaptive solver reports its own count
    sim = Simulator(StableLinearSystem(), tf=1.0, n_samples=11, solver="rk4")
    assert sim.last_stats is None
    sim.solve()
    assert sim.last_stats["nfev"] == 4 * 10
    sim = Simulator(StableLinearSystem(), tf=1.0, n_samples=11, solver="scipy")
    sim.solve()
    assert sim.last_stats["nfev"] > 0
    assert sim.last_stats["success"]


class TestEulerSolverModes(unittest.TestCase):
    def setUp(self):
        self.plant = StableLinearSystem()
        self.ev = self.plant.compile(backend="numpy", verbose=False)

    def test_a_fixed_step_solver_refuses_a_nonuniform_grid_naming_scipy(self):
        from minilink.simulation.solvers.euler_fixed import integrate_euler
        from minilink.simulation.solvers.rk4_fixed import integrate_rk4

        times = np.array([0.0, 0.05, 0.2, 0.25])
        u = np.zeros((1, times.size))
        cases = ((integrate_euler, "euler"), (integrate_rk4, "rk4"))
        for integrate, name in cases:
            message = (
                f"solver='{name}' steps at a fixed dt and needs a uniform time grid; "
                ".*solver='scipy'"
            )
            with self.assertRaisesRegex(ValueError, message):
                integrate(self.ev, times, self.plant.x0)
            with self.assertRaisesRegex(ValueError, message):
                integrate(self.ev, times, self.plant.x0, u)

    def test_forced_callable_of_another_size_is_named(self):
        sim = Simulator(StableLinearSystem(), tf=0.2, n_samples=3, verbose=False)
        with self.assertRaisesRegex(ValueError, "u callable returned wrong dimension"):
            sim.solve(u=lambda t: [t, t])

    def test_an_uneven_grid_at_the_nanosecond_scale_is_not_uniform(self):
        from minilink.analysis.linear import uniform_step
        from minilink.simulation.solvers.solver import fixed_steps_of
        from minilink.simulation.solvers.euler_fixed import integrate_euler
        from minilink.simulation.solvers.rk4_fixed import integrate_rk4

        times = np.array([0.0, 1e-9, 3e-9, 4e-9])
        for integrate in (integrate_euler, integrate_rk4):
            with self.assertRaisesRegex(ValueError, "needs a uniform time grid"):
                integrate(self.ev, times, self.plant.x0)
        self.assertIsNone(fixed_steps_of(times))
        with self.assertRaisesRegex(ValueError, "uniform time grid"):
            uniform_step(times)

        # An even grid at the same scale is uniform
        even = 1e-9 * np.arange(4)
        self.assertIsNotNone(fixed_steps_of(even))
        self.assertEqual(uniform_step(even), even[1])

    def test_simulator_accepts_euler(self):
        sim = Simulator(
            StableLinearSystem(),
            tf=0.2,
            n_samples=3,
            solver="euler",
            verbose=False,
        )
        traj = sim.solve()
        self.assertEqual(sim.solver_mode, "euler")
        self.assertEqual(traj.x.shape, (1, 3))


from minilink.blocks.routing import Gain
from minilink.blocks.sources import Step
from minilink.simulation.static_simulator import StaticSimulator

try:
    import jax

    _JAX_AVAILABLE = True
except ImportError:
    _JAX_AVAILABLE = False


class TestStaticSimulator(unittest.TestCase):
    def test_gain_compute_trajectory_shape(self):
        gain = Gain(K=2.0, dim=1)
        traj = gain.compute_trajectory(t0=0, tf=1, n_samples=5, verbose=False)
        self.assertEqual(traj.x.shape, (0, 5))
        self.assertEqual(traj.u.shape, (1, 5))
        self.assertIn("y", traj.signals)
        np.testing.assert_allclose(traj.signals["y"], np.zeros((1, 5)))

    def test_a_block_whose_output_is_named_u_simulates(self):
        from minilink import P

        ctl = P(2.0, ports="reference")
        traj = ctl.compute_trajectory(t0=0, tf=1, n_samples=5, verbose=False)
        self.assertEqual(traj.u.shape, (2, 5))  # the stacked inputs r, y
        self.assertNotIn("u", traj.signals)

    def test_step_source_signals_on_grid(self):
        step = Step(
            initial_value=np.array([0.0]), final_value=np.array([1.0]), step_time=0.5
        )
        traj = step.compute_trajectory(t0=0, tf=1, n_samples=3, verbose=False)
        self.assertEqual(traj.x.shape, (0, 3))
        y = traj.signals["y"]
        np.testing.assert_array_equal(y[:, 0], [0.0])
        np.testing.assert_array_equal(y[:, 1], [1.0])
        np.testing.assert_array_equal(y[:, 2], [1.0])

    def test_static_simulator_direct(self):
        gain = Gain(K=3.0, dim=1)
        sim = StaticSimulator(gain, t0=0, tf=0.2, n_samples=3)
        traj = sim.solve(u=np.array([[1.0, 2.0, 3.0]]))
        np.testing.assert_allclose(traj.signals["y"], [[3.0, 6.0, 9.0]])


@pytest.mark.optional
@pytest.mark.jax
@unittest.skipUnless(_JAX_AVAILABLE, "JAX not installed")
class TestStaticSimulatorJax(unittest.TestCase):
    def test_gain_jax_compile_backend(self):
        gain = Gain(K=2.0, dim=1)
        traj = gain.compute_trajectory(
            t0=0, tf=0.5, n_samples=3, backend="jax", verbose=False
        )
        self.assertEqual(traj.x.shape, (0, 3))
        self.assertIn("y", traj.signals)


from minilink.control.modelbased import SlidingMode
from minilink.core.closed_loop import closed_loop
from minilink.dynamics.catalog.pendulum.pendulum import Pendulum
from minilink.simulation.simulator import Simulator

TF = 1.0
DT_COARSE = 0.1


def _build_smc_diagram():
    """A sliding-mode loop on a pendulum whose model mass is half the plant's."""
    plant = Pendulum(length=1.0, mass=1.0)
    model = Pendulum(length=1.0, mass=0.5)
    plant.x0 = np.array([1.0, 0.0])
    ref = Step(
        initial_value=np.array([np.pi, 0.0]),
        final_value=np.array([0.0, 0.0]),
        step_time=0.5,
    )
    smc = SlidingMode(model, lam=20.0, gain=8.0, nab=0.15)
    return ref >> closed_loop(smc, plant)


def _max_ddq_consistency_error(diagram, traj):
    """Max |Δdq/Δt − ddq_from_f| on interior grid points."""
    q = traj.x[0]
    dq = traj.x[1]
    dt = np.diff(traj.t)
    ddq_num = np.diff(dq) / dt
    errors = []
    for i in range(len(ddq_num)):
        x_i = np.array([q[i], dq[i]])
        k = diagram.f(x_i, traj.u[:, i], traj.t[i])
        errors.append(abs(ddq_num[i] - float(k[1])))
    return float(np.max(errors)) if errors else 0.0


def _integrate(diagram, *, solver, dt=DT_COARSE, tf=TF):
    return diagram.compute_trajectory(
        tf=tf, dt=dt, solver=solver, show=False, verbose=False
    )


@pytest.mark.filterwarnings("ignore:Discontinuous feedback")
class TestDiscontinuousSolvers(unittest.TestCase):
    def setUp(self):
        self.diagram = _build_smc_diagram()
        self.assertTrue(self.diagram.solver_info["discontinuous_behavior"])

    def test_auto_solver_selects_euler(self):
        sim = Simulator(self.diagram, tf=TF, dt=DT_COARSE, verbose=False)
        self.assertEqual(sim.solver_mode, "euler")

    def test_auto_dt_uses_discontinuous_scale(self):
        sim = Simulator(self.diagram, tf=0.5, verbose=False)
        tau = self.diagram.solver_info["smallest_time_constant"]
        expected_dt = tau * AUTO_DT_SCALE
        self.assertAlmostEqual(sim.t[1] - sim.t[0], expected_dt)

    def test_euler_matches_f_based_ddq_better_than_rk4_on_coarse_dt(self):
        traj_euler = _integrate(self.diagram, solver="euler")
        traj_rk4 = _integrate(self.diagram, solver="rk4")
        err_euler = _max_ddq_consistency_error(self.diagram, traj_euler)
        err_rk4 = _max_ddq_consistency_error(self.diagram, traj_rk4)
        self.assertLess(
            err_euler,
            err_rk4,
            "Euler should align Δdq/Δt with f-based ddq better than RK4 sub-steps",
        )

    def test_rk4_coarse_dt_can_freeze_state_while_euler_moves(self):
        traj_euler = _integrate(self.diagram, solver="euler")
        traj_rk4 = _integrate(self.diagram, solver="rk4")
        dq_motion_euler = float(np.max(np.abs(np.diff(traj_euler.x[1]))))
        dq_motion_rk4 = float(np.max(np.abs(np.diff(traj_rk4.x[1]))))
        self.assertGreater(
            dq_motion_euler,
            dq_motion_rk4,
            "RK4 sub-step cancellation can stall dq updates on a coarse grid",
        )

    @pytest.mark.skip(
        reason="SciPy adaptive solvers on discontinuous SMC closed loops can hang for minutes (Zeno-like refinement near sign(s) switches); not for smoke."
    )
    def test_scipy_adaptive_on_smc_not_for_smoke(self):
        """Documented skip — run manually only with a long timeout if needed."""
        _integrate(self.diagram, solver="scipy_stiff", tf=0.5)


from minilink.blocks.basic import Integrator


class TestStepSubsteps(unittest.TestCase):
    def test_substeps_are_the_fine_rollout_of_the_held_input(self):
        plant = Integrator()
        evaluator = plant.compile()
        x0 = np.array([0.0])
        u_hold = np.array([1.0])
        x_final = evaluator.step(x0, u_hold, 0.0, dt=0.1, substeps=5)
        x_seq = evaluator.rollout(x0, np.ones((5, 1)), 0.0, 0.02)
        np.testing.assert_allclose(x_final, x_seq[-1], rtol=1e-10, atol=1e-10)


from minilink.control.siso import P
from minilink.core.discrete.sampled_system import SampledSystem


class ScheduledP(P):
    """A block whose own ``%`` extends the base operator."""

    def __mod__(self, schedule):
        return super().__mod__(schedule)


class TestTheClockOperator(unittest.TestCase):
    """``%`` puts any block on a clock, a block's own override included."""

    def test_mod_override_calling_super_puts_the_block_on_a_clock(self):
        """``%`` is the clock for every block, an override that calls the base's included."""
        ctl = ScheduledP(0.3, ports="reference")
        sampled = ctl % 0.02
        self.assertIsInstance(sampled, SampledSystem)
        self.assertEqual(sampled.sample_period, 0.02)

    def test_mpc_mod_sets_the_native_laws_period(self):
        pytest = __import__("pytest")
        jax = pytest.importorskip("jax")
        del jax
        from minilink.control import ModelPredictiveController
        from minilink.core.backends import configure_jax
        from minilink.core.costs import QuadraticCost
        from minilink import BicycleDynRate
        from minilink.planning.problems import PlanningProblem
        from minilink.planning.trajectory_optimization.direct_collocation import (
            DirectCollocationTranscription,
        )
        from minilink.planning.trajectory_optimization.planner import (
            TrajectoryOptimizationPlanner,
        )

        configure_jax(enable_x64=True)
        sys = BicycleDynRate()
        x0 = sys.x0.copy()
        planner = TrajectoryOptimizationPlanner(
            PlanningProblem(
                sys=sys,
                horizon=1.0,
                x0=x0,
                cost=QuadraticCost.from_system(sys, x_bar=x0),
                U=sys.input_box,
            ),
            transcription=DirectCollocationTranscription(n_steps=5),
            backend="jax",
            method="slsqp",
            options={"maxiter": 5, "ftol": 0.1},
        )
        computer = ModelPredictiveController(planner) % 0.2
        self.assertEqual(computer.sample_period, 0.2)
        self.assertIn("y", computer.inputs)
        self.assertEqual(list(computer.outputs)[:2], ["u", "z"])


from minilink.simulation.realtime import (
    CallbackInput,
    CallbackOutput,
    LiveSignalPlotOutput,
    RealtimeSimulator,
)


class TestRealtimeSimulator(unittest.TestCase):
    def test_headless_run_returns_trajectory(self):
        sys = StableLinearSystem()
        rt_sim = RealtimeSimulator(
            sys,
            frame_dt=0.01,
            sim_dt=0.005,
            renderer=None,
            input=CallbackInput(lambda t, x: np.array([2.0])),
            max_steps=5,
        )
        traj = rt_sim.run()

        # Initial sample + one sample per frame; locked clock → uniform grid.
        self.assertEqual(traj.t.size, 6)
        self.assertEqual(traj.x.shape, (1, 6))
        self.assertEqual(traj.u.shape, (1, 6))
        np.testing.assert_allclose(np.diff(traj.t), 0.01)
        # Sample k holds the input applied from x_k, the end sample the last one
        np.testing.assert_allclose(traj.u, 2.0)
        # dx = -x + u with u=2 pulls the state up from x0=1 toward 2.
        self.assertGreater(traj.x[0, -1], traj.x[0, 0])
        self.assertIs(rt_sim.last_traj, traj)

    def test_nominal_input_and_output_publish(self):
        sys = TwoPortLinearSystem()
        published = []
        rt_sim = RealtimeSimulator(
            sys,
            frame_dt=0.01,
            renderer=None,
            output=CallbackOutput(
                lambda t, x, u, outputs: published.append((t, u.copy(), outputs))
            ),
            max_steps=3,
        )
        traj = rt_sim.run()

        # No input attached → nominal port values are held every frame.
        np.testing.assert_allclose(traj.u[:, -1], [1.0, 2.0])
        self.assertEqual(len(published), 3)
        _, u_pub, outputs_pub = published[0]
        np.testing.assert_allclose(u_pub, [1.0, 2.0])
        self.assertIn("y", outputs_pub)

    def test_tf_stops_the_run(self):
        traj = RealtimeSimulator(
            StableLinearSystem(),
            frame_dt=0.01,
            renderer=None,
            tf=0.03,
        ).run()
        self.assertAlmostEqual(traj.t[-1], 0.03)

    def test_auto_compile_backend_prefers_jax_when_available(self):
        rt_sim = RealtimeSimulator(
            StableLinearSystem(),
            frame_dt=0.01,
            renderer=None,
            backend=None,
            max_steps=1,
        )
        if _have_jax():
            self.assertEqual(rt_sim.backend, "jax")
        else:
            self.assertEqual(rt_sim.backend, "numpy")
        self.assertEqual(rt_sim.evaluator.backend, rt_sim.backend)

    def test_realtime_overrun_emits_warning(self):
        import time
        import warnings

        def slow_u(t, x):
            time.sleep(0.03)
            return np.array([0.0])

        rt_sim = RealtimeSimulator(
            StableLinearSystem(),
            frame_dt=0.005,
            renderer=None,
            backend="numpy",
            input=CallbackInput(slow_u),
            max_steps=2,
        )
        with warnings.catch_warnings(record=True) as caught:
            warnings.simplefilter("always")
            rt_sim.run()
        messages = [
            str(w.message) for w in caught if issubclass(w.category, UserWarning)
        ]
        self.assertTrue(
            any("behind real time" in msg for msg in messages),
            f"expected real-time overrun warning, got {messages!r}",
        )
        self.assertGreater(rt_sim.n_overruns, 0)

    def test_auto_sim_dt_calibrates_and_caps_at_live_ceiling(self):
        frame_dt = 1 / 30.0
        rt_sim = RealtimeSimulator(
            StableLinearSystem(),
            frame_dt=frame_dt,
            renderer=None,
            backend="numpy",
            max_steps=1,
        )
        # Default plant offline_dt=1e-4 → many steps fit; live ceiling (10) binds.
        self.assertAlmostEqual(rt_sim.sim_dt, frame_dt / 10)
        rt_sim.run()
        self.assertAlmostEqual(rt_sim.sim_dt, frame_dt / 10)
        self.assertTrue(rt_sim.stepper.auto_sim_dt)

    def test_auto_sim_dt_fine_cap_follows_offline_auto_dt(self):
        frame_dt = 1 / 30.0
        sys = StableLinearSystem()
        # Offline auto dt = 0.1 * 0.1 = 0.01 → only ~3 offline steps per frame.
        sys.solver_info["smallest_time_constant"] = 0.1
        rt_sim = RealtimeSimulator(
            sys,
            frame_dt=frame_dt,
            renderer=None,
            backend="numpy",
            max_steps=1,
        )
        n_max = rt_sim.stepper.max_substeps()
        self.assertEqual(n_max, 3)
        self.assertAlmostEqual(rt_sim.sim_dt, frame_dt / 3)
        rt_sim.run()
        self.assertAlmostEqual(rt_sim.sim_dt, frame_dt / 3)

    def test_auto_sim_dt_coarsens_when_probe_is_expensive(self):
        import time as time_mod

        frame_dt = 0.05
        rt_sim = RealtimeSimulator(
            StableLinearSystem(),
            frame_dt=frame_dt,
            renderer=None,
            backend="numpy",
            max_steps=1,
        )
        real_step = rt_sim.evaluator.step
        n_cap = rt_sim.stepper.max_substeps()

        def slow_step(x, u, t, params=None, *, dt, solver="rk4", substeps=1):
            # ~3 ms per substep → probe exceeds the quarter-frame budget.
            time_mod.sleep(0.003 * substeps)
            return real_step(x, u, t, params, dt=dt, solver=solver, substeps=substeps)

        x0 = rt_sim.sys.x0
        u0 = rt_sim.sys.u_nominal
        with patch.object(rt_sim.evaluator, "step", side_effect=slow_step):
            rt_sim.stepper.calibrate(x0, u0, 0.0)
        n_sub = int(round(frame_dt / rt_sim.sim_dt))
        self.assertLess(n_sub, n_cap)
        self.assertGreaterEqual(n_sub, 1)

    def test_a_headless_run_keeps_the_finest_automatic_step_and_repeats(self):
        frame_dt = 0.05
        runs = []
        for _ in range(2):
            rt_sim = RealtimeSimulator(
                StableLinearSystem(),
                frame_dt=frame_dt,
                renderer=None,
                backend="numpy",
                input=CallbackInput(lambda t, x: np.array([np.sin(t)])),
                tf=0.5,
            )
            with patch.object(rt_sim.stepper, "calibrate") as calibrate:
                runs.append(rt_sim.run())
            calibrate.assert_not_called()
            self.assertEqual(rt_sim.sim_dt, frame_dt / rt_sim.stepper.max_substeps())
        np.testing.assert_array_equal(runs[0].x, runs[1].x)
        np.testing.assert_array_equal(runs[0].t, runs[1].t)

    def test_verbose_prints_compile_warmup_and_frame_status(self):
        buf = io.StringIO()
        with contextlib.redirect_stdout(buf):
            RealtimeSimulator(
                StableLinearSystem(),
                frame_dt=0.01,
                renderer=None,
                backend="numpy",
                max_steps=2,
                verbose=True,
            ).run()
        out = buf.getvalue()
        self.assertIn("Real-Time Simulation", out)
        self.assertIn("compile:", out)
        self.assertIn("warm-up:", out)
        self.assertIn("Running live session", out)
        self.assertIn("compute=", out)
        self.assertIn("budget=", out)
        self.assertIn("Completed in", out)
        self.assertIn("n_frames:", out)

    def test_live_signal_plot_output_updates_rolling_window(self):
        import matplotlib.pyplot as plt

        sys = StableLinearSystem()
        live_out = LiveSignalPlotOutput(
            window=0.03,
            every=2,
            show=False,
            close_on_stop=True,
        )
        rt_sim = RealtimeSimulator(
            sys,
            frame_dt=0.01,
            sim_dt=0.005,
            renderer=None,
            backend="numpy",
            input=CallbackInput(lambda t, x: np.array([2.0])),
            output=live_out,
            max_steps=6,
        )
        traj = rt_sim.run()

        self.assertEqual(traj.t.size, 7)
        # Window of 0.03 s at the last frame, t=0.05, keeps t=0.02..0.05 (4 samples).
        win_traj = live_out.window_trajectory()
        np.testing.assert_allclose(win_traj.t, [0.02, 0.03, 0.04, 0.05])
        self.assertEqual(len(live_out.lines), 2)  # x and u
        np.testing.assert_allclose(live_out.lines[0].get_xdata(), win_traj.t)
        np.testing.assert_allclose(live_out.lines[0].get_ydata(), win_traj.x[0])
        np.testing.assert_allclose(live_out.lines[1].get_ydata(), win_traj.u[0])
        plt.close("all")

    def test_realtime_simulator_plot_flag_and_diagram_signals(self):
        import matplotlib.pyplot as plt
        from minilink import Pendulum, StateFeedback

        plant = Pendulum()
        ctl = StateFeedback(np.array([[10.0, 2.0]]))
        loop = ctl @ plant

        live_out = LiveSignalPlotOutput(
            window=0.05,
            every=1,
            show=False,
            close_on_stop=True,
        )
        published = []
        rt_sim = RealtimeSimulator(
            loop,
            frame_dt=0.01,
            sim_dt=0.005,
            renderer=None,
            backend="numpy",
            plot=True,
            output=CallbackOutput(lambda t, x, u, outputs: published.append(outputs)),
            max_steps=3,
        )
        # Replace the default shown LiveSignalPlotOutput with the headless one for CI
        rt_sim.output.outputs = (live_out, rt_sim.output.outputs[1])

        with patch.object(
            loop,
            "reconstruct_internal_signals",
            wraps=loop.reconstruct_internal_signals,
        ) as spy_reconstruct:
            rt_sim.run()
            # Internal diagram signals are sampled incrementally per step, never reconstructed O(N).
            self.assertEqual(spy_reconstruct.call_count, 0)

        # A user output that overrides publish alone inherits the base contract: it is
        # opened beside the live plot and still receives the boundary outputs
        self.assertEqual(len(published), 3)
        self.assertIn("y", published[0])
        self.assertIn("controller:u", live_out.resolved_signals)
        win_traj = live_out.window_trajectory()
        self.assertTrue(win_traj.has_signal("controller:u"))
        self.assertEqual(len(live_out.lines), 3)  # x[0], x[1], controller:u[0]
        plt.close("all")

    def test_pygame_input_windowless_when_joystick_connected(self):
        import os
        from unittest.mock import MagicMock

        from minilink.simulation.realtime import PygameInput

        sys = TwoPortLinearSystem()
        sys.inputs["left"].lower[0] = -10.0
        sys.inputs["left"].upper[0] = 10.0
        sys.inputs["right"].lower[0] = -5.0
        sys.inputs["right"].upper[0] = 5.0

        fake_joy = MagicMock()
        fake_joy.get_numaxes.return_value = 6
        fake_joy.get_axis.side_effect = lambda idx: {
            0: -0.4,
            1: 0.5,
            2: -1.0,
            3: -0.5,
            4: -0.25,
            5: -1.0,
        }[idx]

        fake_pygame = MagicMock()
        fake_pygame.display.get_init.return_value = False
        fake_pygame.display.get_surface.return_value = None
        fake_pygame.joystick.get_count.return_value = 1
        fake_pygame.joystick.Joystick.return_value = fake_joy
        fake_pygame.key.key_code.side_effect = lambda name: hash(name) % 256
        fake_pygame.key.get_pressed.return_value = [False] * 256
        fake_pygame.event.get.return_value = []

        inp = PygameInput(joystick_axes=[(1, 1.0), (0, -1.0)], camera_rate=2.0)
        with patch(
            "minilink.simulation.realtime.pygame_input.import_pygame",
            return_value=fake_pygame,
        ):
            inp.open(sys)
            self.assertEqual(
                os.environ.get("SDL_JOYSTICK_ALLOW_BACKGROUND_EVENTS"), "1"
            )
            # A connected joystick skips the 640x240 focus window in "auto" mode.
            fake_pygame.display.set_mode.assert_not_called()
            self.assertIsNone(inp._screen)
            # On 6-axis gamepads (Xbox), right stick axes (3, 4) are auto-assigned to camera orbit.
            self.assertEqual(inp._joy_camera_axes, ((3, -1.0), (4, -1.0)))

            u, should_stop = inp.poll(0.0, sys.x0)
            self.assertFalse(should_stop)
            # From the nominal values (1, 2): left = 1 + 0.5 (10 − 1) = 5.5;
            # right, d = −1.0 · (−0.4) = 0.4: 2 + 0.4 (5 − 2) = 3.2
            np.testing.assert_allclose(u, [5.5, 3.2])
            d_az, d_el = inp.poll_camera(0.1)
            np.testing.assert_allclose([d_az, d_el], [0.1, 0.05])

            inp.close()
            fake_pygame.quit.assert_called_once()

            # When right-stick axes (3 or 4) are used for control, camera orbit is disabled.
            inp_plane = PygameInput(joystick_axes=[(5, 1.0), (3, 1.0)])
            inp_plane.open(sys)
            self.assertEqual(inp_plane._joy_camera_axes, ())
            self.assertEqual(inp_plane.poll_camera(0.1), (0.0, 0.0))
            inp_plane.close()

    def test_hold_mode_sweeps_from_the_nominal_value_to_the_bounds(self):
        from unittest.mock import MagicMock

        from minilink.simulation.realtime import PygameInput

        # A thrust port: nominal 2 (the trim), bounds [0, 10]
        sys = StableLinearSystem()
        sys.inputs["u"].nominal_value = np.array([2.0])
        sys.inputs["u"].lower[0] = 0.0
        sys.inputs["u"].upper[0] = 10.0

        stick = {"value": 0.0}
        fake_joy = MagicMock()
        fake_joy.get_numaxes.return_value = 1
        fake_joy.get_axis.side_effect = lambda idx: stick["value"]
        keys = [False] * 256
        fake_pygame = MagicMock()
        fake_pygame.display.get_init.return_value = False
        fake_pygame.display.get_surface.return_value = None
        fake_pygame.joystick.get_count.return_value = 1
        fake_pygame.joystick.Joystick.return_value = fake_joy
        fake_pygame.key.key_code.side_effect = {"up": 1, "down": 2}.get
        fake_pygame.key.get_pressed.return_value = keys
        fake_pygame.event.get.return_value = []

        inp = PygameInput(mode="hold", key_axes=[("up", "down")])
        with patch(
            "minilink.simulation.realtime.pygame_input.import_pygame",
            return_value=fake_pygame,
        ):
            inp.open(sys)

            # Released keys and a centred stick: the nominal value u₀
            np.testing.assert_allclose(inp.poll(0.0, sys.x0)[0], [2.0])

            # A key is the full deflection: the bound on its side
            keys[1] = True
            np.testing.assert_allclose(inp.poll(0.0, sys.x0)[0], [10.0])
            keys[1], keys[2] = False, True
            np.testing.assert_allclose(inp.poll(0.0, sys.x0)[0], [0.0])
            keys[2] = False

            # The stick: u = u₀ + d (u_max − u₀) for d > 0, u₀ + |d| (u_min − u₀) for d < 0
            stick["value"] = 0.5
            np.testing.assert_allclose(inp.poll(0.0, sys.x0)[0], [6.0])
            stick["value"] = -0.5
            np.testing.assert_allclose(inp.poll(0.0, sys.x0)[0], [1.0])
            inp.close()

    def test_keyboard_interrupt_returns_partial_trajectory(self):
        sys = StableLinearSystem()
        calls = 0

        def interrupt_on_third_step(t, x):
            nonlocal calls
            calls += 1
            if calls >= 3:
                raise KeyboardInterrupt
            return np.array([1.0])

        rt_sim = RealtimeSimulator(
            sys,
            frame_dt=0.01,
            sim_dt=0.005,
            renderer=None,
            backend="numpy",
            input=CallbackInput(interrupt_on_third_step),
            max_steps=10,
        )
        traj = rt_sim.run()
        # Sample 0 + 2 completed steps before KeyboardInterrupt on step 3.
        self.assertEqual(traj.t.size, 3)
        self.assertIs(rt_sim.last_traj, traj)

    def test_game_facade_forwards_joystick_axes(self):
        from unittest.mock import MagicMock

        sys = TwoPortLinearSystem()
        with (
            patch("minilink.simulation.realtime.PygameInput") as mock_pg_cls,
            patch("minilink.simulation.realtime.RealtimeSimulator") as mock_rt_cls,
        ):
            expected_traj = MagicMock()
            mock_rt_cls.return_value.run.return_value = expected_traj

            out = sys.game(
                renderer=None,
                joystick_axes=[(1, 1.0), (3, -1.0)],
                camera_axes=[(2, 1.0), (0, 1.0)],
                tf=0.1,
            )

            mock_pg_cls.assert_called_once_with(
                joystick_axes=[(1, 1.0), (3, -1.0)],
                camera_axes=[(2, 1.0), (0, 1.0)],
            )
            self.assertIs(out, expected_traj)
            self.assertIs(sys.traj, expected_traj)

    def test_named_system_channels_in_live_and_offline_plots(self):
        import matplotlib.pyplot as plt
        from minilink.graphical.signals.time_signals import signal_figure

        sys = TwoPortLinearSystem()
        sys.state.labels = ["pos"]
        live_out = LiveSignalPlotOutput(
            signals=("y", "left", "pos"),
            window=0.05,
            every=1,
            show=False,
            close_on_stop=True,
        )
        rt_sim = RealtimeSimulator(
            sys,
            frame_dt=0.01,
            sim_dt=0.005,
            renderer=None,
            backend="numpy",
            output=live_out,
            max_steps=2,
        )
        traj = rt_sim.run()
        self.assertEqual(len(live_out.lines), 3)  # y (1), left (1), pos (1)

        # Offline spec builder resolves the same output port, input port, and state label.
        spec = signal_figure(sys, traj, signals=("y", "left", "pos"))
        self.assertEqual(len(spec.panels), 3)
        self.assertEqual(spec.panels[1].layers[0].label, "left[0]")
        self.assertEqual(spec.panels[2].layers[0].label, "pos")
        plt.close("all")

        # The renderer is plot_renderer; a name passed as plot is refused and says so
        with self.assertRaisesRegex(ValueError, "plot_renderer"):
            RealtimeSimulator(sys, renderer=None, plot="plotly")
        with self.assertRaisesRegex(ValueError, "renderer must be one of"):
            RealtimeSimulator(
                sys, renderer=None, plot=("y",), plot_renderer="invalid_renderer"
            )


def test_the_game_signal_plot_is_plotly_when_installed_else_matplotlib():
    from unittest import mock

    from minilink.core.facades import animation

    assert animation.live_plot_renderer_of("matplotlib") == "matplotlib"
    assert animation.live_plot_renderer_of("plotly") == "plotly"
    with mock.patch.object(animation, "find_spec", lambda name: object()):
        assert animation.live_plot_renderer_of(None) == "plotly"
    with mock.patch.object(animation, "find_spec", lambda name: None):
        assert animation.live_plot_renderer_of(None) == "matplotlib"


class DeclaredPendulum(Pendulum):
    """A pendulum whose time constant is given: ``τ = tau``."""

    def __init__(self, tau):
        super().__init__()
        self.solver_info["smallest_time_constant"] = tau


class UndeclaredPlant(DynamicSystem):
    """A custom plant that declares no time constant: ``ẋ = −x + u``."""

    def __init__(self):
        super().__init__(state_dim=1, input_dim=1, output_dim=1, y_dependencies=())

    def f(self, x, u, t=0, params=None):
        xp = array_module(x)
        return xp.array([-x[0] + u[0]])


class TestAutomaticTimeGrid(unittest.TestCase):
    """The solver first, then a grid sized to it: Δt = 0.1 τ_min, dividing every hold period."""

    def test_adaptive_default_is_a_fine_reporting_grid_with_scipy(self):
        from minilink.simulation.time_grid import DEFAULT_N_SAMPLES

        sim = Simulator(StableLinearSystem(), tf=10.0, verbose=False)
        self.assertEqual(sim.solver_mode, "scipy")
        self.assertEqual(sim.n_samples, DEFAULT_N_SAMPLES)
        self.assertAlmostEqual(sim.dt, 10.0 / (DEFAULT_N_SAMPLES - 1))
        self.assertTrue(sim.auto_time_grid)

    def test_fixed_step_solver_takes_dt_from_time_constant(self):
        sys = StableLinearSystem()
        sys.solver_info["smallest_time_constant"] = 0.1
        sim = Simulator(sys, tf=1.0, solver="rk4", verbose=False)
        self.assertAlmostEqual(sim.dt, 0.01)  # 0.1 * AUTO_DT_SCALE
        self.assertEqual(sim.n_samples, 101)

    def test_discontinuous_plant_defaults_to_euler_with_time_constant_dt(self):
        import warnings

        sys = StableLinearSystem()
        sys.solver_info["discontinuous_behavior"] = True
        sys.solver_info["smallest_time_constant"] = 0.05
        with warnings.catch_warnings():
            warnings.simplefilter("ignore")
            sim = Simulator(sys, tf=1.0, verbose=False)
        self.assertEqual(sim.solver_mode, "euler")
        self.assertAlmostEqual(sim.dt, 0.005)

    def test_loop_takes_dt_from_its_plant_time_constant(self):
        from minilink import Integrator, StateFeedback

        plant = DeclaredPendulum(0.5)
        controller = StateFeedback(np.array([[10.0, 2.0]]))

        alone = Simulator(plant, tf=1.0, solver="euler", verbose=False)
        loop = Simulator(controller @ plant, tf=1.0, solver="euler", verbose=False)
        np.testing.assert_array_equal(loop.t, alone.t)  # dt = 0.05, not 1e-4

        # An integrator, a pole at the origin, bounds no step
        with_integrator = controller @ plant + Integrator()
        self.assertEqual(with_integrator.solver_info["smallest_time_constant"], 0.5)

        # A custom stateful block that states nothing bounds no step either
        with_custom = controller @ plant + UndeclaredPlant()
        self.assertEqual(with_custom.solver_info["smallest_time_constant"], 0.5)

    def test_loop_follows_a_plant_hint_changed_after_composing(self):
        from minilink import StateFeedback

        plant = DeclaredPendulum(0.01)
        loop = StateFeedback(np.array([[10.0, 2.0]])) @ plant
        plant.solver_info["smallest_time_constant"] = 0.5

        alone = Simulator(plant, tf=1.0, solver="euler", verbose=False)
        closed = Simulator(loop, tf=1.0, solver="euler", verbose=False)
        self.assertAlmostEqual(closed.dt, 0.05)
        np.testing.assert_array_equal(closed.t, alone.t)

        plant.solver_info["discontinuous_behavior"] = True
        with warnings.catch_warnings():
            warnings.simplefilter("ignore")
            closed = Simulator(loop, tf=1.0, verbose=False)
        self.assertEqual(closed.solver_mode, "euler")

    def test_loop_takes_the_hint_a_block_sets_for_itself(self):
        from minilink import (
            DiagramSystem,
            Saturation,
            StateFeedback,
        )

        plant = DeclaredPendulum(0.5)
        controller = StateFeedback(np.array([[10.0, 2.0]]))

        # a static block that declares a time constant counts like a stateful one
        saturation = Saturation(-1.0, 1.0)
        saturation.solver_info["smallest_time_constant"] = 0.02
        for block in (saturation,):
            with self.subTest(block=block.name):
                loop = DiagramSystem()
                loop.add_subsystem(controller, "controller")
                loop.add_subsystem(block, "actuator")
                loop.add_subsystem(plant, "plant")
                loop.connect("plant", "x", "controller", "x")
                loop.connect("controller", "u", "actuator", "u")
                loop.connect("actuator", "y", "plant", "u")
                sim = Simulator(loop, tf=1.0, solver="euler", verbose=False)
                self.assertAlmostEqual(sim.dt, 0.002)  # 0.02 * AUTO_DT_SCALE

    def test_a_held_signal_selects_rk4_on_a_divisor_of_its_period(self):
        from minilink import WhiteNoise

        cases = [
            # (plant time constant, sample period, discontinuous) -> (solver, dt)
            (None, 0.01, False, "rk4", 0.01 / 10),
            (0.003, 0.01, False, "rk4", 0.01 / 34),
            (0.5, 0.01, False, "rk4", 0.01 / 1),
            (0.5, 0.001, False, "rk4", 0.001 / 1),
            (0.02, 0.01, False, "rk4", 0.01 / 5),
            (None, 0.01, True, "euler", 0.01 / 10),
        ]
        for tau, period, discontinuous, solver, dt in cases:
            with self.subTest(tau=tau, period=period, discontinuous=discontinuous):
                plant = UndeclaredPlant() if tau is None else DeclaredPendulum(tau)
                plant.solver_info["discontinuous_behavior"] = discontinuous
                loop = WhiteNoise(1, sample_period=period) >> plant
                self.assertEqual(loop.solver_info["sample_period"], period)
                with warnings.catch_warnings():
                    warnings.simplefilter("ignore")
                    sim = Simulator(loop, tf=1.0, verbose=False)
                self.assertEqual(sim.solver_mode, solver)
                self.assertAlmostEqual(sim.dt, dt)
                self.assertAlmostEqual(period / sim.dt, round(period / sim.dt))

    def test_a_linear_block_reads_its_time_constant_from_its_eigenvalues(self):
        from minilink import PI, PID, CartPole, Integrator, luenberger
        from minilink.dynamics.abstraction.state_space import LTISystem

        A = np.array([[0.0, 1.0], [-4.0, -1.0]])
        B = np.array([[0.0], [1.0]])
        lti = LTISystem(A, B)
        self.assertAlmostEqual(
            lti.solver_info["smallest_time_constant"],
            1.0 / np.max(np.abs(np.linalg.eigvals(A))),
        )

        # A plain number, written at construction: new matrices do not move it
        lti.params["A"] = 10.0 * A
        self.assertAlmostEqual(
            lti.solver_info["smallest_time_constant"],
            1.0 / np.max(np.abs(np.linalg.eigvals(A))),
        )

        # An observer: the eigenvalues of A − L C
        observer = luenberger(CartPole(), poles=[-20.0, -21.0, -22.0, -23.0])
        self.assertAlmostEqual(observer.solver_info["smallest_time_constant"], 1 / 23)

        # A PID: its derivative filters; a pole at the origin bounds nothing
        self.assertEqual(
            PID(1.0, 1.0, 1.0, tau=0.05).solver_info["smallest_time_constant"], 0.05
        )
        self.assertEqual(PI(1.0, 1.0).solver_info["smallest_time_constant"], np.inf)
        self.assertEqual(Integrator().solver_info["smallest_time_constant"], np.inf)

    def test_a_catalog_plant_declares_its_physics(self):
        from minilink import CartPole, Pendulum, SingleMass

        pendulum = Pendulum()
        m, l, I, g = (pendulum.params[k] for k in ("m", "l", "I", "gravity"))
        self.assertAlmostEqual(
            pendulum.solver_info["smallest_time_constant"],
            np.sqrt((m * l**2 + I) / (m * g * l)),
        )
        cartpole = CartPole()
        self.assertAlmostEqual(
            cartpole.solver_info["smallest_time_constant"], 1 / 4.6455, places=4
        )
        self.assertAlmostEqual(
            SingleMass(mass=1.0, k=4.0).solver_info["smallest_time_constant"], 0.5
        )

        # The number is the plant's as built; new physics take a number written by hand
        tau = pendulum.solver_info["smallest_time_constant"]
        pendulum.params["gravity"] = 4.0 * g
        sim = Simulator(pendulum, tf=1.0, solver="rk4", verbose=False)
        self.assertAlmostEqual(sim.dt, AUTO_DT_SCALE * tau, places=3)
        pendulum.solver_info["smallest_time_constant"] = 0.5 * tau
        sim = Simulator(pendulum, tf=1.0, solver="rk4", verbose=False)
        self.assertAlmostEqual(sim.dt, AUTO_DT_SCALE * 0.5 * tau, places=3)

    def test_a_hold_period_is_never_a_time_constant(self):
        from minilink import WhiteNoise
        from minilink.blocks.sources import NoiseSource
        from minilink.core.distributions import Gaussian

        for source in (
            WhiteNoise(1, sample_period=0.01),
            NoiseSource(Gaussian(np.zeros(1), cov=np.eye(1)), sample_period=0.01),
        ):
            with self.subTest(source=source.name):
                self.assertEqual(source.solver_info["smallest_time_constant"], np.inf)
                loop = source >> DeclaredPendulum(0.5)
                self.assertEqual(loop.solver_info["smallest_time_constant"], 0.5)

    def test_every_hold_period_is_a_whole_number_of_steps(self):
        from minilink import DiagramSystem, WhiteNoise

        loop = DiagramSystem()
        loop.add_subsystem(WhiteNoise(1, sample_period=0.01, seed=1), "torque")
        loop.add_subsystem(WhiteNoise(1, sample_period=0.015, seed=2), "sensor")
        loop.add_subsystem(DeclaredPendulum(0.5), "plant")
        loop.connect("torque", "y", "plant", "u")
        self.assertAlmostEqual(loop.solver_info["sample_period"], 0.005)
        with warnings.catch_warnings():
            warnings.simplefilter("ignore")
            sim = Simulator(loop, tf=1.0, verbose=False)
        self.assertAlmostEqual(sim.dt, 0.005)

    def test_a_system_that_states_no_time_constant_takes_the_default_step(self):
        from minilink import Integrator, Pendulum, StateFeedback
        from minilink.core.system import automatic_step_of
        from minilink.dynamics.catalog.vehicles.steering import HolonomicMobileRobot

        # τ_min = ∞: none stated, alone and with a static block in the loop
        robot = HolonomicMobileRobot()
        self.assertEqual(robot.solver_info["smallest_time_constant"], np.inf)
        self.assertEqual(automatic_step_of(robot.solver_info), DEFAULT_STEP)
        loop = StateFeedback(np.eye(2)) @ robot
        self.assertEqual(loop.solver_info["smallest_time_constant"], np.inf)
        self.assertEqual(automatic_step_of(loop.solver_info), DEFAULT_STEP)

        # A hold period still divides the step
        held = dict(robot.solver_info, sample_period=0.0025)
        self.assertAlmostEqual(automatic_step_of(held), 0.0025 / 3)

        # One block that states a time constant bounds the diagram; none, the default step
        pendulum = Pendulum()
        mixed = Integrator() >> pendulum
        self.assertEqual(
            mixed.solver_info["smallest_time_constant"],
            pendulum.solver_info["smallest_time_constant"],
        )
        undeclared = Integrator() >> UndeclaredPlant()
        self.assertEqual(undeclared.solver_info["smallest_time_constant"], np.inf)
        self.assertEqual(automatic_step_of(undeclared.solver_info), DEFAULT_STEP)

    def test_the_noise_loop_and_the_digital_loop_on_one_plant_share_the_rule(self):
        from minilink import PID, WhiteNoise
        from minilink.core.system import automatic_step_of

        for plant in (UndeclaredPlant(), DeclaredPendulum(0.02)):
            with self.subTest(plant=plant.name):
                period = 0.01
                noise_loop = WhiteNoise(1, sample_period=period) >> plant
                digital = (PID(2.0) % period) @ plant
                with warnings.catch_warnings():
                    warnings.simplefilter("ignore")
                    sim = Simulator(noise_loop, tf=1.0, verbose=False)
                substeps = digital.compile().plan.dense_points
                self.assertAlmostEqual(sim.dt, period / substeps)
                self.assertAlmostEqual(
                    sim.dt,
                    automatic_step_of(dict(plant.solver_info, sample_period=period)),
                )

    def test_a_held_signal_warns_on_a_forced_adaptive_solver_or_a_stray_dt(self):
        from minilink import Pendulum, WhiteNoise

        loop = WhiteNoise(1, sample_period=0.01) >> Pendulum()
        with warnings.catch_warnings(record=True) as caught:
            warnings.simplefilter("always")
            sim = Simulator(loop, tf=1.0, solver="scipy", verbose=False)
        self.assertEqual(sim.solver_mode, "scipy")
        self.assertTrue(any("held over 0.01 s" in str(w.message) for w in caught))

        with warnings.catch_warnings(record=True) as caught:
            warnings.simplefilter("always")
            Simulator(loop, tf=1.0, dt=0.003, solver="rk4", verbose=False)
        self.assertTrue(any("does not divide" in str(w.message) for w in caught))

        with warnings.catch_warnings(record=True) as caught:
            warnings.simplefilter("always")
            Simulator(loop, tf=1.0, dt=0.005, solver="rk4", verbose=False)
        self.assertFalse(any("does not divide" in str(w.message) for w in caught))

        # a loop without a held signal keeps its adaptive default, silently
        with warnings.catch_warnings(record=True) as caught:
            warnings.simplefilter("always")
            sim = Simulator(Pendulum(), tf=1.0, verbose=False)
        self.assertEqual(sim.solver_mode, "scipy")
        self.assertEqual(caught, [])

    def test_explicit_grid_still_wins(self):
        sim = Simulator(StableLinearSystem(), tf=1.0, n_samples=51, verbose=False)
        self.assertEqual(sim.n_samples, 51)
        self.assertFalse(sim.auto_time_grid)

    def test_static_simulator_shares_the_default(self):
        from minilink.blocks.sources import Step
        from minilink.simulation.static_simulator import StaticSimulator
        from minilink.simulation.time_grid import DEFAULT_N_SAMPLES

        sim = StaticSimulator(Step(), tf=10.0, verbose=False)
        self.assertEqual(sim.n_samples, DEFAULT_N_SAMPLES)

    @pytest.mark.optional
    @pytest.mark.jax
    @unittest.skipUnless(_have_jax(), "jax not installed")
    def test_jax_automatic_grid_never_selects_rk4(self):
        from minilink.simulation.time_grid import DEFAULT_N_SAMPLES

        sim = Simulator(StableLinearSystem(), tf=10.0, backend="jax", verbose=False)
        self.assertEqual(sim.solver_mode, "scipy")
        self.assertEqual(sim.n_samples, DEFAULT_N_SAMPLES)


class TestDtTimeGrid(unittest.TestCase):
    """A ``dt`` that divides the horizon gives a grid that ends at ``tf``."""

    def test_dividing_dt_never_steps_past_tf(self):
        from minilink.simulation.time_grid import build_time_grid

        for t0 in (0.0, 0.5):
            for dt in (0.1, 0.05, 0.02, 0.01, 0.001):
                for k in range(1, 201):
                    tf = round(t0 + 0.1 * k, 10)
                    with self.subTest(t0=t0, tf=tf, dt=dt):
                        t, _, n_pts = build_time_grid(t0, tf, dt=dt)
                        self.assertLessEqual(t[-1], tf + 1e-12)
                        self.assertEqual(n_pts, round((tf - t0) / dt) + 1)
                        # Kept samples are the ones the grid always had.
                        today = np.arange(t0, tf + dt, dt)[:n_pts]
                        np.testing.assert_array_equal(t, today)

    def test_simulator_dt_grid_ends_at_tf(self):
        from minilink.blocks.basic import Integrator

        sim = Simulator(Integrator(), tf=1.1, dt=0.1, verbose=False)
        self.assertEqual(sim.n_samples, 12)
        self.assertAlmostEqual(sim.t[-1], 1.1)
        sim = Simulator(Integrator(), tf=0.2, dt=0.1, verbose=False)
        self.assertEqual(sim.n_samples, 3)
        self.assertAlmostEqual(sim.t[-1], 0.2)

    def test_automatic_dt_grid_ends_at_tf(self):
        from minilink.simulation.time_grid import build_time_grid

        t, _, n_pts = build_time_grid(0.0, 1.1, default_dt=0.1)
        self.assertEqual(n_pts, 12)
        self.assertAlmostEqual(t[-1], 1.1)

    def test_non_dividing_dt_shortens_its_last_step_onto_tf(self):
        from minilink.simulation.time_grid import build_time_grid

        t, dt, n_pts = build_time_grid(0.0, 1.0, dt=0.3)
        self.assertEqual(n_pts, 5)
        self.assertAlmostEqual(dt, 0.3)
        np.testing.assert_allclose(t, [0.0, 0.3, 0.6, 0.9, 1.0])
        self.assertEqual(t[-1], 1.0)

        # A dt longer than the run is one step, the run itself
        t, _, n_pts = build_time_grid(0.5, 0.7, dt=0.3)
        np.testing.assert_array_equal(t, [0.5, 0.7])

    def test_a_fixed_step_solver_lands_on_tf_with_a_shorter_last_step(self):
        """ẋ = u with u = 1 from x = 0: every fixed-step method is exact, x(tf) = tf."""
        from minilink.blocks.basic import Integrator

        for solver in ("rk4", "euler"):
            plant = Integrator()
            plant.inputs["u"].nominal_value = np.array([1.0])
            with self.subTest(solver=solver, input="nominal"):
                traj = plant.compute_trajectory(
                    x0=[0.0], tf=1.0, dt=0.3, solver=solver, verbose=False
                )
                np.testing.assert_allclose(traj.t, [0.0, 0.3, 0.6, 0.9, 1.0])
                np.testing.assert_allclose(traj.x[0], traj.t, atol=1e-12)
            with self.subTest(solver=solver, input="forced"):
                traj = plant.compute_trajectory(
                    x0=[0.0], tf=1.0, dt=0.3, solver=solver, u=lambda t: [2.0]
                )
                np.testing.assert_allclose(traj.x[0], 2.0 * traj.t, atol=1e-12)

    def test_a_fixed_step_grid_reads_its_last_step(self):
        from minilink.simulation.solvers.solver import fixed_steps_of

        self.assertEqual(fixed_steps_of(np.array([0.0, 0.3, 0.6, 0.9])), (0.3, 0.3))
        dt, dt_last = fixed_steps_of(np.array([0.0, 0.3, 0.6, 0.9, 1.0]))
        self.assertEqual(dt, 0.3)
        self.assertAlmostEqual(dt_last, 0.1)
        # A step in the middle that differs, or a last one longer than dt: not fixed-step
        self.assertIsNone(fixed_steps_of(np.array([0.0, 0.3, 0.5, 0.8])))
        self.assertIsNone(fixed_steps_of(np.array([0.0, 0.3, 0.6, 1.0])))

    def test_dt_is_any_positive_finite_scalar_and_always_checked(self):
        from minilink.simulation.time_grid import build_time_grid

        # A 0-d array is a scalar
        t, dt, n_pts = build_time_grid(0.0, 1.0, dt=np.array(0.25))
        self.assertEqual((dt, n_pts), (0.25, 5))

        # Anything else is refused with one message, n_steps given or not
        message = "dt must be a positive finite scalar"
        for bad in (np.array([0.1]), "fast", -0.1, np.inf):
            with self.subTest(dt=bad), self.assertRaisesRegex(ValueError, message):
                build_time_grid(0.0, 1.0, dt=bad)
            with self.subTest(dt=bad), self.assertRaisesRegex(ValueError, message):
                build_time_grid(0.0, 1.0, n_samples=11, dt=bad)

        # A count and a step together are refused: the grid has one owner
        with self.assertRaisesRegex(ValueError, "n_samples or dt, not both"):
            build_time_grid(0.0, 1.0, n_samples=11, dt=0.1)


def test_rk4_forced_holds_a_sampled_input_and_reads_a_function_at_its_stages():
    """A sampled input is held over each period; a function of time is read at the RK4 stage times."""
    from minilink import Pendulum

    plant = Pendulum()
    plant.x0 = np.array([0.4, -0.2])
    ev = plant.compile(backend="numpy")
    t = np.linspace(0.0, 1.0, 20)
    dt = t[1] - t[0]
    u = 0.5 * np.sin(2.0 * t)[None, :]

    sampled = plant.compute_trajectory(
        u=u, tf=1.0, n_samples=20, solver="rk4", verbose=False
    )
    held = ev.rollout(plant.x0, u[:, :-1].T, 0.0, dt)
    np.testing.assert_allclose(sampled.x, held.T, rtol=1e-12)

    def u_of_t(tt):
        return np.array([0.5 * np.sin(2.0 * tt)])

    forced = plant.compute_trajectory(
        u=u_of_t, tf=1.0, n_samples=20, solver="rk4", verbose=False
    )
    x = plant.x0
    for k in range(19):
        tk = k * dt
        k1 = ev.f(x, u_of_t(tk), tk)
        k2 = ev.f(x + 0.5 * dt * k1, u_of_t(tk + 0.5 * dt), tk + 0.5 * dt)
        k3 = ev.f(x + 0.5 * dt * k2, u_of_t(tk + 0.5 * dt), tk + 0.5 * dt)
        k4 = ev.f(x + dt * k3, u_of_t(tk + dt), tk + dt)
        x = x + dt / 6.0 * (k1 + 2.0 * k2 + 2.0 * k3 + k4)
    np.testing.assert_allclose(forced.x[:, -1], x, rtol=1e-12)


@pytest.mark.parametrize("backend", ["numpy", "jax"])
def test_rk4_on_a_held_noise_converges_as_the_step_shrinks(backend):
    """A held sample read at each RK4 stage time: first order at its switches, tightened by a finer ``dt``."""
    if backend == "jax":
        pytest.importorskip("jax")
    from minilink import WhiteNoise
    from minilink.dynamics.abstraction.state_space import LTISystem

    period = 0.01
    A = np.array([[0.0, 1.0], [-25.0, -2.0]])
    B = np.array([[0.0], [1.0]])

    def final_state(dt):
        loop = WhiteNoise(1, psd=1.0, sample_period=period, seed=3) >> LTISystem(
            A, B, np.eye(2), np.zeros((2, 1))
        )
        traj = loop.compute_trajectory(
            tf=1.0, dt=dt, solver="rk4", backend=backend, verbose=False
        )
        return traj.x[:, -1]

    reference = final_state(period / 60)
    errors = [
        np.linalg.norm(final_state(dt) - reference) for dt in (period, period / 3)
    ]

    # A third of the step, an error about 3 times smaller: first order at the switches
    assert errors[0] / errors[1] > 2.0


def test_every_solver_holds_a_sampled_input_and_reads_a_function_where_it_evaluates_f():
    """One input rule: ẋ = u on an integrator, the same held samples and the same u(t) on every solver."""
    from minilink.core.system import DynamicSystem

    class Integrator(DynamicSystem):
        def __init__(self):
            super().__init__(state_dim=1, input_dim=1, output_dim=1)

        def f(self, x, u, t=0.0, params=None):
            return np.array([u[0]])

    plant = Integrator()
    t = np.linspace(0.0, 1.0, 11)
    dt = t[1] - t[0]
    u_samples = np.array([[0.0, 1.0, 0.0, 1.0, 0.0, 1.0, 0.0, 1.0, 0.0, 1.0, 0.0]])

    # Each sample held over its period: x(tf) = Σ u_k Δt, on every solver
    for solver in ("rk4", "euler", "euler", "scipy"):
        run = plant.compute_trajectory(u=u_samples, tf=1.0, n_samples=11, solver=solver)
        np.testing.assert_allclose(run.x[0, -1], 5.0 * dt, rtol=1e-6)
        np.testing.assert_allclose(run.u, u_samples)

    # A function of time read where the method evaluates f: x(tf) = ∫ t dt = tf² / 2
    for solver in ("rk4", "scipy"):
        run = plant.compute_trajectory(
            u=lambda tt: np.array([tt]), tf=1.0, n_samples=11, solver=solver
        )
        np.testing.assert_allclose(run.x[0, -1], 0.5, rtol=1e-6)
    # Euler reads it at the grid times, the held sample: the left Riemann sum
    run = plant.compute_trajectory(
        u=lambda tt: np.array([tt]), tf=1.0, n_samples=11, solver="euler"
    )
    np.testing.assert_allclose(run.x[0, -1], dt * np.sum(t[:-1]), rtol=1e-9)


# --- a diagram run records the plant's input by default ---


def _pid_pendulum():
    from minilink import PID, Pendulum

    loop = PID(Kp=10.0, Kd=1.0) @ Pendulum()
    loop.x0 = np.array([0.0, 0.0, 0.4, 0.0])
    return loop


@pytest.mark.parametrize(
    "run",
    [
        {},
        {"solver": "rk4", "n_samples": 201},
        {"solver": "euler", "n_samples": 201},
        {"solver": "euler"},
        pytest.param(
            {"solver": "rk4", "n_samples": 201, "backend": "jax"},
            marks=pytest.mark.jax,
        ),
    ],
)
def test_a_diagram_run_records_the_plants_input_from_the_run_itself(run):
    loop = _pid_pendulum()
    traj = loop.compute_trajectory(tf=1.0, **run)
    bare = loop.compute_trajectory(tf=1.0, record=None, **run)

    # The plant's complete run by default; the unrecorded run's states, bit for bit
    np.testing.assert_array_equal(traj.x, bare.x)
    assert traj.of("plant").u.shape == (1, traj.n_samples)
    expected = loop.reconstruct_internal_signals(bare, ports=("plant:u",))
    np.testing.assert_allclose(
        traj.signal("plant:u"), expected.signal("plant:u"), atol=1e-12
    )

    # record=None keeps nothing, the plant's role still names its state slice
    assert bare.signal_names == ("x", "u")
    assert bare.roles["plant"]["u"] is None


def test_a_linear_system_built_from_a_traced_matrix_states_no_time_constant():
    jax = pytest.importorskip("jax")
    import jax.numpy as jnp

    from minilink.dynamics.abstraction.state_space import LTISystem, StateSpaceSystem

    B = jnp.array([[0.0], [1.0]])

    def acceleration(k):
        sys = LTISystem(jnp.array([[0.0, 1.0], [-k, -0.5]]), B)
        return sys.f(jnp.array([1.0, 0.0]), jnp.zeros(1))[1]

    # ẍ = −k x − 0.5 ẋ at x = 1: d/dk = −1, through the constructor
    assert float(jax.grad(acceleration)(2.0)) == pytest.approx(-1.0)

    # A subclass writes its own hint, once its parameters are set
    class Oscillator(StateSpaceSystem):
        def __init__(self):
            super().__init__(state_dim=2, input_dim=1, output_dim=2)
            self.params = {"k": 400.0}
            self.solver_info["smallest_time_constant"] = self.time_constant()

        def A(self, t=0.0, params=None):
            params = self.params if params is None else params
            return np.array([[0.0, 1.0], [-params["k"], 0.0]])

        def B(self, t=0.0, params=None):
            return np.array([[0.0], [1.0]])

    assert Oscillator().solver_info["smallest_time_constant"] == pytest.approx(0.05)


def test_record_names_all_and_the_refusals():
    loop = _pid_pendulum()
    every = loop.compute_trajectory(tf=0.5, record="all")
    for sys_id, block in loop.subsystems.items():
        for port_id in block.outputs:
            assert every.has_signal(f"{sys_id}:{port_id}")
    assert every.signal_names.count("plant:u") == 1
    default = loop.compute_trajectory(tf=0.5)
    np.testing.assert_array_equal(every.of("plant").u, default.of("plant").u)
    named = loop.compute_trajectory(tf=0.5, record=("controller:u",))
    assert named.signal_names == ("x", "u", "controller:u")
    as_array = loop.compute_trajectory(
        tf=0.5, record=np.array(["controller:u", "plant:u"])
    )
    assert as_array.has_signal("controller:u") and as_array.has_signal("plant:u")

    with pytest.raises(ValueError, match="a sequence of names"):
        loop.compute_trajectory(tf=0.5, record="controller:u")
    with pytest.raises(TypeError, match="leaf"):
        loop.subsystems["plant"].compute_trajectory(tf=0.5, record=("plant:u",))
    assert loop.subsystems["plant"].compute_trajectory(tf=0.5).signal_names == (
        "x",
        "u",
    )


def test_a_held_simulator_records_on_the_numbers_the_run_was_made_with():
    from minilink import Simulator

    loop = _pid_pendulum()
    for solver in ("scipy", "rk4"):
        sim = Simulator(loop, tf=1.0, n_samples=201, solver=solver)
        tree = sim.params
        tree["controller"]["Kp"] = np.array([2.0])
        run = sim.solve(params=tree, record=("plant:u",))

        # The reader at the run's tree agrees; at the blocks' own numbers it would not
        expected = loop.reconstruct_internal_signals(run, ("plant:u",), params=tree)
        stale = loop.reconstruct_internal_signals(run, ("plant:u",))
        np.testing.assert_allclose(
            run.signal("plant:u"), expected.signal("plant:u"), atol=1e-12
        )
        assert not np.allclose(run.signal("plant:u"), stale.signal("plant:u"))


def test_the_stiff_preset_tightens_only_the_method_and_takes_the_jacobian_on_both_backends():
    """scipy_stiff is Radau at scipy's tolerances, with ∂f/∂x from the evaluator on NumPy and JAX alike."""
    from minilink.simulation.simulator import SOLVER_PRESETS
    from minilink.simulation.solvers.scipy_ivp import nominal_jacobian_of

    smooth = SOLVER_PRESETS["scipy"][1]
    stiff = SOLVER_PRESETS["scipy_stiff"][1]
    assert stiff["method"] == "Radau"
    assert (stiff["rtol"], stiff["atol"]) == (smooth["rtol"], smooth["atol"])

    runs = {}
    backends = ("numpy", "jax") if _have_jax() else ("numpy",)
    for backend in backends:
        plant = Pendulum()
        plant.x0[0] = 1.0
        sim = Simulator(plant, tf=2.0, solver="scipy_stiff", backend=backend)
        jacobian = "minilink.simulation.solvers.scipy_ivp.nominal_jacobian_of"
        with patch(jacobian, wraps=nominal_jacobian_of) as supplied:
            runs[backend] = sim.solve().x
        supplied.assert_called_once()

    # The two Jacobians (central differences, forward mode) give one trajectory
    if len(runs) == 2:
        np.testing.assert_allclose(runs["numpy"], runs["jax"], atol=1e-9)

    # At scipy's tolerances, the stiff run meets the default one
    plant = Pendulum()
    plant.x0[0] = 1.0
    smooth_run = Simulator(plant, tf=2.0, solver="scipy").solve().x
    np.testing.assert_allclose(runs["numpy"], smooth_run, atol=1e-3)


from minilink.planning.trajectory_optimization.transcription import (  # noqa: E402
    fixed_grid_t,
)

SAMPLE_AND_STEP_COUNTS = {
    # A horizon verb: n_samples points on [t0, tf], endpoints included
    "Simulator": lambda N: Simulator(Integrator(), tf=1.0, n_samples=N).solve().t.size,
    "compute_trajectory": lambda N: (
        Integrator().compute_trajectory(tf=1.0, n_samples=N).t.size
    ),
    "static compute_trajectory": lambda N: (
        Gain(K=2.0, dim=1).compute_trajectory(tf=1.0, n_samples=N).t.size
    ),
    # A run of periods: n_steps transitions, n_steps + 1 samples
    "transcription knots": lambda N: fixed_grid_t(1.0, N).size - 1,
    "rollout": lambda N: (
        Integrator().compile().rollout(np.zeros(1), None, 0.0, 0.01, n_steps=N).shape[0]
        - 1
    ),
    "compute_rollout": lambda N: (
        Integrator().discretize(0.01).compute_rollout(N).t.size - 1
    ),
}


@pytest.mark.parametrize("verb", sorted(SAMPLE_AND_STEP_COUNTS))
def test_n_samples_counts_points_on_a_horizon_and_n_steps_transitions_on_a_run(verb):
    """One rule (RULES 2.7): n_samples is the grid's points on a horizon verb, n_steps the transitions on a stepping verb."""
    assert SAMPLE_AND_STEP_COUNTS[verb](7) == 7


def test_rollout_batch_counts_transitions_like_rollout():
    """rollout_batch(n_steps=N) gives N + 1 samples per member, as rollout does."""
    pytest.importorskip("jax")
    ev = Pendulum().compile(backend="jax")
    xs = ev.rollout_batch(np.zeros((3, 2)), dt=0.01, n_steps=7)
    assert xs.shape == (3, 8, 2)


def test_a_static_leaf_samples_its_grid_in_one_jax_call():
    """On JAX the static grid is one vmapped call, sampling what the NumPy loop samples."""
    pytest.importorskip("jax")
    from minilink.blocks.sources import Sine

    blocks = {
        "gain": lambda: Gain(K=np.array([[2.0, 0.0], [1.0, -1.0]])),
        "step": lambda: Step(np.array([1.0]), np.array([0.0]), 0.5),
        "sine": lambda: Sine(amplitude=[1.0, 2.0], omega=[3.0, 5.0]),
    }
    for name, make in blocks.items():
        runs = {}
        for backend in ("numpy", "jax"):
            block = make()
            sim = StaticSimulator(block, tf=1.0, n_samples=101, backend=backend)
            u = (lambda t: np.array([t, 1.0 - t])) if block.m else None
            runs[backend] = sim.solve(u=u)
            if backend == "jax":
                # The grid's map is compiled once, then reused by every solve
                assert "outputs_on_grid" in sim.evaluator.compiled_forms
        numpy_run, jax_run = runs["numpy"], runs["jax"]
        assert list(jax_run.signals) == list(numpy_run.signals), name
        for key in numpy_run.signals:
            np.testing.assert_allclose(
                jax_run.signals[key], numpy_run.signals[key], atol=1e-12, err_msg=name
            )


def test_a_simulators_solver_options_are_its_own_copy_of_the_preset():
    from minilink import Pendulum
    from minilink.simulation.simulator import Simulator

    edited = Simulator(Pendulum(), tf=0.1, solver="scipy_stiff")
    edited.solver_backend_options.update(rtol=1e-10, atol=1e-10)
    fresh = Simulator(Pendulum(), tf=0.1, solver="scipy_stiff")

    assert (
        fresh.solver_backend_options["rtol"],
        fresh.solver_backend_options["atol"],
    ) == (1e-4, 1e-7)


def test_a_sampled_input_off_the_runs_grid_names_the_grids_keywords():
    from minilink import Pendulum

    plant = Pendulum()
    with pytest.raises(ValueError, match=r"got \(1, 7\).*n_samples=7"):
        plant.compute_trajectory(tf=1.0, u=np.ones((1, 7)))
    traj = plant.compute_trajectory(tf=1.0, u=np.ones((1, 7)), n_samples=7)
    assert traj.u.shape == (1, 7)
    with pytest.raises(ValueError, match=r"got \(2, 7\)$"):
        plant.compute_trajectory(tf=1.0, u=np.ones((2, 7)))


def test_a_sampled_loop_announces_an_end_off_its_ticks():
    """A loop on a clock stops on a tick: a tf between two ticks warns with the end it reaches (the maintainer, 2026-11-11)."""
    import warnings

    from minilink import PID, Pendulum

    loop = (PID(Kp=5.0, Kd=1.0) % 0.1) @ Pendulum()

    with pytest.warns(UserWarning, match="ends at 1 s"):
        traj = loop.compute_trajectory(tf=1.05)
    assert traj.t[-1] == pytest.approx(1.0)

    # A tf on a tick is silent
    with warnings.catch_warnings():
        warnings.simplefilter("error")
        loop.compute_trajectory(tf=1.0)


@pytest.mark.jax
def test_the_solver_is_never_picked_from_the_point_count():
    """An explicit long grid integrates the same on JAX and on NumPy."""
    from minilink import Pendulum

    plant = Pendulum()
    plant.x0 = np.array([1.0, 0.0])
    traj_n = plant.compute_trajectory(5.0, n_samples=20001)
    traj_j = plant.compute_trajectory(5.0, n_samples=20001, backend="jax")

    assert traj_n.t.shape == traj_j.t.shape
    np.testing.assert_allclose(traj_j.x[:, -1], traj_n.x[:, -1], rtol=0.0, atol=1e-6)
