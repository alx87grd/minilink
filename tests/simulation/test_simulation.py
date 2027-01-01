"""The simulator: solvers, grids, events, records."""

import time
import unittest
import warnings
from types import SimpleNamespace
from unittest.mock import patch

import numpy as np
import pytest

from minilink import PID, Gain, Integrator, LTISystem, Pendulum
from minilink.blocks.sources import Step
from minilink.control import StateFeedback
from minilink.control.modelbased import SlidingMode
from minilink.core.backends import array_module
from minilink.core.closed_loop import closed_loop
from minilink.core.discrete.step_diagram import StepDiagramSystem
from minilink.core.discrete.step_system import StepSystem
from minilink.core.system import AUTO_DT_SCALE, DynamicSystem
from minilink.planning.trajectory_optimization.transcription import (
    fixed_grid_t,
)
from minilink.simulation.realtime import (
    CallbackInput,
    CallbackOutput,
    LiveSignalPlotOutput,
    RealtimeSimulator,
)
from minilink.simulation.realtime.steppers import ClockedStepper
from minilink.simulation.simulator import Simulator
from minilink.simulation.static_simulator import StaticSimulator
from minilink.simulation.time_grid import build_time_grid
from tests.helpers import HAS_JAX, Clock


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


class TestNewSimulator(unittest.TestCase):
    def test_invalid_time_grid_arguments_raise_value_error(self):
        sys = StableLinearSystem()
        with self.assertRaises(ValueError):
            Simulator(sys, tf=0.0, n_samples=5, verbose=False)
        with self.assertRaises(ValueError):
            Simulator(sys, tf=1.0, n_samples=1, verbose=False)
        with self.assertRaises(ValueError):
            Simulator(sys, tf=1.0, dt=0.0, verbose=False)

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

    def test_solve_with_u_accepts_constant_vector(self):
        sim = Simulator(
            TwoPortLinearSystem(), tf=0.2, n_samples=3, solver="euler", verbose=False
        )
        traj = sim.solve(u=np.array([3.0, 4.0]))
        np.testing.assert_allclose(traj.u, np.array([[3.0, 3.0, 3.0], [4.0, 4.0, 4.0]]))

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


def _integrate(diagram, *, solver, dt=DT_COARSE, tf=TF):
    return diagram.compute_trajectory(
        tf=tf, dt=dt, solver=solver, show=False, verbose=False
    )


@pytest.mark.filterwarnings("ignore:Discontinuous feedback")
class TestDiscontinuousSolvers(unittest.TestCase):
    def setUp(self):
        self.diagram = _build_smc_diagram()
        self.assertTrue(self.diagram.solver_info["discontinuous_behavior"])

    def test_auto_dt_uses_discontinuous_scale(self):
        sim = Simulator(self.diagram, tf=0.5, verbose=False)
        tau = self.diagram.solver_info["smallest_time_constant"]
        expected_dt = tau * AUTO_DT_SCALE
        self.assertAlmostEqual(sim.t[1] - sim.t[0], expected_dt)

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


class TestRealtimeSimulator(unittest.TestCase):
    def test_auto_compile_backend_prefers_jax_when_available(self):
        rt_sim = RealtimeSimulator(
            StableLinearSystem(),
            frame_dt=0.01,
            renderer=None,
            backend=None,
            max_steps=1,
        )
        if HAS_JAX:
            self.assertEqual(rt_sim.backend, "jax")
        else:
            self.assertEqual(rt_sim.backend, "numpy")
        self.assertEqual(rt_sim.evaluator.backend, rt_sim.backend)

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


class DeclaredPendulum(Pendulum):
    """A pendulum whose time constant is given: ``τ = tau``."""

    def __init__(self, tau):
        super().__init__()
        self.solver_info["smallest_time_constant"] = tau


class TestAutomaticTimeGrid(unittest.TestCase):
    """The solver first, then a grid sized to it: Δt = 0.1 τ_min, dividing every hold period."""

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


class TestDtTimeGrid(unittest.TestCase):
    """A ``dt`` that divides the horizon gives a grid that ends at ``tf``."""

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


def _pid_pendulum():
    from minilink import PID, Pendulum

    loop = PID(Kp=10.0, Kd=1.0) @ Pendulum()
    loop.x0 = np.array([0.0, 0.0, 0.4, 0.0])
    return loop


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


def test_the_stiff_preset_tightens_only_the_method_and_takes_the_jacobian_on_both_backends():
    """scipy_stiff is Radau at scipy's tolerances, with ∂f/∂x from the evaluator on NumPy and JAX alike."""
    from minilink.simulation.simulator import SOLVER_PRESETS
    from minilink.simulation.solvers.scipy_ivp import nominal_jacobian_of

    smooth = SOLVER_PRESETS["scipy"][1]
    stiff = SOLVER_PRESETS["scipy_stiff"][1]
    assert stiff["method"] == "Radau"
    assert (stiff["rtol"], stiff["atol"]) == (smooth["rtol"], smooth["atol"])

    runs = {}
    backends = ("numpy", "jax") if HAS_JAX else ("numpy",)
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
    """A loop on a clock stops on a tick: a tf between two ticks warns with the end it reaches."""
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


class Accumulator(StepSystem):
    def __init__(self):
        super().__init__(state_dim=1, input_dim=1, output_dim=1, y_dependencies=())
        self.x0 = np.zeros(1)

    def step(self, x, u, k=0, params=None):
        return np.array([x[0] + u[0]])

    def h(self, x, u, k=0, params=None):
        return np.array([x[0]])


def pendulum_loop(dt=0.02):
    loop = PID(Kp=20.0, Ki=0.0, Kd=5.0) % dt @ Pendulum()
    loop.inputs["r"].nominal_value = np.array([1.0])
    return loop


def accumulator_diagram():
    diagram = StepDiagramSystem()
    diagram.add_subsystem(Gain(2.0, dim=1), "gain")
    diagram.add_subsystem(Accumulator(), "plant")
    diagram.add_input_port("u")
    diagram.connect("input", "u", "gain", "u")
    diagram.connect("gain", "y", "plant", "u")
    diagram.inputs["u"].nominal_value = np.array([1.0])
    return diagram


def test_a_step_diagram_runs_on_the_period_given():
    diagram = accumulator_diagram()

    traj = RealtimeSimulator(diagram, renderer=None, period=0.001, tf=0.01).run()

    assert np.allclose(traj.x[0], 2.0 * np.arange(11))


def test_game_plays_a_loop_on_a_clock():
    loop = pendulum_loop()

    traj = loop.game(input=CallbackInput(lambda t, x: [0.5]), renderer=None, tf=0.1)

    assert loop.traj is traj
    assert np.all(traj.u == 0.5)


def test_a_long_stall_is_not_played_in_fast_motion(monkeypatch):
    from minilink.simulation.realtime.simulator import MAX_LAG_FRAMES

    simulator = RealtimeSimulator(pendulum_loop(), renderer=None)

    # At t = 100 s, a frame due 10 s ago: the lag kept is the cap's
    monkeypatch.setattr(time, "perf_counter", lambda: 100.0)
    due = simulator.wait_for_next_frame(90.0)
    assert 100.0 - due == pytest.approx(MAX_LAG_FRAMES * 0.02)


def test_another_period_than_the_loops_own_is_refused():
    with pytest.raises(ValueError, match="ticks every 0.02 s"):
        RealtimeSimulator(pendulum_loop(0.02), period=0.01, renderer=None)


@pytest.mark.parametrize(
    "options",
    [{"sim_dt": 0.001}, {"sync": "realtime"}, {"backend": "jax"}],
    ids=lambda options: next(iter(options)),
)
def test_a_continuous_option_is_refused_on_a_clock(options):
    with pytest.raises(ValueError):
        RealtimeSimulator(pendulum_loop(), renderer=None, **options)


def test_a_drawn_run_is_the_same_run(monkeypatch):
    pytest.importorskip("pygame")
    monkeypatch.setenv("SDL_VIDEODRIVER", "dummy")
    loop = pendulum_loop()

    drawn = RealtimeSimulator(loop, renderer="pygame", tf=0.2).run()
    blind = RealtimeSimulator(loop, renderer=None, tf=0.2).run()

    assert np.array_equal(drawn.x, blind.x)


def test_the_live_plot_reads_the_signals_of_the_tick():
    loop = pendulum_loop()
    loop.connect_new_output_port("plant", "y", "angle")
    plot = LiveSignalPlotOutput(
        signals=("x", "controller:u", "angle"), window=None, every=2, show=False
    )

    traj = RealtimeSimulator(loop, output=plot, renderer=None, tf=0.2).run()

    # One sample per frame, each block's output the tick's own
    window = plot.window_trajectory()
    evaluator = loop.compile(backend="numpy")
    command = [
        evaluator.block_input(("plant",), traj.x[:, k], traj.u[:, k], k)
        for k in range(10)
    ]
    assert np.allclose(window.t, traj.t[:-1])
    assert np.allclose(window.signal("controller:u"), np.column_stack(command))
    assert window.signal("angle").shape[1] == 10
    assert plot.handle is not None


@pytest.mark.parametrize("solver", ["scipy", "rk4", "euler"])
def test_a_sampled_input_is_held_from_its_own_sample(solver):
    # ẋ = u held: x_{k+1} = x_k + u_k Δ, the last sample unused
    traj = Integrator().compute_trajectory(
        3.0, u=np.array([[1.0, 2.0, 4.0, 100.0]]), n_samples=4, solver=solver
    )
    np.testing.assert_allclose(traj.x[0], [0.0, 1.0, 3.0, 7.0], atol=1e-6)


@pytest.mark.parametrize("solver", ["scipy", "rk4"])
def test_a_recorded_signal_reads_the_solves_params(solver):
    loop = Integrator() >> Gain([[1.0]])
    gain = list(loop.subsystems)[1]
    loop.x0 = np.array([2.0])
    sim = Simulator(loop, tf=1.0, n_samples=3, solver=solver)
    p = sim.params
    p[gain]["K"] = np.array([[5.0]])
    traj = sim.solve(params=p, record=(f"{gain}:y",))
    np.testing.assert_allclose(traj.signals[f"{gain}:y"], 10.0)


def test_every_tick_of_a_frame_reads_the_loop_again():
    # ẋ = u, u_k = −x_k held 0.1 s: x_{k+1} = 0.9 x_k, three ticks in a frame
    loop = (StateFeedback([[1.0]]) % 0.1) @ LTISystem([[0.0]], [[1.0]])
    stepper = ClockedStepper(loop, frame_dt=0.3, backend="numpy")
    x = np.array([1.0])
    u = np.zeros(loop.m)
    stepper.start(x, u, 0.0)
    stepper.read(x, u, 0.0)
    _, xs = stepper.advance(x, u, 0.0)
    np.testing.assert_allclose(np.ravel(xs), [0.9, 0.81, 0.729])


def test_a_step_that_divides_the_span_adds_no_sample():
    # (0.9 − 0.7) / 0.1 is two steps to a rounding error
    t, _, n = build_time_grid(0.7, 0.9, dt=0.1)
    assert n == 3
    np.testing.assert_allclose(np.diff(t), 0.1)


def test_a_live_loop_run_twice_restarts_its_clock():
    loop = (StateFeedback([[0.0]]) % 0.1) @ Clock()
    sim = RealtimeSimulator(loop, renderer=None, tf=0.5)
    first, second = sim.run(), sim.run()
    assert first.x[0, -1] == pytest.approx(0.125)
    np.testing.assert_allclose(second.x, first.x)
