"""Systems, their ports, the operators and the shortcuts."""

from __future__ import annotations

import inspect
import unittest
import warnings
from unittest import mock

import numpy as np
import pytest

import minilink.blocks as blocks
import minilink.catalog as catalog
import minilink.control as control
from minilink import (
    PID,
    Impedance,
    LTISystem,
    Pendulum,
    PlanningProblem,
    QuadraticCost,
)
from minilink.blocks.basic import Integrator
from minilink.blocks.nonlinear import Saturation
from minilink.blocks.routing import Gain
from minilink.blocks.sources import Step, WhiteNoise
from minilink.blocks.step import UnitDelay
from minilink.control.siso import P
from minilink.core.closed_loop import closed_loop
from minilink.core.inspect import latex_inspect
from minilink.core.kinematics import pose
from minilink.core.system import System
from minilink.core.trajectory import Trajectory
from minilink.dynamics.catalog.manipulators.arms import TwoLinkManipulator
from minilink.planning import LQRPlanner


class TestDiagramCompositionShortcuts(unittest.TestCase):
    def test_series_into_closed_loop_without_free_boundary_input_fails(self):
        diagram = Step(final_value=[1.0], step_time=0.0) >> Impedance() @ Pendulum()
        with self.assertRaisesRegex(ValueError, "no free input port"):
            WhiteNoise() >> diagram
        self.assertEqual(diagram.connections["plant"]["u"], ("controller", "u"))

    def test_autowire_connects_unique_matches_without_overwrites(self):
        diagram = (
            Step(final_value=[1.0], port="r") + P(ports="reference") + Integrator()
        ).autowire(strict=True)
        self.assertEqual(diagram.connections["P"]["r"], ("Step", "r"))
        self.assertEqual(diagram.connections["P"]["y"], ("Integrator", "y"))
        self.assertEqual(diagram.connections["Integrator"]["u"], ("P", "u"))
        with self.assertRaisesRegex(ValueError, "already connected to P:u"):
            diagram.connect("Step", "r", "Integrator", "u")
        self.assertEqual(diagram.disconnect("Integrator", "u"), ("P", "u"))
        diagram.connect("Step", "r", "Integrator", "u")
        diagram.autowire(strict=True)
        self.assertEqual(diagram.connections["Integrator"]["u"], ("Step", "r"))

    def test_autowire_reads_names_only(self):
        with self.assertWarnsRegex(UserWarning, "no output named 'r'"):
            diagram = (Step(final_value=[1.0]) + Impedance() + Pendulum()).autowire()
        self.assertIsNone(diagram.connections["Impedance"]["r"])
        self.assertEqual(diagram.connections["Impedance"]["y"], ("Pendulum", "y"))
        with self.assertRaisesRegex(ValueError, "no output named 'r'"):
            (Step(final_value=[1.0]) + Impedance() + Pendulum()).autowire(strict=True)

    def test_autowire_strict_refuses_ambiguous_matches(self):
        diagram = (
            Step(final_value=[1.0], port="r")
            + P(ports="reference")
            + P(ports="reference")
            + Integrator()
        )
        with self.assertRaisesRegex(
            ValueError, "Ambiguous autowire target Integrator:u"
        ):
            diagram.autowire(strict=True)
        self.assertEqual(diagram.connections["P"]["y"], None)
        self.assertEqual(diagram.connections["P2"]["y"], None)
        self.assertEqual(diagram.connections["Integrator"]["u"], None)

    def test_rename_ports_refuses_a_silent_mistake(self):
        with self.assertRaisesRegex(ValueError, "has no port 'z'"):
            Integrator().rename_ports(z="u")
        with self.assertRaisesRegex(ValueError, "already a port"):
            P(ports="reference").rename_ports(r="y")
        with self.assertRaisesRegex(ValueError, "same name"):
            P(ports="reference").rename_ports(r="e", y="e")
        with self.assertRaisesRegex(ValueError, "is a diagram"):
            (Integrator() >> Integrator()).rename_ports(u="w")
        swapped = P(ports="reference").rename_ports(r="y", y="r")
        self.assertEqual(list(swapped.inputs), ["y", "r"])

    def test_expose_names_the_edge_of_a_box(self):
        from minilink import StateFeedback

        K = np.array([[10.0, 2.0]])
        box = (StateFeedback(K) + Saturation()).autowire()
        box.expose("x", "r", "y")
        self.assertEqual(list(box.inputs), ["x", "r"])
        self.assertEqual(list(box.outputs), ["y"])
        self.assertEqual(box.connections["StateFeedback"]["x"], ("input", "x"))
        self.assertEqual(box.connections["StateFeedback"]["r"], ("input", "r"))
        self.assertEqual(box.connections["Saturation"]["u"], ("StateFeedback", "u"))
        self.assertEqual(box.connections["output"]["y"], ("Saturation", "y"))

        fan_in = (Integrator() + Integrator()).expose("u")
        self.assertEqual(fan_in.connections["Integrator2"]["u"], ("input", "u"))
        chain = (Integrator() >> Integrator()).expose("x")  # the box's own state
        np.testing.assert_allclose(
            chain.outputs["x"].compute(np.array([1.0, 2.0]), np.zeros(1), 0.0, None),
            [1.0, 2.0],
        )
        with self.assertRaisesRegex(ValueError, "output of several blocks"):
            (Integrator() + Integrator()).expose("y")
        with self.assertRaisesRegex(ValueError, "neither an open input nor an output"):
            Integrator().__add__(Integrator()).expose("bogus")

    def test_a_mechanical_plant_closes_on_its_state_y(self):
        plant = TwoLinkManipulator()
        self.assertFalse({"q", "dq"} & set(plant.outputs))  # y is [q; dq]
        diagram = closed_loop(Impedance(dim=2), plant)
        self.assertEqual(list(diagram.subsystems), ["controller", "plant"])
        self.assertEqual(diagram.connections["controller"]["y"], ("plant", "y"))
        with self.assertRaisesRegex(ValueError, "declares measurement 'y' dim 2"):
            closed_loop(Impedance(dim=1), plant)


def test_signal_dim_is_a_whole_nonnegative_number():
    from minilink.core.signals import infer_signal_dim

    assert infer_signal_dim("r", dim=2) == 2
    assert infer_signal_dim("r", dim=2.0) == 2
    assert infer_signal_dim("r", dim=np.int64(3)) == 3
    assert infer_signal_dim("r", dim=0) == 0
    for dim, message in (
        (True, "whole number"),
        (np.bool_(False), "whole number"),
        (2.5, "whole number"),
        (-1, "nonnegative"),
        (-2.0, "nonnegative"),
    ):
        with pytest.raises(ValueError, match=message):
            infer_signal_dim("r", dim=dim)


# A diagram's h is its y port, on every kind of diagram


def flow_loop():
    return PID(Kp=1.0) @ Pendulum()


def series_chain():
    return Pendulum() >> Gain(2.0, dim=2)


def sampled_loop():
    return (PID(Kp=1.0) % 0.01) @ Pendulum()


def step_chain():
    return UnitDelay(dim=1) >> UnitDelay(dim=1)


@pytest.mark.parametrize(
    "build",
    [flow_loop, series_chain, sampled_loop, step_chain],
    ids=lambda b: b.__name__,
)
def test_a_diagram_h_is_its_output_port(build):
    diagram = build()
    x = 0.1 * np.arange(1, diagram.n + 1)
    u = np.zeros(diagram.m)
    y = diagram.compile().outputs(x, u, 0)["y"]
    np.testing.assert_allclose(diagram.h(x, u, 0), y)
    np.testing.assert_allclose(diagram.outputs["y"].compute(x, u, 0), y)


def test_a_trajectory_reads_one_channel_at_a_time_linearly_between_its_samples():

    traj = Trajectory(
        t=np.array([0.0, 1.0, 2.0]),
        x=np.array([[0.0, 2.0, 4.0], [1.0, 1.0, 1.0]]),
        u=np.array([[0.0, 10.0, 20.0]]),
        signals={"plant:u": np.array([[0.0, -1.0, -2.0]])},
    )

    # Linear between the samples, the state by default, any channel by name
    np.testing.assert_allclose(traj.at(0.5), [1.0, 1.0])
    np.testing.assert_allclose(traj.at(1.5, "u"), [15.0])
    np.testing.assert_allclose(traj.at(1.25, "plant:u"), [-1.25])

    # Held outside the samples
    np.testing.assert_allclose(traj.at(-1.0), [0.0, 1.0])
    np.testing.assert_allclose(traj.at(5.0, "u"), [20.0])


# The blocks whose constructors need arguments, built once each
BUILT = {
    "Gain": lambda: blocks.Gain([[2.0, 0.0], [0.0, 3.0]]),
    "MLP": lambda: blocks.MLP(2, 3, hidden=(4,)),
    "TransferFunction": lambda: blocks.TransferFunction([1.0], [1.0, 2.0]),
    "Lead": lambda: blocks.Lead(),
    "StateFeedback": lambda: control.StateFeedback(np.array([[1.0, 2.0]])),
}


def systems():
    """Every block and catalog plant that builds without arguments, and the ones of :data:`BUILT`."""
    found = {}
    for module in (catalog, blocks, control):
        for name in module.__all__:
            cls = getattr(module, name)
            if not (inspect.isclass(cls) and issubclass(cls, System)):
                continue
            build = BUILT.get(name, cls)
            try:
                with warnings.catch_warnings():
                    warnings.simplefilter("ignore")
                    found[name] = build()
            except TypeError:
                continue

    return found


SYSTEMS = systems()


@pytest.mark.parametrize("name", sorted(SYSTEMS))
def test_h_is_the_y_port_and_empty_without_one(name):
    sys = SYSTEMS[name]
    rng = np.random.default_rng(0)
    x = rng.normal(size=sys.n)
    u = rng.normal(size=sys.m)

    y = np.asarray(sys.h(x, u, 0.3))

    if "y" not in sys.outputs:
        assert y.size == 0
        return
    y_port = np.asarray(sys.outputs["y"].compute(x, u, 0.3))
    assert y.shape == y_port.shape
    np.testing.assert_allclose(y, y_port, rtol=1e-12, atol=1e-12)


LINEAR_PLOTS = {
    "plot_bode": "minilink.analysis.frequency.plot_bode",
    "plot_root_locus": "minilink.analysis.frequency.plot_root_locus",
    "plot_pzmap": "minilink.analysis.frequency.plot_pzmap",
    "plot_nyquist": "minilink.analysis.frequency.plot_nyquist",
    "plot_step_response": "minilink.analysis.time_response.plot_step_response",
}


class TestSystemShortcuts(unittest.TestCase):
    def test_a_sampled_loop_has_the_linear_plots_of_a_continuous_one(self):
        loop = (PID(Kp=20.0, Ki=5.0, Kd=4.0) % 0.05) @ Pendulum()
        for name, function in LINEAR_PLOTS.items():
            with self.subTest(name), mock.patch(function) as recorder:
                getattr(loop, name)(show=False)
                self.assertIs(recorder.call_args.args[0], loop)

    def test_a_step_systems_linear_model_is_in_z_and_its_transfer_function_refused(
        self,
    ):
        from minilink.analysis import discretize, linearize, transfer_function
        from minilink.dynamics import LinearizedStepSystem

        stepped = discretize(Pendulum(), 0.1)
        lin = stepped.linearize()
        self.assertIsInstance(lin, LinearizedStepSystem)
        np.testing.assert_array_equal(lin.A(), linearize(stepped).A())

        # A transfer function is continuous
        for refused in (stepped, lin, Pendulum() % 0.1):
            with self.assertRaisesRegex(TypeError, "a transfer function is continuous"):
                transfer_function(refused)
        with self.assertRaisesRegex(TypeError, r"then `% dt`"):
            stepped.transfer_function()

    def test_the_nyquist_diagram_is_drawn_from_the_plant(self):
        import matplotlib

        matplotlib.use("Agg")
        result = Pendulum().plot_nyquist(show=False)
        self.assertIs(result.axes.figure, result.figure)


class TestSystemRolloutBatch:
    """System.compute_rollout_batch and the compiled rollout_batch: the same runs on NumPy and JAX."""

    def test_numpy_rollout_batch_with_batched_params_and_inputs(self):
        plant = Pendulum()
        lengths = np.array([0.5, 1.0, 2.0])
        starts = np.tile([1.0, 0.0], (3, 1))
        params = dict(plant.params, l=lengths)
        u_shared = np.full((10, 1), 0.5)

        t, xs = plant.compute_rollout_batch(
            starts,
            u=u_shared,
            dt=0.05,
            n_steps=10,
            params=params,
            solver="euler",
            backend="numpy",
        )

        assert t.shape == (11,)
        assert xs.shape == (3, 11, 2)
        # Shorter pendulum accelerates faster under gravity
        assert abs(xs[0, -1, 0] - xs[2, -1, 0]) > 1e-2

        # Per-member inputs (B, N, m)
        u_batch = np.zeros((3, 10, 1))
        u_batch[1, :, 0] = 2.0
        _, xs_u = plant.compute_rollout_batch(
            starts, u=u_batch, dt=0.05, n_steps=10, backend="numpy"
        )
        assert not np.allclose(xs_u[0], xs_u[1])

    def test_rollout_batch_validation(self):
        plant = Pendulum()
        starts = np.zeros((2, 2))
        with pytest.raises(ValueError, match="not both"):
            plant.compute_rollout_batch(
                starts, tf=1.0, n_steps=10, dt=0.1, backend="numpy"
            )
        with pytest.raises(ValueError, match="positive"):
            plant.compute_rollout_batch(starts, tf=1.0, dt=0.0, backend="numpy")
        with pytest.raises(ValueError, match="shape"):
            plant.compute_rollout_batch(
                np.zeros((2, 5)), tf=1.0, dt=0.1, backend="numpy"
            )

    def test_a_family_of_the_wrong_size_is_refused_on_numpy(self):
        plant = Pendulum()
        starts = np.zeros((3, 2))
        lengths = np.array([0.5, 1.0, 1.5, 2.0])

        with pytest.raises(ValueError, match="leading axis 4; the batch has 3"):
            plant.compute_rollout_batch(
                starts,
                n_steps=5,
                dt=0.05,
                params=dict(plant.params, l=lengths),
                backend="numpy",
            )


def test_a_pose_yaws_then_pitches_then_rolls():
    # Roll 90° then yaw 90°: the body's y goes to z, then stays; its x goes to y
    T = pose(np.zeros(3), np.array([np.pi / 2, 0.0, np.pi / 2]))
    np.testing.assert_allclose(T[:3, 0], [0.0, 1.0, 0.0], atol=1e-15)
    np.testing.assert_allclose(T[:3, 1], [0.0, 0.0, 1.0], atol=1e-15)


def test_a_problem_its_plan_and_its_report_print(capsys):
    plant = Pendulum()
    cost = QuadraticCost.from_system(plant)
    problem = PlanningProblem(plant, x0=[0.1, 0.0], horizon=1.0, cost=cost)
    solution = LQRPlanner(problem).solve(verbose=True)
    traj = plant.compute_trajectory(tf=1.0, dt=0.1, verbose=True)
    assert capsys.readouterr().out
    assert str(problem) and str(solution) and str(traj)
    assert str(problem.compare(LQR=solution, dt=0.1))
    assert latex_inspect(LTISystem([[0.0]], [[1.0]])) and latex_inspect(cost)


def test_the_later_sample_holds_at_a_repeated_time():
    traj = Trajectory(
        t=[0.0, 1.0, 1.0, 2.0], x=[[0.0, 1.0, 5.0, 6.0]], u=np.zeros((1, 4))
    )
    np.testing.assert_allclose(traj.at(1.0), [5.0])
