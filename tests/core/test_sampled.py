"""Step systems and sampled loops."""

import unittest
import warnings

import numpy as np
import pytest

from minilink import (
    PID,
    Gain,
    Integrator,
    LTISystem,
    P,
    Pendulum,
    Sine,
    StepSystem,
)
from minilink.analysis import discretize
from minilink.blocks.step import UnitDelay
from minilink.core.backends import array_module
from minilink.core.compile.compiler import compile
from minilink.core.discrete.sampled_diagram import SampledDiagramSystem
from minilink.core.discrete.step_diagram import StepDiagramSystem
from minilink.core.system import System


class TestStepSystem(unittest.TestCase):
    def test_n_must_be_positive(self):
        with self.assertRaises(ValueError):
            StepSystem(0)


class TestStepDiagram(unittest.TestCase):
    def test_reject_dynamic_subsystem_at_wiring(self):
        diagram = StepDiagramSystem()
        with self.assertRaises(TypeError) as ctx:
            diagram.add_subsystem(Integrator(), "plant")
        self.assertIn("discretize", str(ctx.exception))
        self.assertEqual(diagram.subsystems, {})


class DiscreteAccumulator(StepSystem):
    def __init__(self):
        super().__init__(state_dim=1, input_dim=1, output_dim=1, y_dependencies=())
        self.name = "DiscreteAccumulator"
        self.x0 = np.zeros(1)

    def step(self, x, u, k=0, params=None):
        xp = array_module(x, u)
        x = xp.asarray(x, dtype=float).reshape(1)
        u = xp.asarray(u, dtype=float).reshape(1)
        return xp.array([x[0] + u[0]])

    def h(self, x, u, k=0, params=None):
        xp = array_module(x)
        return xp.asarray(x, dtype=float).reshape(1).copy()


def _build_unity_feedback(K=0.3):
    diagram = StepDiagramSystem()
    ctl = P(K, ports="reference")
    plant = DiscreteAccumulator()
    diagram.add_subsystem(ctl, "controller")
    diagram.add_subsystem(plant, "plant")
    diagram.add_input_port("r")
    diagram.connect("input", "r", "controller", "r")
    diagram.connect("plant", "y", "controller", "y")
    diagram.connect("controller", "u", "plant", "u")
    diagram.connect_new_output_port("plant", "y", "y")
    return diagram


class TestStepDiagramRollout(unittest.TestCase):
    def test_interpreted_step_track_rollout(self):
        diagram = _build_unity_feedback(K=0.4)
        r = 1.0
        n_steps = 10
        x = diagram.x0.copy()
        u_boundary = np.array([r])
        for k in range(n_steps):
            x = diagram.step(x, u_boundary, k=k)
        xs = diagram.compile().rollout(diagram.x0, np.tile(u_boundary, (n_steps, 1)))
        np.testing.assert_allclose(x, xs[-1], rtol=1e-10, atol=1e-10)


class AffineStep(StepSystem):
    def __init__(self):
        super().__init__(state_dim=1, input_dim=1, output_dim=1)
        self.x0 = np.array([0.0])

    def step(self, x, u, k=0, params=None):
        return np.array([x[0] + u[0] + float(k)])

    def h(self, x, u, k=0, params=None):
        return np.array([x[0]])


class TestComputeRollout(unittest.TestCase):
    def test_rollout_sequence_u(self):
        plant = AffineStep()
        ev = compile(plant)
        u_seq = np.array([[1.0, 0.0, 2.0]])  # a column per step, the layout of traj.u
        rollout = plant.compute_rollout(n_steps=3, u=u_seq)
        np.testing.assert_array_equal(rollout.x.T, ev.rollout(plant.x0, u_seq.T))
        np.testing.assert_allclose(rollout.u[0, :3], [1.0, 0.0, 2.0])
        np.testing.assert_allclose(rollout.u[0, 3], 2.0)


class Accumulator_step_diagram_jax(StepSystem):
    def __init__(self):
        super().__init__(state_dim=1, input_dim=1, output_dim=1, y_dependencies=())
        self.x0 = np.zeros(1)

    def step(self, x, u, k=0, params=None):
        xp = array_module(x, u)
        return xp.array([x[0] + u[0]])

    def h(self, x, u, k=0, params=None):
        xp = array_module(x)
        return xp.asarray(x, dtype=float).reshape(1)


@pytest.mark.jax
class TestStepDiagramJax(unittest.TestCase):
    def test_the_default_step_holds_the_state_on_jax(self):
        ev = compile(StepSystem(2, input_dim=1), backend="jax")

        x_next = ev.step(np.array([1.0, 2.0]), np.zeros(1))

        np.testing.assert_allclose(x_next, [1.0, 2.0])


class Counter(StepSystem):
    def __init__(self):
        super().__init__(state_dim=1)
        self.x0 = np.zeros(1)

    def step(self, x, u, k=0, params=None):
        return np.array([x[0] + 1.0])


class TestFacadesRollout(unittest.TestCase):
    def test_plot_rollout_headless(self):
        import matplotlib

        matplotlib.use("Agg")
        plant = Counter()
        rollout = plant.compute_rollout(n_steps=3)
        result = plant.plot_rollout(rollout, show=False)
        self.assertEqual(result.renderer, "matplotlib")
        self.assertEqual(result.axes.get_xlabel(), "Step [k]")


class CountingGain(System):
    """``y = 2 u``, counting its calls."""

    def __init__(self):
        super().__init__()
        self.calls = 0
        self.add_input_port("u", dim=1)
        self.add_output_port("y", dim=1, function=self.h, dependencies=("u",))

    def h(self, x, u, t=0.0, params=None):
        self.calls += 1
        return 2.0 * u


def _counting_loop():
    diagram = StepDiagramSystem()
    diagram.add_subsystem(CountingGain(), "gain")
    diagram.add_subsystem(Accumulator_step_diagram_jax(), "plant")
    diagram.add_input_port("u")
    diagram.connect("input", "u", "gain", "u")
    diagram.connect("gain", "y", "plant", "u")
    diagram.connect_new_output_port("plant", "y", "y")
    return diagram


def test_one_signal_pass_per_tick():
    diagram = _counting_loop()
    ev = compile(diagram)
    gain = diagram.subsystems["gain"]
    gain.calls = 0  # the compile's shape probe read it once

    x_next, outputs = ev.tick(np.array([1.0]), np.array([0.5]))
    assert gain.calls == 1
    np.testing.assert_allclose(x_next, [2.0])
    np.testing.assert_allclose(outputs["y"], [1.0])

    gain.calls = 0
    ev.rollout(diagram.x0, np.ones((7, 1)))
    assert gain.calls == 7


@pytest.mark.jax
def test_a_step_rollout_traces_and_batches():
    pytest.importorskip("jax")
    import jax
    import jax.numpy as jnp

    diagram = StepDiagramSystem()
    diagram.add_subsystem(Gain(0.5, dim=1), "gain")
    diagram.add_subsystem(Accumulator_step_diagram_jax(), "plant")
    diagram.add_input_port("u")
    diagram.connect("input", "u", "gain", "u")
    diagram.connect("gain", "y", "plant", "u")
    ev = compile(diagram, backend="jax")
    us = jnp.linspace(0.0, 1.0, 6)[:, None]

    def J(params, x0):
        xs = ev.rollout(x0, us, params)
        return jnp.sum(xs**2)

    params = ev.params
    grad = jax.grad(J)(params, jnp.array([0.3]))
    key = next(iter(params["gain"]))
    eps = 1e-6
    up = {**params, "gain": {**params["gain"], key: params["gain"][key] + eps}}
    down = {**params, "gain": {**params["gain"], key: params["gain"][key] - eps}}
    central = (J(up, jnp.array([0.3])) - J(down, jnp.array([0.3]))) / (2 * eps)
    np.testing.assert_allclose(np.sum(grad["gain"][key]), central, rtol=1e-6)

    x0s = jnp.array([[0.0], [1.0], [2.0]])
    batch = ev.rollout_batch(x0s, us)
    assert batch.shape == (3, 7, 1)
    for i in range(3):
        np.testing.assert_allclose(batch[i], ev.rollout(x0s[i], us), rtol=1e-12)


class TestRolloutInputsAndDefaultIds(unittest.TestCase):
    """A scalar input on a one-input rollout; ``add_subsystem`` without an id."""

    def test_a_diagram_names_a_subsystem_added_without_an_id(self):
        from minilink import Pendulum
        from minilink.control.siso import PID
        from minilink.core.diagram import DiagramSystem
        from minilink.core.discrete.step_diagram import StepDiagramSystem

        diagram = DiagramSystem()
        ids = [diagram.add_subsystem(Pendulum()) for _ in range(2)]
        ids.append(diagram.add_subsystem(PID(), "controller"))
        self.assertEqual(ids, ["Pendulum", "Pendulum2", "controller"])
        self.assertEqual(list(diagram.subsystems), ids)
        named = Pendulum()
        named.id = "plant"
        self.assertEqual(diagram.add_subsystem(named), "plant")
        with self.assertRaisesRegex(ValueError, "already has a 'plant'"):
            diagram.add_subsystem(named)

        ticks = StepDiagramSystem()
        self.assertEqual(ticks.add_subsystem(UnitDelay()), "UnitDelay")
        self.assertEqual(ticks.add_subsystem(UnitDelay()), "UnitDelay2")
        with self.assertRaisesRegex(TypeError, "cannot join"):
            DiagramSystem().add_subsystem(UnitDelay())


class LowPass(StepSystem):
    """``z_{k+1} = α z_k + (1 − α) u_k``, ``y = z``."""

    def __init__(self, alpha=0.6):
        super().__init__(state_dim=1, input_dim=1, output_dim=1, y_dependencies=())
        self.params = {"alpha": float(alpha)}

    def step(self, x, u, k=0, params=None):
        params = self.params if params is None else params
        xp = array_module(x, u)

        alpha = params["alpha"]

        # z_{k+1} = α z_k + (1 − α) u_k
        z_next = xp.array([alpha * x[0] + (1.0 - alpha) * u[0]])

        return z_next

    def h(self, x, u, k=0, params=None):
        return x


def test_a_continuous_and_a_tick_operand_are_refused_naming_the_clock():
    with pytest.raises(TypeError, match="%"):
        PID(Kp=1.0) @ discretize(Pendulum(), 0.01)
    with pytest.raises(TypeError, match="%"):
        LowPass() @ Integrator()


def test_a_bare_static_block_reads_seconds_in_a_sampled_loop():
    dt = 0.01
    plant = Pendulum()
    pid = PID(Kp=8.0, Ki=1.0, Kd=2.0)
    bare = Sine(amplitude=0.5, omega=2.0) >> (pid % dt) @ plant
    clocked = (Sine(amplitude=0.5, omega=2.0) % dt) >> (pid % dt) @ plant
    np.testing.assert_array_equal(
        bare.compute_rollout(100).x, clocked.compute_rollout(100).x
    )


class FastPendulum(Pendulum):
    """A pendulum whose time constant is given: 5 ms, so a 10 ms period takes 20 plant steps."""

    def __init__(self):
        super().__init__()
        self.solver_info["smallest_time_constant"] = 0.005


def a_digital_pid_on_a_pendulum(dt=0.01):
    plant = FastPendulum()
    plant.x0 = np.array([0.3, 0.0])
    return (PID(Kp=8.0, Ki=1.0, Kd=2.0) % dt) @ plant


def test_a_tick_law_has_no_continuous_time():
    with pytest.raises(TypeError, match="compute_rollout"):
        (LowPass() % 0.01).compute_trajectory(tf=1.0)


def test_a_discretized_plant_runs_on_a_finer_step():
    plant = discretize(Pendulum(), 0.1)
    plant.x0 = np.array([1.0, 0.0])
    run = plant.compute_trajectory(tf=0.5, dt=0.01)
    assert run.t.size == 5 * 10 + 1
    np.testing.assert_array_equal(plant.compute_rollout(5, dt=0.01).x, run.x[:, ::10])


def test_a_block_on_a_clock_reads_seconds_in_its_outputs():
    s = Sine() % 0.1
    ev = s.compile()
    x, u = np.zeros(0), np.zeros(0)
    np.testing.assert_array_equal(ev.outputs(x, u, 3)["y"], s.h(x, u, 3))
    np.testing.assert_allclose(ev.outputs(x, u, 3)["y"], np.sin(0.3))


def test_animating_a_loop_reads_the_recorded_plant_input():
    # A pure MPC solves at each read of its output: the frames must not read it again
    plant = Pendulum()
    plant.x0 = np.array([0.3, 0.0])
    pid = PID(Kp=8.0, Ki=1.0, Kd=2.0)
    loop = (pid % 0.05) @ plant
    run = loop.compute_trajectory(tf=1.0, dt=0.01)
    port = pid.outputs["u"]
    original = port.compute
    calls = []

    def counting(*args, **kwargs):
        calls.append(1)
        return original(*args, **kwargs)

    port.compute = counting
    loop.animate(run, show=False)

    # The run recorded the plant's input: the frames read it, evaluating nothing
    assert len(calls) == 0


# The time table: what each block reads as time on a clock (the night run's step 1)


def box_of(block):
    """A tick diagram holding one block, its output on the edge."""
    box = StepDiagramSystem()
    box.add_subsystem(block, "block")
    box.connect_new_output_port("block", "y", "y")
    return box


def output_at(sampled, k):
    ev = sampled.compile()
    x = np.asarray(sampled.x0, dtype=float)
    u = np.zeros(sampled.m)
    return ev.outputs(x, u, k)["y"]


def test_a_box_nested_in_a_box_is_clocked_block_by_block():
    outer = StepDiagramSystem()
    outer.add_subsystem(box_of(Sine()), "inner")
    outer.connect_new_output_port("inner", "y", "y")
    np.testing.assert_allclose(output_at(outer % 0.1, 3), np.sin(0.3))


def test_a_bare_tick_law_is_refused_where_a_nested_box_would_speed_it_up():
    inner = SampledDiagramSystem()
    inner.add_subsystem(Sine() % 0.1, "sine")
    inner.add_subsystem(LowPass(), "filter")
    inner.connect("sine", "y", "filter", "u")
    inner.connect_new_output_port("filter", "y", "y")
    loop = SampledDiagramSystem()
    loop.add_subsystem(inner, "box")
    loop.add_subsystem(Sine() % 0.05, "fast")
    with pytest.raises(TypeError, match="give it its box's clock"):
        loop.compile()


def test_a_plant_in_a_nested_box_is_integrated_on_the_finer_base_clock():
    def box():
        plant = Pendulum()
        plant.x0 = np.array([0.3, 0.0])
        return (PID(Kp=8.0, Ki=1.0, Kd=2.0) % 0.1) @ plant

    loop = SampledDiagramSystem()
    loop.add_subsystem(box(), "box")
    loop.add_subsystem(Sine() % 0.05, "fast")
    assert loop.sample_period == 0.05
    nested = loop.compute_trajectory(tf=1.0)
    alone = box().compute_trajectory(tf=1.0, dt=nested.t[1] - nested.t[0])
    theta = list(loop.state.labels).index("theta")
    np.testing.assert_allclose(
        nested.x[theta : theta + 2], alone.x[2:4], rtol=1e-9, atol=1e-12
    )


def test_a_lone_step_system_refuses_a_running_cost_and_a_record():
    """The running cost and the record are a loop's: a lone block on a clock says so."""
    ev = discretize(Pendulum(), 0.1).compile()
    x0 = np.zeros(2)

    assert ev.dense_points == ev.rollout_dense(x0, n_steps=1).shape[0] - 1
    with pytest.raises(TypeError, match="a lone step system has no loop"):
        ev.rollout(x0, n_steps=3, running_cost=lambda x, u, t: x @ x)
    with pytest.raises(TypeError, match="record= names the internal signals"):
        ev.rollout_dense(x0, n_steps=3, record=("plant:u",))


def test_the_tick_rollout_records_named_signals_from_the_running_costs_pass():
    plant = Pendulum()
    plant.x0 = np.array([0.3, 0.0])
    loop = (PID(Kp=8.0, Ki=1.0, Kd=2.0) % 0.1) @ plant
    ev = loop.compile()
    x0 = np.asarray(loop.x0, dtype=float)

    def rate(x, u, t):
        return x[0] ** 2 + u[0] ** 2

    xs, C = ev.rollout(x0, n_steps=5, running_cost=rate)
    xs_r, C_r, records = ev.rollout(
        x0, n_steps=5, running_cost=rate, record=("controller:u", "plant:u")
    )
    np.testing.assert_array_equal(xs_r, xs)
    np.testing.assert_array_equal(C_r, C)
    assert records.shape == (6, 2)

    # Each tick's value, the end sample holding the last tick's; the plant reads the law
    u_nominal = np.asarray(loop.u_nominal, dtype=float)
    held = [ev.plant_input(xs[k], u_nominal, k)[0] for k in (0, 1, 2, 3, 4, 4)]
    np.testing.assert_array_equal(records[:, 1], held)
    np.testing.assert_array_equal(records[:, 0], records[:, 1])

    with pytest.raises(ValueError, match="rides the running cost"):
        ev.rollout(x0, n_steps=5, record=("plant:u",))


def test_a_recorded_run_of_no_period_is_refused():
    loop = a_digital_pid_on_a_pendulum()
    with pytest.raises(ValueError, match="at least one period"):
        loop.compute_trajectory(tf=0.0)


def test_a_sampled_data_law_takes_its_period_at_construction():
    from minilink.core.discrete.sampled_system import NativeSampledSystem

    with pytest.raises(TypeError, match="at construction"):
        NativeSampledSystem(state_dim=0)
    law = NativeSampledSystem(state_dim=0, sample_period=0.1)
    with pytest.raises(TypeError, match="never by %"):
        law % 0.2
    with pytest.raises(TypeError, match="already on a clock"):
        discretize(law, 0.1)


def test_a_sampled_data_law_takes_output_dim_and_writes_its_h():
    """output_dim= like its siblings; an h that would read its own output port refused."""
    from minilink.core.discrete.sampled_system import NativeSampledSystem

    class Accumulator(NativeSampledSystem):
        """x_{k+1} = x_k + Δ u_k, y = 2 x: an integrator written in seconds."""

        def __init__(self):
            super().__init__(1, sample_period=0.1, input_dim=1, output_dim=1)

        def update(self, x, u, t, params=None):
            return x + self.sample_period * u

        def h(self, x, u, t=0.0, params=None):
            return 2.0 * x

    law = Accumulator()
    assert law.p == 1 and "y" in law.outputs
    run = law.compute_rollout(3, u=np.ones(1))
    np.testing.assert_allclose(run.x[0], [0.0, 0.1, 0.2, 0.3])
    np.testing.assert_allclose(
        law.outputs["y"].compute(np.array([0.3]), np.ones(1), 0.3), [0.6]
    )

    with pytest.raises(TypeError, match="y would read itself"):
        NativeSampledSystem(1, sample_period=0.1, output_dim=1)


def test_a_plant_wired_by_hand_is_the_loops_plant():
    # The plant is found by its type: a loop wired by hand runs as the one @ builds
    plant = FastPendulum()
    plant.x0 = np.array([0.3, 0.0])
    loop = (PID(Kp=8.0, Ki=1.0, Kd=2.0) % 0.01) @ plant
    by_hand = SampledDiagramSystem()
    for sys_id, block in loop.subsystems.items():
        by_hand.add_subsystem(block, sys_id)
    for port_id, port in loop.inputs.items():
        by_hand.add_input_port(port_id, dim=port.dim)
    for target, sources in loop.connections.items():
        for port_id, source in sources.items():
            if target != "output" and source is not None:
                by_hand.connect(*source, target, port_id)
    by_hand.connect_new_output_port("plant", "y", "y")

    np.testing.assert_array_equal(
        by_hand.compute_trajectory(tf=0.2).x, loop.compute_trajectory(tf=0.2).x
    )
    with pytest.raises(TypeError, match="beside its plant 'plant'"):
        by_hand.add_subsystem(Integrator(), "second")


def test_a_wide_output_held_by_a_slow_clock_is_announced():
    """A block slower than the loop's base tick keeps its outputs as state: a wide one is announced at compile, a narrow one is not."""

    def loop(width):
        loop = SampledDiagramSystem()
        loop.add_subsystem(Gain(np.eye(1)) % 0.01, "fast")
        loop.add_subsystem(Gain(np.ones((width, 1))) % 0.1, "slow")
        return loop

    with pytest.warns(UserWarning, match="holds the output 'y' of 'slow'"):
        loop(1500).compile(backend="numpy")
    with warnings.catch_warnings():
        warnings.simplefilter("error")
        loop(10).compile(backend="numpy")


def test_a_rebuilt_input_reads_the_clocks_origin():
    class Clock(System):  # u = t
        def __init__(self):
            super().__init__(0)
            self.add_input_port("y", dim=1)
            self.add_output_port("u", dim=1, function=self.ctl, dependencies=("y",))

        def ctl(self, x, u, t=0, params=None):
            return np.array([1.0 * t])

    loop = (Clock() % 0.5) @ LTISystem([[0.0]], [[1.0]])
    bare = loop.compute_rollout(2, t0=3.0, record=None)
    u = loop.subsystem_trajectory("plant", bare).u
    np.testing.assert_allclose(u, [[3.0, 3.5, 3.5]])
