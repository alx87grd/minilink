"""The live runner against the loop's own rollout, on a sampled loop and on a step diagram."""

import numpy as np
import pytest

from minilink import PID, Gain, Pendulum
from minilink.core.discrete.step_diagram import StepDiagramSystem
from minilink.core.discrete.step_system import StepSystem
from minilink.simulation.realtime import (
    CallbackInput,
    CallbackOutput,
    LiveOutputPlot,
    RealtimeStepSimulator,
)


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


def test_a_sampled_loop_matches_its_rollout_at_the_ticks():
    loop = pendulum_loop()

    traj = RealtimeStepSimulator(loop, renderer=None, tf=0.5).run()
    rollout = loop.compute_rollout(n_steps=traj.t.size - 1)

    assert traj.t.size == 25
    assert np.allclose(traj.t, 0.02 * np.arange(25))
    assert np.allclose(traj.x, rollout.x[:, : traj.t.size], rtol=0.0, atol=1e-9)


def test_a_step_diagram_runs_on_the_period_given():
    diagram = accumulator_diagram()

    traj = RealtimeStepSimulator(diagram, renderer=None, period=0.001, tf=0.01).run()

    assert np.allclose(traj.x[0], 2.0 * np.arange(10))


def test_a_step_diagram_with_no_period_is_refused():
    with pytest.raises(ValueError, match="period="):
        RealtimeStepSimulator(accumulator_diagram(), renderer=None)


def test_another_period_than_the_loops_own_is_refused():
    with pytest.raises(ValueError, match="ticks every 0.02 s"):
        RealtimeStepSimulator(pendulum_loop(0.02), period=0.01, renderer=None)


def test_a_renderer_that_does_not_draw_live_is_refused():
    pytest.importorskip("plotly")
    with pytest.raises(ValueError, match="does not draw live"):
        RealtimeStepSimulator(pendulum_loop(), renderer="plotly", tf=0.1).run()


def test_a_continuous_system_is_refused():
    with pytest.raises(TypeError, match="RealtimeSimulator"):
        RealtimeStepSimulator(Pendulum(), renderer=None)


def test_the_final_time_is_absolute():
    loop = pendulum_loop()

    traj = RealtimeStepSimulator(loop, renderer=None, tf=1.1).run(t0=1.0)

    assert np.allclose(traj.t, 1.0 + 0.02 * np.arange(5))


def test_the_input_drives_the_loop_and_the_output_reads_each_tick():
    diagram = accumulator_diagram()
    diagram.connect_new_output_port("plant", "y", "y")
    ramp = CallbackInput(lambda t, x: np.array([1000.0 * t]))
    read = []
    reader = CallbackOutput(lambda t, x, u, outputs: read.append(outputs["y"][0]))

    traj = RealtimeStepSimulator(
        diagram, renderer=None, period=0.001, tf=0.005, input=ramp, output=reader
    ).run()

    # u_k = k, x_{k+1} = x_k + 2 k
    assert np.allclose(traj.u[0], [0.0, 1.0, 2.0, 3.0, 4.0])
    assert np.allclose(traj.x[0], [0.0, 0.0, 2.0, 6.0, 12.0])
    assert np.allclose(read, traj.x[0])


def test_the_view_draws_the_plant_at_the_input_the_loop_holds_on_it():
    loop = pendulum_loop()
    simulator = RealtimeStepSimulator(loop, renderer=None)
    evaluator, scene = simulator.evaluator, simulator.scene
    x, u = np.array(loop.x0, dtype=float), np.array(loop.u_nominal, dtype=float)

    scene.read(x, u, evaluator.signals(x, u, 0))

    assert scene.body.name == "Pendulum"
    assert scene.x.shape == (2,)
    assert np.allclose(scene.u, evaluator.plant_input(x, u, 0))


def test_a_drawn_run_is_the_same_run(monkeypatch):
    pytest.importorskip("pygame")
    monkeypatch.setenv("SDL_VIDEODRIVER", "dummy")
    loop = pendulum_loop()

    drawn = RealtimeStepSimulator(loop, renderer="pygame", tf=0.2).run()
    blind = RealtimeStepSimulator(loop, renderer=None, tf=0.2).run()

    assert np.array_equal(drawn.x, blind.x)


def test_frames_less_often_than_ticks_read_the_input_and_publish_at_the_frames():
    loop = pendulum_loop()
    polled, published = [], []

    def reference(t, x):
        polled.append(t)
        return np.array([0.5])

    simulator = RealtimeStepSimulator(
        loop,
        frame_dt=0.06,
        input=CallbackInput(reference),
        output=CallbackOutput(lambda t, x, u, outputs: published.append(t)),
        renderer=None,
        tf=0.24,
    )
    traj = simulator.run()

    assert simulator.stride == 3
    assert traj.t.size == 12
    assert np.allclose(polled, [0.0, 0.06, 0.12, 0.18])
    assert np.allclose(published, polled)
    assert np.all(traj.u == 0.5)


def test_the_live_plot_draws_a_boundary_output_over_the_run():
    loop = pendulum_loop()
    loop.connect_new_output_port("plant", "y", "angle")
    plot = LiveOutputPlot({"plant:y": "angle"}, every=2, renderer="matplotlib")

    RealtimeStepSimulator(loop, output=plot, renderer=None, tf=0.2).run()

    assert plot.handle is not None
    assert len(plot.ts) == 10
