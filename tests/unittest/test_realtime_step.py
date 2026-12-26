"""A loop on a clock run live, against its own rollout: a sampled loop and a step diagram."""

import time

import numpy as np
import pytest

from minilink import PID, Gain, Pendulum
from minilink.core.discrete.step_diagram import StepDiagramSystem
from minilink.core.discrete.step_system import StepSystem
from minilink.simulation.realtime import (
    CallbackInput,
    CallbackOutput,
    LiveSignalPlotOutput,
    RealtimeSimulator,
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

    traj = RealtimeSimulator(loop, renderer=None, tf=0.5).run()
    rollout = loop.compute_rollout(n_steps=25)

    assert np.allclose(traj.t, rollout.t)
    assert np.allclose(traj.x, rollout.x, rtol=0.0, atol=1e-9)
    assert np.array_equal(traj.u, rollout.u)


def test_a_step_diagram_runs_on_the_period_given():
    diagram = accumulator_diagram()

    traj = RealtimeSimulator(diagram, renderer=None, period=0.001, tf=0.01).run()

    assert np.allclose(traj.x[0], 2.0 * np.arange(11))


@pytest.mark.parametrize("dt", [None, 0.02], ids=["continuous", "on a clock"])
def test_the_input_recorded_is_the_one_applied_from_the_state(dt):
    pid = PID(Kp=20.0, Ki=0.0, Kd=5.0)
    loop = pid @ Pendulum() if dt is None else pid % dt @ Pendulum()
    read = []

    def reference(t, x):
        r = np.zeros(loop.m)
        r[0] = np.sin(10.0 * t) + x[0]
        read.append(r)
        return r

    traj = RealtimeSimulator(
        loop, frame_dt=0.02, renderer=None, tf=0.1, input=CallbackInput(reference)
    ).run()

    assert traj.t.size == 6
    assert np.array_equal(traj.u[:, :-1], np.column_stack(read))
    assert np.array_equal(traj.u[:, -1], read[-1])


def test_game_plays_a_loop_on_a_clock():
    loop = pendulum_loop()

    traj = loop.game(input=CallbackInput(lambda t, x: [0.5]), renderer=None, tf=0.1)

    assert loop.traj is traj
    assert np.all(traj.u == 0.5)


def test_a_long_stall_is_not_played_in_fast_motion():
    from minilink.simulation.realtime.simulator import MAX_LAG_FRAMES

    simulator = RealtimeSimulator(pendulum_loop(), renderer=None)

    # A frame due 10 s ago: the lag kept is the cap's
    due = simulator.wait_for_next_frame(time.perf_counter() - 10.0)

    lag = time.perf_counter() - due
    assert lag == pytest.approx(MAX_LAG_FRAMES * 0.02, abs=0.01)


def test_a_step_diagram_with_no_period_is_refused():
    with pytest.raises(ValueError, match="period="):
        RealtimeSimulator(accumulator_diagram(), renderer=None)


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


def test_a_clocks_option_is_refused_on_a_continuous_system():
    with pytest.raises(ValueError, match="frame_dt="):
        RealtimeSimulator(Pendulum(), renderer=None, period=0.01)


def test_a_static_block_is_refused():
    with pytest.raises(TypeError, match="step diagram"):
        RealtimeSimulator(Gain(2.0, dim=1), renderer=None)


def test_the_final_time_is_absolute():
    loop = pendulum_loop()

    traj = RealtimeSimulator(loop, renderer=None, tf=1.1).run(t0=1.0)

    assert np.allclose(traj.t, 1.0 + 0.02 * np.arange(6))


def test_the_input_drives_the_loop_and_the_output_reads_each_tick():
    diagram = accumulator_diagram()
    diagram.connect_new_output_port("plant", "y", "y")
    ramp = CallbackInput(lambda t, x: np.array([1000.0 * t]))
    read = []
    reader = CallbackOutput(lambda t, x, u, outputs: read.append(outputs["y"][0]))

    traj = RealtimeSimulator(
        diagram, renderer=None, period=0.001, tf=0.005, input=ramp, output=reader
    ).run()

    # u_k = k, x_{k+1} = x_k + 2 k
    assert np.allclose(traj.u[0], [0.0, 1.0, 2.0, 3.0, 4.0, 4.0])
    assert np.allclose(traj.x[0], [0.0, 0.0, 2.0, 6.0, 12.0, 20.0])
    assert np.allclose(read, traj.x[0, :-1])


def test_the_view_draws_the_plant_at_the_input_the_loop_holds_on_it():
    loop = pendulum_loop()
    simulator = RealtimeSimulator(loop, renderer=None)
    evaluator, stepper = simulator.evaluator, simulator.stepper
    x, u = np.array(loop.x0, dtype=float), np.array(loop.u_nominal, dtype=float)

    stepper.read(x, u, 0.0)
    scene = stepper.scene

    assert scene.body.name == "Pendulum"
    assert scene.x.shape == (2,)
    assert np.allclose(scene.u, evaluator.plant_input(x, u, 0))


def test_a_drawn_run_is_the_same_run(monkeypatch):
    pytest.importorskip("pygame")
    monkeypatch.setenv("SDL_VIDEODRIVER", "dummy")
    loop = pendulum_loop()

    drawn = RealtimeSimulator(loop, renderer="pygame", tf=0.2).run()
    blind = RealtimeSimulator(loop, renderer=None, tf=0.2).run()

    assert np.array_equal(drawn.x, blind.x)


def test_frames_less_often_than_ticks_read_the_input_and_publish_at_the_frames():
    loop = pendulum_loop()
    polled, published = [], []

    def reference(t, x):
        polled.append(t)
        return np.array([0.5])

    simulator = RealtimeSimulator(
        loop,
        frame_dt=0.06,
        input=CallbackInput(reference),
        output=CallbackOutput(lambda t, x, u, outputs: published.append(t)),
        renderer=None,
        tf=0.24,
    )
    traj = simulator.run()

    assert simulator.frame_dt == pytest.approx(0.06)
    assert traj.t.size == 13
    assert np.allclose(polled, [0.0, 0.06, 0.12, 0.18])
    assert np.allclose(published, polled)
    assert np.all(traj.u == 0.5)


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
