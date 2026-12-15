"""The sampled loop: blocks on clocks composed into a step diagram, one pure map on the base tick."""

import warnings

import numpy as np
import pytest

from minilink import PID, Gain, Integrator, Mux, P, Pendulum, Sine, Source, StepSystem
from minilink.analysis import discretize, linearize
from minilink.core.backends import array_module
from minilink.core.discrete.sampled_diagram import SampledDiagramSystem
from minilink.core.discrete.sampled_system import SampledSystem
from minilink.core.discrete.step_diagram import StepDiagramSystem
from minilink.core.system import System
from tests.unittest.planning_helpers import edited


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


def multi_rate_computer_on_an_integrator():
    """A 100 Hz filter and a 10 Hz gain on a continuous integrator, wired by hand."""
    loop = SampledDiagramSystem()
    loop.add_subsystem(LowPass() % 0.01, "filter")
    loop.add_subsystem(P(10.0, ports="reference") % 0.1, "controller")
    loop.add_subsystem(discretize(Integrator(), 0.01, substeps=5), "plant")
    loop.add_input_port("r")
    loop.connect("input", "r", "controller", "r")
    loop.connect("plant", "y", "filter", "u")
    loop.connect("filter", "y", "controller", "y")
    loop.connect("controller", "u", "plant", "u")
    loop.connect_new_output_port("plant", "y", "y")
    return loop


def test_a_multi_rate_loop_is_one_map_on_its_base_tick():
    loop = multi_rate_computer_on_an_integrator()
    assert loop.sample_period == 0.01
    assert loop.divisor_of(loop.subsystems["controller"]) == 10
    assert loop.hold_index == {(("controller",), "u"): (2, 3)}
    assert loop.n == 3

    traj = loop.compute_rollout(200, u=np.array([1.0]))

    # The same loop by hand: the slow gain fires on k mod 10 = 0, its command held
    x_f, x_p, u_held = 0.0, 0.0, 0.0
    for k in range(200):
        if k % 10 == 0:
            u_held = 10.0 * (1.0 - x_f)  # y_f read at the same tick
        x_f = 0.6 * x_f + 0.4 * x_p
        x_p = x_p + 0.01 * u_held
    np.testing.assert_allclose(traj.x[:, -1], [x_f, x_p, u_held], rtol=1e-12)
    np.testing.assert_allclose(traj.t, 0.01 * np.arange(201))


@pytest.mark.optional
@pytest.mark.jax
def test_the_loop_runs_alike_on_jax_with_a_branch_per_slow_block():
    jax = pytest.importorskip("jax")
    loop = multi_rate_computer_on_an_integrator()
    us = np.ones((50, 1))
    on_numpy = loop.compile().rollout(loop.x0, us)
    ev = loop.compile(backend="jax")
    np.testing.assert_allclose(ev.rollout(loop.x0, us), on_numpy, rtol=1e-14)

    # The firing is a cond on the tick alone, kept as a branch under vmap
    batched = jax.vmap(lambda x0: ev.rollout(x0, us))
    jaxpr = str(jax.make_jaxpr(batched)(np.tile(loop.x0, (4, 1))))
    assert "cond" in jaxpr


def test_pid_on_a_clock_is_its_euler_difference_equation():
    pid = PID(Kp=2.0, Ki=1.5, Kd=0.5)
    digital = pid % 0.01
    assert isinstance(digital, SampledSystem)
    assert list(digital.inputs) == list(pid.inputs)
    x = np.array(digital.x0, dtype=float)
    e = np.array([0.7])
    for k in range(5):
        x_next = digital.step(x, e, k)
        np.testing.assert_array_equal(x_next, x + 0.01 * pid.f(x, e, 0.01 * k))
        x = x_next


@pytest.mark.parametrize("backend", ["numpy", "jax"])
def test_sampled_at_continuous_is_the_hand_written_loop(backend):
    if backend == "jax":
        pytest.importorskip("jax")
    dt = 0.01
    plant = Pendulum()
    plant.x0 = np.array([0.3, 0.0])
    pid = PID(Kp=8.0, Ki=1.0, Kd=2.0)
    loop = (pid % dt) @ plant
    assert isinstance(loop, SampledDiagramSystem)
    a, b = loop.state_index["plant"]
    c, d = loop.state_index["controller"]

    run = loop.compute_rollout(50, dt=dt, backend=backend)

    # e_k = r − θ_k, the PID's difference equation, the plant one RK4 period on
    sampled_plant = discretize(plant, dt)
    x_p, z = plant.x0.copy(), np.array(pid.x0, dtype=float)
    for k in range(50):
        e = np.array([0.0 - x_p[0]])
        u = pid.outputs["u"].compute(z, e, k * dt)
        z = z + dt * pid.f(z, e, k * dt)
        x_p = sampled_plant.step(x_p, u, k)
    np.testing.assert_allclose(run.x[a:b, -1], x_p, rtol=1e-12)
    np.testing.assert_allclose(run.x[c:d, -1], z, rtol=1e-12)


def test_a_continuous_and_a_tick_operand_are_refused_naming_the_clock():
    with pytest.raises(TypeError, match="%"):
        PID(Kp=1.0) @ discretize(Pendulum(), 0.01)
    with pytest.raises(TypeError, match="%"):
        LowPass() @ Integrator()


def test_a_tick_diagram_refuses_a_clocked_block():
    diagram = StepDiagramSystem()
    with pytest.raises(TypeError, match="SampledDiagramSystem"):
        diagram.add_subsystem(LowPass() % 0.01, "filter")


def test_periods_must_be_commensurate():
    loop = SampledDiagramSystem()
    loop.add_subsystem(LowPass() % 0.01, "a")
    with pytest.raises(ValueError, match="commensurate"):
        loop.add_subsystem(LowPass() % (0.01 * np.sqrt(2.0)), "b")


def test_a_bare_static_block_reads_seconds_in_a_sampled_loop():
    dt = 0.01
    plant = Pendulum()
    pid = PID(Kp=8.0, Ki=1.0, Kd=2.0)
    bare = Sine(amplitude=0.5, omega=2.0) >> (pid % dt) @ plant
    clocked = (Sine(amplitude=0.5, omega=2.0) % dt) >> (pid % dt) @ plant
    np.testing.assert_array_equal(
        bare.compute_rollout(100).x, clocked.compute_rollout(100).x
    )


def test_a_box_of_clocked_blocks_nests_under_its_role():
    computer = (LowPass() % 0.01) + (P(10.0, ports="reference") % 0.1)
    assert isinstance(computer, SampledDiagramSystem)
    assert computer.sample_period == 0.01
    assert computer.hold_dim == 1


class FastPendulum(Pendulum):
    """A pendulum whose time constant is given: 5 ms, so a 10 ms period takes 20 plant steps."""

    def __init__(self):
        super().__init__()
        self.solver_info["smallest_time_constant"] = 0.005


def a_digital_pid_on_a_pendulum(dt=0.01):
    plant = FastPendulum()
    plant.x0 = np.array([0.3, 0.0])
    return (PID(Kp=8.0, Ki=1.0, Kd=2.0) % dt) @ plant


@pytest.mark.parametrize("backend", ["numpy", "jax"])
def test_the_two_run_verbs_agree_at_the_ticks(backend):
    if backend == "jax":
        pytest.importorskip("jax")
    loop = a_digital_pid_on_a_pendulum()
    S = loop.compile().plan.dense_points
    assert S == 20

    ticks = loop.compute_rollout(100, backend=backend)
    dense = loop.compute_trajectory(tf=1.0, backend=backend)

    assert dense.x.shape == (4, 100 * S + 1)
    np.testing.assert_allclose(dense.t[::S], ticks.t, rtol=0, atol=1e-15)
    np.testing.assert_array_equal(dense.x[:, ::S], ticks.x)


def test_the_dense_run_is_the_loop_re_clocked_at_its_substeps():
    dt = 0.01
    loop = a_digital_pid_on_a_pendulum(dt)
    S = loop.compile().plan.dense_points
    plant = loop.subsystems["plant"]
    re_clocked = (PID(Kp=8.0, Ki=1.0, Kd=2.0) % dt) @ discretize(plant, dt / S)
    assert re_clocked.sample_period == pytest.approx(dt / S)

    dense = loop.compute_trajectory(tf=0.5)
    fine = re_clocked.compute_rollout(50 * S)
    a, b = loop.state_index["plant"]
    c, d = re_clocked.state_index["plant"]
    np.testing.assert_allclose(dense.x[a:b], fine.x[c:d], rtol=1e-12, atol=1e-14)


def test_the_host_clock_runner_agrees_within_its_tolerance():
    loop = a_digital_pid_on_a_pendulum()
    dense = loop.compute_trajectory(tf=1.0)
    host = loop.compute_trajectory(tf=1.0, solver="scipy")
    np.testing.assert_allclose(host.x, dense.x, atol=1e-8)


def test_a_tick_law_has_no_continuous_time():
    with pytest.raises(TypeError, match="compute_rollout"):
        (LowPass() % 0.01).compute_trajectory(tf=1.0)


@pytest.mark.optional
@pytest.mark.jax
def test_the_problem_refuses_the_pure_mpc_naming_its_clock():
    pytest.importorskip("jax")
    from minilink import PlanningProblem, QuadraticCost, TrajectoryOptimizationPlanner
    from minilink.control import ModelPredictiveController

    plant = Pendulum()
    problem = PlanningProblem(
        plant, cost=QuadraticCost.from_system(plant), x0=np.zeros(2), horizon=1.0
    )
    planner = TrajectoryOptimizationPlanner(problem, n_steps=5)
    mpc = ModelPredictiveController(planner, warm_start=False)
    with pytest.raises(TypeError, match="% dt"):
        problem.compile(mpc, dt=0.1)

    # The delayed form with no clock is a tick diagram with no clock: refused alike
    with pytest.raises(TypeError, match="% dt"):
        problem.compile(ModelPredictiveController(planner, delay=True), dt=0.1)


def test_a_tick_law_with_no_clock_is_refused_by_the_problem():
    from minilink import PlanningProblem, QuadraticCost

    plant = Pendulum()
    problem = PlanningProblem(plant, cost=QuadraticCost.from_system(plant), horizon=1.0)
    with pytest.raises(TypeError, match="%"):
        problem.compile(LowPass(), dt=0.01)


def test_the_seconds_face_is_the_evaluators_step():
    plant = Pendulum()
    sampled = discretize(plant, 0.05, substeps=3)
    ev = plant.compile()
    x, u = np.array([0.4, -0.2]), np.array([0.3])
    np.testing.assert_array_equal(
        sampled.update(x, u, 1.25), ev.step(x, u, 1.25, dt=0.05, substeps=3)
    )


@pytest.mark.parametrize(
    "loop, dt",
    [
        (lambda: multi_rate_computer_on_an_integrator(), None),
        (lambda: (SlidingModeOf(Pendulum()) % 0.05) @ Pendulum(), 0.005),
    ],
)
def test_the_host_runner_agrees_on_the_hybrid_demos(loop, dt):
    loop = loop()
    u = np.ones(loop.m) if loop.m else None
    dense = loop.compute_trajectory(tf=1.0, u=u, dt=dt)
    host = loop.compute_trajectory(tf=1.0, u=u, dt=dt, solver="scipy")
    np.testing.assert_allclose(host.x, dense.x, atol=1e-6)


def SlidingModeOf(plant):
    """The sampled sliding-mode demo's law on its plant, the reference at the origin."""
    from minilink import SlidingMode

    plant.x0 = np.array([np.pi + 0.25, 0.0])
    return SlidingMode(plant, lam=2.0, gain=8.0, nab=0.15)


@pytest.mark.parametrize(
    "block",
    [
        lambda: discretize(linearize(Pendulum()), 0.01, solver="exact"),
        lambda: P(2.0) % 0.1,
    ],
)
def test_a_block_with_nothing_to_integrate_has_one_point_per_period(block):
    block = block()
    h = block.sample_period
    ticks = block.compute_rollout(5, u=np.ones(block.m))
    dense = block.compute_trajectory(tf=5 * h, u=np.ones(block.m))
    host = block.compute_trajectory(tf=5 * h, u=np.ones(block.m), solver="scipy")
    np.testing.assert_array_equal(dense.x, ticks.x)
    np.testing.assert_array_equal(host.x, ticks.x)


def test_the_plant_is_found_by_kind_never_by_id():
    # A model (discretize) in a chain is a step system: ticks only, no plant
    chain = (Sine() % 0.05) >> discretize(Pendulum(), 0.05, substeps=5)
    assert chain.compile().plan.plant_op is None
    assert chain.compute_trajectory(tf=0.5).x.shape[1] == 10 + 1

    # The continuous plant a loop closes on is its plant, at any depth
    inner = (PID(Kp=8.0, Ki=1.0, Kd=2.0) % 0.01) @ Pendulum()
    cascade = (PID(Kp=1.0) % 0.05) @ inner
    plan = cascade.compile(substeps=5).plan
    assert plan.plant_op.label == "plant/plant"
    assert plan.dense_points == 5


def test_two_continuous_systems_in_a_sampled_diagram_are_refused():
    both = SampledDiagramSystem()
    both.add_subsystem((PID(Kp=1.0) % 0.01) @ Integrator(), "a")
    both.add_subsystem((PID(Kp=1.0) % 0.01) @ Integrator(), "b")
    with pytest.raises(ValueError, match="compose them into one continuous system"):
        both.compile()


def test_a_chain_of_two_euler_laws_is_a_computer_with_no_plant():
    chain = (PID(Kp=1.0, Ki=1.0) % 0.01) >> (LowPass() % 0.01)
    ev = chain.compile()
    assert ev.plan.plant_op is None
    run = chain.compute_trajectory(tf=0.1, u=np.ones(chain.m))
    np.testing.assert_array_equal(
        run.x, chain.compute_rollout(10, u=np.ones(chain.m)).x
    )


def test_the_run_step_sets_the_plants_substeps():
    loop = a_digital_pid_on_a_pendulum()
    assert loop.compile().plan.dense_points == 20
    run = loop.compute_trajectory(tf=0.1, dt=0.002)
    assert run.t.size == 10 * 5 + 1
    assert loop.compile(substeps=5).plan.dense_points == 5
    np.testing.assert_array_equal(loop.compute_rollout(10, dt=0.002).x, run.x[:, ::5])
    with pytest.raises(ValueError, match="no continuous plant"):
        ((PID() % 0.01) >> (LowPass() % 0.01)).compile(substeps=4)


def test_a_discretized_plant_runs_on_a_finer_step():
    plant = discretize(Pendulum(), 0.1)
    plant.x0 = np.array([1.0, 0.0])
    run = plant.compute_trajectory(tf=0.5, dt=0.01)
    assert run.t.size == 5 * 10 + 1
    np.testing.assert_array_equal(plant.compute_rollout(5, dt=0.01).x, run.x[:, ::10])


def test_a_static_box_joins_a_sampled_loop():
    gains = P(2.0) >> P(3.0)
    loop = SampledDiagramSystem()
    loop.add_subsystem(LowPass() % 0.01, "filter")
    loop.add_subsystem(gains, "gains")
    loop.connect("filter", "y", "gains", list(gains.inputs)[0])
    loop.connect_new_output_port("gains", list(gains.outputs)[0], "y")

    ev = loop.compile()
    x = np.array([0.5])
    np.testing.assert_allclose(ev.outputs(x, np.zeros(0), 0)["y"], [3.0])


def a_box_with_an_offset():
    """``u = −y + b`` on a 0.1 s clock, the offset ``b`` an edge input of the box, nominal 2."""
    offset = Gain(np.array([[1.0]]))
    offset.inputs["u"].nominal_value = np.array([2.0])

    box = SampledDiagramSystem()
    box.add_subsystem(Gain(np.array([[-1.0]])) % 0.1, "feedback")
    box.add_subsystem(offset, "offset")
    box.add_subsystem(Mux((1, 1)), "terms")
    box.add_subsystem(Gain(np.array([[1.0, 1.0]])), "sum")
    box.connect("feedback", "y", "terms", "in0")
    box.connect("offset", "y", "terms", "in1")
    box.connect("terms", "y", "sum", "u")
    box.expose_input("y", [("feedback", "u")])
    box.expose_input("b", [("offset", "u")])
    box.connect_new_output_port("sum", "y", "u")

    return box


@pytest.mark.parametrize("backend", ["numpy", "jax"])
def test_an_unwired_input_of_a_nested_box_reads_its_nominal_value(backend):
    if backend == "jax":
        pytest.importorskip("jax")
    unwired = a_box_with_an_offset() @ Integrator(1)

    wired = a_box_with_an_offset() @ Integrator(1)
    offset = Source(1)
    offset.params["value"] = np.array([2.0])
    wired.add_subsystem(offset, "offset")
    wired.connect("offset", "y", "controller", "b")

    a = unwired.compute_trajectory(tf=1.0, dt=0.01, backend=backend)
    b = wired.compute_trajectory(tf=1.0, dt=0.01, backend=backend)
    np.testing.assert_allclose(a.x, b.x, rtol=1e-15, atol=1e-15)
    assert a.x[0, -1] > 1.0


def test_a_loop_keeps_its_own_x0_held_outputs_included():
    loop = multi_rate_computer_on_an_integrator()
    loop.x0 = np.array([0.5, 1.0, 0.0])
    np.testing.assert_array_equal(loop.x0, [0.5, 1.0, 0.0])


def test_a_sampled_plant_reads_its_source_x0_live():
    # The loop's x0 is a view of its blocks', the sampled plant's of its source's
    plant = Pendulum()
    loop = (PID() % 0.01) @ plant
    plant.x0 = np.array([0.3, 0.0])
    a, b = loop.state_index["plant"]
    np.testing.assert_array_equal(loop.x0[a:b], plant.x0)

    # An x0 set on the view itself stays
    view = discretize(Pendulum(), 0.01)
    view.x0 = np.array([1.0, 0.0])
    np.testing.assert_array_equal(view.x0, [1.0, 0.0])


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


class TickCount(StepSystem):
    """A tick law whose output is its own count: ``y_k = k``."""

    def __init__(self):
        super().__init__(state_dim=1, input_dim=1, output_dim=1, y_dependencies=())

    def step(self, x, u, k=0, params=None):
        return x

    def h(self, x, u, k=0, params=None):
        xp = array_module(x, u)
        return xp.array([float(k)])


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


def test_a_static_block_in_a_box_on_a_clock_reads_seconds():
    clocked = box_of(Sine()) % 0.1
    assert isinstance(clocked, SampledDiagramSystem)
    np.testing.assert_allclose(output_at(clocked, 3), np.sin(0.3))


def test_a_tick_law_in_a_box_on_a_clock_reads_its_count():
    clocked = box_of(TickCount()) % 0.1
    np.testing.assert_allclose(output_at(clocked, 3), 3.0)


def test_a_box_nested_in_a_box_is_clocked_block_by_block():
    outer = StepDiagramSystem()
    outer.add_subsystem(box_of(Sine()), "inner")
    outer.connect_new_output_port("inner", "y", "y")
    np.testing.assert_allclose(output_at(outer % 0.1, 3), np.sin(0.3))


def test_a_slow_box_reads_seconds_at_its_ticks_and_holds_between():
    loop = SampledDiagramSystem()
    loop.add_subsystem(box_of(Sine()) % 0.1, "slow")
    loop.add_subsystem(Sine() % 0.05, "fast")
    loop.connect_new_output_port("slow", "y", "y")
    assert loop.sample_period == 0.05
    np.testing.assert_allclose(output_at(loop, 2), np.sin(0.1))
    ev = loop.compile()
    x = ev.step(np.asarray(loop.x0, dtype=float), np.zeros(0), 2)
    np.testing.assert_allclose(ev.outputs(x, np.zeros(0), 3)["y"], np.sin(0.1))


def test_a_box_is_clocked_once():
    clocked = box_of(Sine()) % 0.1
    with pytest.raises(TypeError, match="already holds blocks on a clock"):
        clocked % 0.1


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


def test_a_law_built_directly_is_named_as_the_clock_operator_names_it():
    from minilink.core.discrete.sampled_system import DigitalSystem

    assert DigitalSystem(PID(), 0.01).name == (PID() % 0.01).name == "PID % 0.01"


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


def test_the_mpc_box_has_no_clock_operator_of_its_own():
    from minilink.control import ModelPredictiveController

    assert "__mod__" not in vars(ModelPredictiveController)


def test_the_host_runner_lands_on_the_period_end_for_any_substep_count():
    # Δ = 0.05 with 3 substeps puts the last sample an ulp past the period's end in
    # floating point; the runner's grid ends on the period exactly
    plant = Pendulum()
    plant.x0 = np.array([0.3, 0.0])
    loop = (PID(Kp=8.0, Ki=1.0, Kd=2.0) % 0.05) @ plant
    host = loop.compute_trajectory(tf=0.2, dt=0.05 / 3, solver="scipy")
    dense = loop.compute_trajectory(tf=0.2, dt=0.05 / 3)
    assert host.t.shape == dense.t.shape
    np.testing.assert_allclose(host.x, dense.x, atol=1e-4)


def test_a_lone_sampled_plant_is_integrated_once_per_period_in_the_dense_run():
    class CountingPendulum(Pendulum):
        calls = 0

        def f(self, x, u, t=0, params=None):
            type(self).calls += 1
            return super().f(x, u, t, params)

    sampled = discretize(CountingPendulum(), 0.1, substeps=4)
    CountingPendulum.calls = 0
    sampled.compute_rollout(10)
    on_the_ticks = CountingPendulum.calls
    CountingPendulum.calls = 0
    sampled.compute_trajectory(tf=1.0)
    assert CountingPendulum.calls == on_the_ticks


def test_the_plants_trajectory_in_a_rollout_reads_the_input_the_loop_fed_it():
    loop = a_digital_pid_on_a_pendulum()
    S = loop.compile().plan.dense_points
    ticks = loop.compute_rollout(40)
    dense = loop.compute_trajectory(tf=0.4)
    on_ticks = loop.subsystem_trajectory("plant", ticks)
    on_dense = loop.subsystem_trajectory("plant", dense)
    np.testing.assert_allclose(on_ticks.u, on_dense.u[:, ::S], rtol=0, atol=1e-12)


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
    """Ruling Q6: output_dim= like its siblings; an h that would read its own output port refused."""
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


def test_the_held_outputs_start_is_a_leaf_of_the_run():
    from minilink import PlanningProblem, QuadraticCost

    loop = multi_rate_computer_on_an_integrator()
    assert loop.state.labels[-1] == "controller:u (memory)"
    plant = Integrator()
    problem = PlanningProblem(
        plant, cost=QuadraticCost.from_system(plant), x0=np.zeros(1), horizon=0.2
    )
    built = closed_loop_with_holds()
    pe = problem.compile(built)
    np.testing.assert_array_equal(pe.params["hold_x0"], [0.0])
    moved = pe.trajectory(edited(pe.params, {"hold_x0": np.array([3.0])}))

    # The run's held slot (the last state row) starts at the leaf
    assert moved.x[-1, 0] == 3.0


def closed_loop_with_holds():
    from minilink import closed_loop

    return closed_loop(
        P(10.0, ports="reference") % 0.1,
        Integrator(),
        filter=LowPass() % 0.01,
    )


def test_a_layout_change_under_a_held_start_is_refused():
    loop = multi_rate_computer_on_an_integrator()
    loop.x0 = np.array([0.0, 0.0, 2.0])
    with pytest.raises(ValueError, match="set the start"):
        loop.add_subsystem(P(1.0, ports="reference") % 0.2, "slow")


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


def drawing_loop(marker_reads="plant", plant_id="plant"):
    """A loop ``controller % dt @ plant`` with a static block that draws; the controller counts its calls."""
    from minilink.graphical.animation.primitives import CustomLine

    class CountingGain(System):
        """``u = −y``, counting each evaluation of its output."""

        def __init__(self):
            super().__init__()
            self.calls = 0
            self.add_input_port("y", dim=1)
            self.add_output_port("u", dim=1, function=self.h, dependencies=("y",))

        def h(self, x, u, t=0, params=None):
            self.calls += 1
            return -u

    class Marker(System):
        """A static block that draws a line from the origin to its input."""

        def __init__(self):
            super().__init__()
            self.add_input_port("p", dim=1)

        def get_dynamic_geometry(self, x, u, t=0, params=None):
            tip = [float(u[0]), 0.0, 0.0]
            return {"world": [CustomLine([[0.0, 0.0, 0.0], tip], color="k")]}

    controller = CountingGain()
    plant = Integrator()
    plant.x0 = np.array([1.0])
    loop = SampledDiagramSystem()
    loop.add_subsystem(plant, plant_id)
    loop.add_subsystem(controller % 0.1, "controller")
    loop.add_subsystem(Marker(), "marker")
    loop.connect(plant_id, "y", "controller", "y")
    loop.connect("controller", "u", plant_id, "u")
    if marker_reads == "plant":
        loop.connect(plant_id, "y", "marker", "p")
    else:
        loop.connect("controller", "u", "marker", "p")
    return loop, controller


@pytest.mark.parametrize("plant_id", ["plant", "robot"])
def test_a_sampled_loop_draws_its_other_blocks_and_never_calls_the_controller(plant_id):
    loop, controller = drawing_loop(plant_id=plant_id)
    traj = loop.compute_trajectory(tf=1.0, verbose=False)
    calls = controller.calls
    assert calls > 0

    # The marker, at the plant's output it read: computed from the plant's state
    (overlay,) = loop.block_overlays(traj)
    plant_traj = loop.subsystem_trajectory("plant", traj)
    for i in (0, traj.t.size // 2, traj.t.size - 1):
        (line,) = overlay.get_dynamic_geometry(traj.t[i])["world"]
        assert np.asarray(line.pts)[-1, 0] == pytest.approx(plant_traj.x[0, i])

    # The whole animation, every frame resolved: the controller is not called once
    with warnings.catch_warnings():
        warnings.simplefilter("error")
        loop.animate(traj, show=False)
    assert controller.calls == calls


def test_a_law_written_on_its_tick_has_no_drawing_of_its_own():
    from minilink.core.discrete.sampled_diagram import draws
    from minilink.core.discrete.sampled_system import NativeSampledSystem

    class Accumulator(NativeSampledSystem):
        """``x_{k+1} = x_k + dt u_k``, ``y = −2 x``."""

        def __init__(self):
            super().__init__(1, sample_period=0.1, input_dim=1, output_dim=1)

        def update(self, x, u, t, params=None):
            return x + self.sample_period * u

        def h(self, x, u, t=0.0, params=None):
            return -2.0 * x

    assert not draws(Accumulator())


def test_a_drawing_fed_by_the_controller_needs_its_signal_recorded():
    # Not held by the run: left out with the signal to record, the controller not called
    loop, controller = drawing_loop(marker_reads="controller")
    traj = loop.compute_trajectory(tf=1.0, verbose=False)
    calls = controller.calls
    with pytest.warns(UserWarning, match="record=\\('controller:u',\\)"):
        assert loop.block_overlays(traj) == []
    assert controller.calls == calls

    # Recorded: drawn at the command the controller gave, still without a call
    recorded = loop.compute_trajectory(
        tf=1.0, verbose=False, record=("plant:u", "controller:u")
    )
    calls = controller.calls
    (overlay,) = loop.block_overlays(recorded)
    (line,) = overlay.get_dynamic_geometry(0.55)["world"]
    k = int(np.searchsorted(recorded.t, 0.55, side="right") - 1)
    assert np.asarray(line.pts)[-1, 0] == pytest.approx(
        recorded.signals["controller:u"][0, k]
    )
    assert controller.calls == calls
