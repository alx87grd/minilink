"""One contract for every public core object: its ``params``, a gradient, the same values twice."""

import inspect
import warnings

import numpy as np
import pytest

import minilink
import minilink.blocks as blocks
import minilink.control as control
import minilink.core as core
import minilink.dynamics as dynamics
import minilink.estimation as estimation
from minilink.core.discrete.step_system import StepSystem
from minilink.core.geometry import from_waypoints
from minilink.core.params import ParamTree, flatten, holds_own_tree, with_leaf
from minilink.core.system import DynamicSystem, System

# The public systems a walk cannot build with no arguments, and the ones the contract excepts
SYSTEM_FACTORIES = {
    "Gain": lambda: minilink.Gain(np.array([[2.0, -1.0]])),
    "OutputReference": lambda: minilink.OutputReference(
        np.array([[1.0, 0.5]]), np.array([[2.0]])
    ),
    "Source": lambda: minilink.Source(2),
    "StateFeedback": lambda: minilink.StateFeedback(np.array([[1.0, 0.5]])),
    "StateObserver": lambda: minilink.StateObserver(
        minilink.LTISystem(
            np.array([[0.0, 1.0], [-2.0, -0.5]]),
            np.array([[0.0], [1.0]]),
            np.array([[1.0, 0.0]]),
        ),
        np.array([[3.0], [2.0]]),
    ),
    "TimeVaryingFeedback": lambda: minilink.TimeVaryingFeedback(
        np.array([0.0, 1.0]), np.array([[[1.0, 0.5]], [[2.0, 1.0]]])
    ),
    "TrajectorySource": lambda: minilink.TrajectorySource(
        np.array([0.0, 0.5, 1.0]), np.array([0.0, 1.0, 0.5])
    ),
    "PolynomialSource": lambda: minilink.PolynomialSource(
        np.array([0.0, 0.4, 1.0]), np.array([0.0, 1.0, 0.5])
    ),
    "TransferFunction": lambda: minilink.TransferFunction([1.0], [1.0, 2.0, 1.0]),
    "ComputedTorque": lambda: minilink.ComputedTorque(minilink.Pendulum()),
    "SlidingMode": lambda: minilink.SlidingMode(minilink.Pendulum()),
    "JointImpedance": lambda: minilink.JointImpedance(minilink.Pendulum()),
    "TaskImpedance": lambda: minilink.TaskImpedance(minilink.TwoLinkManipulator()),
    "TaskKinematic": lambda: minilink.TaskKinematic(
        minilink.KinematicManipulator.from_manipulator(minilink.TwoLinkManipulator())
    ),
    "TaskKinematicNullspace": lambda: minilink.TaskKinematicNullspace(
        minilink.KinematicManipulator(3, 2)
    ),
    "KinematicManipulator": lambda: minilink.KinematicManipulator(2, 2),
    "PurePursuit": lambda: minilink.PurePursuit(contract_path()),
    "Stanley": lambda: minilink.Stanley(contract_path()),
    "LineOfSight": lambda: minilink.LineOfSight(contract_path()),
    "TrajectoryFeedback": lambda: minilink.TrajectoryFeedback(
        minilink.Trajectory(
            t=np.array([0.0, 1.0]),
            x=np.array([[0.0, 1.0], [0.0, 0.5]]),
            u=np.array([[0.0, 0.2]]),
        ),
        np.array([[[1.0, 0.5]], [[2.0, 1.0]]]),
    ),
    "MLP": lambda: minilink.MLP(2, 1, hidden=(4,)),
    "LookupPolicy": lambda: lookup_policy(),
    "NeuralPolicy": lambda: minilink.NeuralPolicy(minilink.Pendulum(), hidden=(4,)),
    "DigitalSystem": lambda: core.DigitalSystem(minilink.Pendulum(), 0.1),
    "DiscretizedSystem": lambda: core.DiscretizedSystem(minilink.Pendulum(), 0.1),
    "LTISystem": lambda: minilink.LTISystem(
        np.array([[0.0, 1.0], [-2.0, -0.5]]), np.array([[0.0], [1.0]])
    ),
    "NoiseSource": lambda: blocks.NoiseSource(minilink.Gaussian([0.0], [1.0])),
    "DiscreteLTISystem": lambda: dynamics.DiscreteLTISystem(
        np.array([[0.9, 0.1], [0.0, 0.8]]), np.array([[0.0], [0.1]])
    ),
    "LinearizedStepSystem": lambda: minilink.linearize(
        core.DiscretizedSystem(minilink.Pendulum(), 0.1), np.array([np.pi, 0.0])
    ),
    "LinearizedSystem": lambda: minilink.linearize(
        minilink.Pendulum(), np.array([np.pi, 0.0])
    ),
}
SYSTEM_EXCEPTIONS = {
    # The abstract shells (the base of the systems on a clock among them) and the
    # diagrams: their params are their blocks' (walked as blocks)
    "System",
    "DynamicSystem",
    "StepSystem",
    "DiagramSystem",
    "StepDiagramSystem",
    "SampledDiagramSystem",
    "SampledSystem",
    "StateSpaceSystem",
    "GeneralizedMechanicalSystem",
    "Manipulator",
    "SerialManipulator",
    # Built on a planner: tests/planning
    "ModelPredictiveController",
    "PlanFollower",
}


def contract_path():
    """A short open path for the path-tracking laws."""
    return from_waypoints(np.array([[0.0, 0.0], [1.0, 0.0], [2.0, 1.0]]))


def lookup_policy():
    """A dynamic-programming policy table on a small pendulum grid: its node ``i`` takes the action ``i mod 3``."""
    from minilink.planning.dynamic_programming.discretizer import StateSpaceGrid

    plant = minilink.Pendulum()
    problem = minilink.PlanningProblem(plant, x0=np.zeros(2), U=plant.input_box)
    grid = StateSpaceGrid(problem, x_grid=(5, 5), u_grid=(3,), dt=0.1)

    return minilink.LookupPolicy(grid, np.arange(25) % 3)


def public_systems():
    """``{name: class}`` of every system a facade exports."""
    facades = (minilink, core, blocks, control, dynamics, estimation)
    exported = {name: getattr(band, name) for band in facades for name in band.__all__}

    return {
        name: cls
        for name, cls in sorted(exported.items())
        if inspect.isclass(cls)
        and issubclass(cls, System)
        and name not in SYSTEM_EXCEPTIONS
    }


def build_system(name):
    cls = public_systems()[name]
    with warnings.catch_warnings():
        warnings.simplefilter("ignore")
        return SYSTEM_FACTORIES[name]() if name in SYSTEM_FACTORIES else cls()


# A system whose law is singular near the origin (a straight arm) is called at a regular point
POINT_OFFSETS = {"TaskKinematic": 0.8}


def system_call(sys, params, xp):
    """``f`` (or ``step``) and every output port at one point, stacked."""
    rng = np.random.default_rng(0)
    offset = POINT_OFFSETS.get(type(sys).__name__, 0.1)
    x = xp.asarray(offset + 0.1 * rng.standard_normal(sys.n))
    u = xp.asarray(offset + 0.1 * rng.standard_normal(sys.m))

    parts = []
    if isinstance(sys, StepSystem):
        parts.append(sys.step(x, u, 0, params))
    elif isinstance(sys, DynamicSystem) and sys.n > 0:
        parts.append(sys.f(x, u, 0.1, params))
    for port in sys.outputs.values():
        parts.append(port.compute(x, u, 0.1, params))

    return xp.concatenate(
        [xp.reshape(xp.asarray(p, dtype=float), (-1,)) for p in parts]
    )


def other_cases():
    """``(name, object, call)`` for the costs, sets, distributions, fields, shapes and paths."""
    from minilink import Gaussian, Pendulum, QuadraticCost, TimeCost, Uniform
    from minilink.core.distributions import Particles
    from minilink.core.fields import OutputField, QuadraticField
    from minilink.core.geometry import Box, Sphere, from_waypoints
    from minilink.core.sets import (
        BallSet,
        BoxInputSet,
        BoxSet,
        CallableSet,
        SingletonSet,
    )
    from minilink.planning.spatial import ReferenceTrack

    plant = Pendulum()
    quadratic = QuadraticCost.from_system(plant, x_bar=np.array([1.0, 0.0]))
    V = QuadraticField([0.1, -0.1], [[2.0, 0.3], [0.3, 1.0]])
    schedule = QuadraticField(
        [0.0, 0.0], np.stack([np.eye(2), 3.0 * np.eye(2)]), t=np.array([0.0, 1.0])
    )
    disc = Sphere([0.0, 1.0], 0.5)
    wall = Box([1.0, -1.0], [2.0, 1.0])
    path = from_waypoints([[0.0, 0.0], [1.0, 0.0], [2.0, 1.0]])
    box = BoxSet([-1.0, -2.0], [1.0, 2.0])
    ball = BallSet([0.0, 0.5], 1.5)

    def cost_call(cost, params, xp):
        x, u = xp.asarray([0.3, -0.2]), xp.asarray([0.4])
        return xp.stack(
            [
                xp.asarray(cost.g(x, u, 0.1, params), dtype=float),
                xp.asarray(cost.h(x, 0.1, params), dtype=float),
            ]
        )

    def set_call(set_, params, xp):
        return set_.margin(xp.asarray([0.3, -0.2]), 0.0, params)

    def input_set_call(set_, params, xp):
        return set_.margin(xp.asarray([0.4]), xp.asarray([0.3, -0.2]), 0.0, params)

    def shape_call(shape, params, xp):
        return xp.stack([shape.sdf(xp.asarray([0.3, -0.2]), 0.0, params)])

    def path_call(path, params, xp):
        return xp.stack([path.distance(xp.asarray([0.3, 0.2]), 0.0, params)])

    def corridor_call(track, params, xp):
        return xp.stack([track.corridor_margin(xp.asarray([0.3, 0.2]), 0.0, params)])

    def law_call(law, params, xp):
        if xp is np:
            return law.sample(7, 3, params)
        import jax

        return law.sample(jax.random.PRNGKey(7), 3, params)

    return [
        ("QuadraticCost", quadratic, cost_call),
        ("TimeCost", TimeCost([1.0, 0.0], radius=0.5), cost_call),
        ("SumCost", quadratic + 2.0 * QuadraticCost.from_system(plant), cost_call),
        ("Set.as_cost", box.as_cost(weight=3.0), cost_call),
        ("Field.as_cost", V.as_cost(weight=2.0), cost_call),
        ("Field.as_terminal_cost", V.as_terminal_cost(weight=2.0), cost_call),
        ("Field schedule.as_cost", schedule.as_cost(), cost_call),
        ("Field.as_set", V.as_set(lower=0.1, upper=2.0), set_call),
        ("Field.as_input_set", V.as_input_set(upper=2.0), input_set_call),
        (
            "OutputField.as_input_set",
            OutputField(plant, "y", 1).as_input_set(lower=-1.0, upper=2.0),
            input_set_call,
        ),
        ("Sphere", disc, shape_call),
        ("Box", wall, shape_call),
        ("Union", disc | wall, shape_call),
        ("Inflated", wall.inflate(0.2), shape_call),
        ("PolylinePath", path, path_call),
        ("ReferenceTrack", ReferenceTrack(path, half_width=0.4), corridor_call),
        ("BoxSet", box, set_call),
        ("BallSet", ball, set_call),
        ("SingletonSet", SingletonSet([0.3, 0.0]), set_call),
        ("IntersectionSet", box & ball, set_call),
        ("BoxInputSet", BoxInputSet(BoxSet([-1.0], [1.0])), input_set_call),
        (
            "IntersectionInputSet",
            BoxInputSet(BoxSet([-1.0], [1.0])) & V.as_input_set(upper=2.0),
            input_set_call,
        ),
        (
            "CallableSet",
            CallableSet(lambda z, t, p: p["r"] - z @ z, params={"r": np.asarray(1.0)}),
            set_call,
        ),
        ("Gaussian", Gaussian([0.0, 1.0], [1.0, 0.5]), law_call),
        (
            "Gaussian(cov=)",
            Gaussian([0.0, 1.0], cov=[[1.0, 0.3], [0.3, 0.5]]),
            law_call,
        ),
        ("Uniform", Uniform([-1.0, 0.0], [1.0, 2.0]), law_call),
        ("Particles", Particles([[0.0, 0.0], [1.0, 2.0], [3.0, 1.0]]), law_call),
    ]


CASES = [(name, None, system_call) for name in public_systems()] + other_cases()


def case_of(name, obj, call):
    return (build_system(name) if obj is None else obj), call


@pytest.mark.parametrize(("name", "obj", "call"), CASES, ids=[c[0] for c in CASES])
def test_params_none_reads_the_defaults_and_twice_is_the_same(name, obj, call):
    obj, call = case_of(name, obj, call)
    assert isinstance(obj.params, dict), f"{name}.params is {type(obj.params).__name__}"
    assert str(obj)

    first = np.asarray(call(obj, None, np))
    with_defaults = np.asarray(call(obj, obj.params, np))
    again = np.asarray(call(obj, None, np))

    np.testing.assert_allclose(with_defaults, first, rtol=1e-12, atol=1e-15)
    np.testing.assert_array_equal(again, first)


@pytest.mark.parametrize(("name", "obj", "call"), CASES, ids=[c[0] for c in CASES])
def test_a_composites_tree_is_a_param_tree(name, obj, call):
    # A tree of parts (a composite, a diagram, a sum) may hold one part twice: JAX
    # reads it once only as a ParamTree
    obj, _ = case_of(name, obj, call)
    if not holds_own_tree(obj):
        assert isinstance(obj.params, ParamTree), f"{name}.params is a plain dict"


@pytest.mark.jax
@pytest.mark.parametrize(("name", "obj", "call"), CASES, ids=[c[0] for c in CASES])
def test_jax_agrees_and_a_float_leaf_has_a_gradient(name, obj, call):
    pytest.importorskip("jax")
    from minilink.core.backends import ensure_jax_x64

    jax = ensure_jax_x64()
    jnp = jax.numpy

    obj, call = case_of(name, obj, call)
    params = obj.params

    # The same numbers on JAX (a law's draws are the key's backend's, not compared)
    on_jax = np.asarray(call(obj, None, jnp))
    if "Gaussian" not in name and name not in ("Uniform", "Particles"):
        np.testing.assert_allclose(
            on_jax, np.asarray(call(obj, None, np)), rtol=1e-9, atol=1e-12
        )

    # A gradient through the first float leaf, finite
    leaves = [
        (keys, leaf)
        for keys, leaf in flatten(params)
        if np.issubdtype(np.asarray(leaf).dtype, np.floating)
    ]
    if not leaves:
        return
    keys, leaf = leaves[0]

    def total(value):
        return jnp.sum(call(obj, with_leaf(params, keys, value), jnp))

    grad = jax.grad(total)(jnp.asarray(leaf, dtype=float))
    assert np.all(np.isfinite(np.asarray(grad))), f"{name}: d/d{'.'.join(keys)}"


def test_a_law_moves_with_its_numbers_and_its_mean_follows():
    from minilink.core.distributions import Gaussian, Particles, Uniform

    for law, moved, mean in (
        (
            Gaussian(np.zeros(2), np.ones(2)),
            {"mean": np.ones(2)},
            np.ones(2),
        ),
        (
            Uniform([0.0], [1.0]),
            {"lower": np.array([2.0]), "upper": np.array([3.0])},
            np.array([2.5]),
        ),
        (Particles(np.zeros((3, 1))), {"points": np.ones((3, 1))}, np.ones(1)),
    ):
        spread = {key: value for key, value in law.params.items() if key not in moved}
        for key, value in moved.items():
            law.params[key] = value

        np.testing.assert_array_equal(law.mean, mean)
        for key, value in spread.items():
            np.testing.assert_array_equal(law.params[key], value)


# A set's margin takes its member first, then the arguments it depends on (CONSTITUTION §2,
# one signature): a member of the wrong size is refused, never broadcast into other numbers
@pytest.mark.parametrize("backend", ["numpy", "jax"])
def test_a_set_refuses_a_member_of_the_wrong_size(backend):
    from minilink.core.sets import BallSet, BoxSet, SingletonSet

    if backend == "jax":
        jax = pytest.importorskip("jax")
        xp = jax.numpy
    else:
        xp = np
    plant = minilink.Pendulum()
    x, u = xp.zeros(2), xp.zeros(1)

    # The member first: the input box's two margins, the state box's four
    assert plant.input_box.margin(u, x).shape == (2,)
    assert plant.state.box.margin(x).shape == (4,)

    # The model's order on an input set, (x, u), was four numbers of nothing
    with pytest.raises(ValueError, match="takes its member first, margin\\(u, x, t\\)"):
        plant.input_box.margin(x, u)
    with pytest.raises(ValueError, match="of size 2; got a vector of size 1"):
        plant.state.box.margin(u)
    with pytest.raises(ValueError, match="the ball holds vectors, of size 2"):
        BallSet([0.0, 0.0], 1.0).margin(xp.zeros(3))
    with pytest.raises(ValueError, match="the singleton holds a vector, of size 2"):
        SingletonSet([0.0, 0.0]).margin(u)

    # Under jit the sizes are static: the right member traces, the wrong one is refused
    if backend == "jax":
        box = BoxSet([-1.0, -1.0], [1.0, 1.0])
        assert jax.jit(box.margin)(x).shape == (4,)
        with pytest.raises(ValueError, match="takes its member first"):
            jax.jit(box.margin)(u)
