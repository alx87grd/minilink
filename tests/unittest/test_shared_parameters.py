"""A part two holders hold (DESIGN §4, "Parameters", rule 2): stored once at its first path, filled before equations run."""

import copy
import json
import re

import numpy as np
import pytest

from minilink import (
    DynamicSystem,
    Pendulum,
    PlanningProblem,
    QuadraticCost,
    System,
    Uniform,
)
from minilink.blocks import Step
from minilink.core.backends import array_module
from minilink.core.fields import OutputField
from minilink.core.params import (
    lookup,
    prune,
    require_complete,
    require_first,
    shared_paths,
    tied,
    tree_digest,
    with_leaf,
)
from minilink.planning.evaluator import tunes

# The cart's boxes are open and its plan reads a law's mean: both are announced
pytestmark = [
    pytest.mark.filterwarnings("ignore:the state or input box has no finite bound"),
    pytest.mark.filterwarnings(
        "ignore:TrajectoryOptimizationPlanner is a deterministic"
    ),
]

# The pieces: the table of a tree's shared parts, and the tie


def test_the_table_maps_each_other_path_to_its_first_and_the_tie_copies_it():
    inner = {"s": np.array([1.0])}
    plant = {"k": np.array([1.0]), "terrain": inner}
    track = {"width": np.array([2.0]), "terrain": inner}
    view = {
        "controller": {"path": track, "empty": {}},
        "U": {"field": plant},
        "cost": {"T": {"path": track}, "empty": {}},
        "plant": plant,
        "x0": np.zeros(2),
    }

    # The walk: plant, cost, the sets, then the other entries; an empty dict is no part
    shared = shared_paths(view)
    assert shared == {
        ("cost", "T", "path", "terrain"): ("plant", "terrain"),
        ("U", "field"): ("plant",),
        ("controller", "path"): ("cost", "T", "path"),
    }
    assert list(shared) == [
        ("cost", "T", "path", "terrain"),
        ("U", "field"),
        ("controller", "path"),
    ]
    assert list(view) == ["controller", "U", "cost", "plant", "x0"]

    # A share inside a share: met once, under its first holder
    nested = {"cost": {"a": inner}, "X": {"b": track}, "U": {"b": track}}
    assert shared_paths(nested) == {
        ("X", "b", "terrain"): ("cost", "a"),
        ("U", "b"): ("X", "b"),
    }

    # Prune + tie: secondary slots hold {} and are filled in topological order
    pruned_nested = prune(nested, shared_paths(nested))
    assert pruned_nested == {
        "cost": {"a": inner},
        "X": {"b": {"width": np.array([2.0]), "terrain": {}}},
        "U": {"b": {}},
    }
    # Ensure nested still has its live dicts untouched
    assert nested["U"]["b"] is track and nested["X"]["b"]["terrain"] is inner
    out = tied(pruned_nested, shared_paths(nested))
    assert (
        out["U"]["b"] is out["X"]["b"] and out["X"]["b"]["terrain"] is out["cost"]["a"]
    )
    np.testing.assert_array_equal(out["U"]["b"]["terrain"]["s"], [1.0])
    np.testing.assert_array_equal(out["U"]["b"]["width"], [2.0])

    # A path through an other path is refused, naming the final home transitively
    require_first("plant.k", shared)
    with pytest.raises(ValueError, match="'U.field.k' is 'plant.k'"):
        require_first("U.field.k", shared)
    nested_shared = shared_paths(nested)
    with pytest.raises(ValueError, match="'U.b.terrain.s' is 'cost.a.s'"):
        require_first("U.b.terrain.s", nested_shared)


@pytest.mark.optional
@pytest.mark.jax
def test_the_tie_runs_under_jit():
    jax = pytest.importorskip("jax")
    plant = {"k": np.array([1.0])}
    shared = shared_paths({"plant": plant, "U": {"field": plant}})

    @jax.jit
    def read(tree):
        tree = tied(tree, shared)
        return tree["U"]["field"]["k"] * 10.0 + tree["plant"]["k"]

    tree = {"plant": {"k": np.array([2.0])}, "U": {"field": {"k": np.array([5.0])}}}
    np.testing.assert_array_equal(read(tree), [22.0])


# The cart: m ẍ = u, the power P = k u ẋ a limit and a cost term on the plant itself


class Cart(DynamicSystem):
    """``m ẍ = u``, with the power ``P = k u ẋ`` on the port ``"power"`` and ``F = k x`` on ``"spring"``."""

    def __init__(self):
        super().__init__(state_dim=2, input_dim=1, output_dim=2)
        self.params = {"m": 1.0, "k": 1.0}
        self.add_output_port("power", function=self.power, labels=["P"])
        self.add_output_port("spring", function=self.spring, labels=["F"])

    def f(self, x, u, t=0.0, params=None):
        params = self.params if params is None else params
        xp = array_module(x, u)
        return xp.stack([x[1], u[0] / params["m"]])

    def power(self, x, u, t=0.0, params=None):
        params = self.params if params is None else params
        xp = array_module(x, u)
        return xp.stack([params["k"] * u[0] * x[1]])

    def spring(self, x, u, t=0.0, params=None):
        params = self.params if params is None else params
        xp = array_module(x)
        return xp.stack([params["k"] * x[0]])


def cart_problem(field_system=None, **fields):
    """The cart from rest toward ``x̄ = 2``: ``J = ‖x − x̄‖²_Q + R u² + P``, ``U = {P ≤ 5}``, both on the power of ``field_system`` (the plant by default)."""
    cart = Cart()
    power = OutputField(cart if field_system is None else field_system, "power", "P")
    cost = QuadraticCost.from_system(cart, x_bar=np.array([2.0, 0.0])) + power.as_cost()
    U = power.as_input_set(upper=5.0)
    return PlanningProblem(cart, x0=np.zeros(2), cost=cost, horizon=1.0, U=U, **fields)


def cart_evaluator(problem=None, backend="numpy"):
    """The cart pushed by a step input of 3 for 1 s, ``dt = 0.01``."""
    problem = cart_problem() if problem is None else problem
    push = Step(final_value=[3.0], step_time=0.0)
    return problem.compile(push, dt=0.01, backend=backend)


CART_PATHS = [("plant",), ("U", "field"), ("cost", "FieldCost", "field")]
BACKENDS = ["numpy", pytest.param("jax", marks=[pytest.mark.optional, pytest.mark.jax])]


@pytest.mark.parametrize("backend", BACKENDS)
def test_a_pruned_tree_holds_each_part_once_and_refuses_other_paths(backend):
    J = cart_evaluator(backend=backend)
    assert J.shared_params == {
        ("cost", "FieldCost", "field"): ("plant",),
        ("U", "field"): ("plant",),
    }
    assert J.params["U"]["field"] == {}
    assert J.params["cost"]["FieldCost"]["field"] == {}

    # The defaults: J = 18.95, the power's margin 5 − 9 = −4
    report = J.evaluate()
    np.testing.assert_allclose(
        [report.J[0], report.feasibility_margin[0]], [18.95, -4.0]
    )

    # k = 3 written at the first path: the cost and the limit follow
    p = J.params
    p["plant"]["k"] = 3.0
    report = J.evaluate(p)
    np.testing.assert_allclose(
        [report.J[0], report.feasibility_margin[0]], [27.95, -22.0], atol=1e-9
    )
    np.testing.assert_allclose(
        J(with_leaf(J.params, "plant.k", np.asarray(3.0))), 27.95, atol=1e-8
    )

    # Writing into a pruned slot is refused, naming the first path
    for path in (("U", "field"), ("cost", "FieldCost", "field")):
        bad = J.params
        lookup(bad, path)["k"] = 3.0
        with pytest.raises(ValueError, match="is 'plant.k'"):
            J.evaluate(bad)
        with pytest.raises(ValueError, match="is 'plant.k'"):
            J(with_leaf(J.params, (*path, "k"), np.asarray(3.0)))


@pytest.mark.optional
@pytest.mark.jax
def test_the_gradient_of_a_shared_number_is_summed_at_its_first_path():
    jax = pytest.importorskip("jax")
    J = cart_evaluator(backend="jax")

    # dJ/dk = 4.5 by central differences, every use summed at plant.k, {} elsewhere
    h = 1e-5
    up = J(with_leaf(J.params, "plant.k", np.asarray(1.0 + h)))
    down = J(with_leaf(J.params, "plant.k", np.asarray(1.0 - h)))
    dJ = jax.grad(J)(J.params)
    np.testing.assert_allclose(dJ["plant"]["k"], (up - down) / (2 * h), rtol=1e-6)
    np.testing.assert_allclose(dJ["plant"]["k"], 4.5, rtol=1e-6)
    assert dJ["U"]["field"] == {} == dJ["cost"]["FieldCost"]["field"]

    # Plain-dict unpack works natively under jax.grad
    dJ_unpacked = jax.grad(J)({**J.params, "t0": np.asarray(0.0)})
    np.testing.assert_allclose(dJ_unpacked["plant"]["k"], 4.5, rtol=1e-6)

    # The program over the first path: one entry of z, the same gradient
    program = J.program(wrt=["plant.k"])
    assert program.n_z == 1
    np.testing.assert_allclose(program.grad_J(program.z0), [4.5], rtol=1e-6)


def test_an_entry_named_through_another_path_is_refused():
    J = cart_evaluator()
    message = (
        "'U.field.k' is 'plant.k': the field holds the plant's numbers. Name "
        "'plant.k', or build the field on copy.deepcopy(plant) to give it its own."
    )
    with pytest.raises(ValueError, match=re.escape(message)):
        J.program(wrt=["U.field.k"])
    with pytest.raises(ValueError, match="'cost.FieldCost.field.k' is 'plant.k'"):
        J.program(wrt=["plant.k"], bounds={"cost.FieldCost.field.k": (0.0, 2.0)})
    with pytest.raises(ValueError, match=re.escape(message)):
        J.unpack(np.array([3.0]), ["U.field.k"])
    with pytest.raises(ValueError, match=re.escape(message)):
        J.pack(J.params, ["U.field.k"])
    with pytest.raises(ValueError, match=re.escape(message)):
        cart_problem(distributions={"U": {"field": {"k": Uniform(0.5, 1.5)}}})


@pytest.mark.parametrize("backend", BACKENDS)
def test_a_program_on_a_plant_leaf_charges_a_failure_at_the_costs_moved_numbers(
    backend,
):
    # Finite boxes and the failure switch: the failure charge reads the cost's k
    problem = cart_problem(penalize_failure=True)
    problem.sys.inputs["u"].lower = np.array([-5.0])
    problem.sys.inputs["u"].upper = np.array([5.0])
    problem.sys.state.lower = np.array([-10.0, -10.0])
    problem.sys.state.upper = np.array([10.0, 10.0])
    J = cart_evaluator(problem, backend=backend)

    # plant.k moves the cost's copy: the program and J read the same charge
    program = J.program(wrt=["plant.k"])
    direct = J(with_leaf(J.params, "plant.k", np.asarray(3.0)))
    np.testing.assert_allclose(program.J(np.array([3.0])), direct, rtol=1e-12)
    np.testing.assert_allclose(direct, 441.4993, atol=1e-4)


def test_a_law_at_another_path_is_refused_on_a_step_problem_too():
    problem = cart_problem().discretize(0.1)
    with pytest.raises(ValueError, match="'U.field.k' is 'plant.k'"):
        problem.replace(distributions={"U": {"field": {"k": Uniform(0.5, 1.5)}}})


def test_a_law_on_a_plant_leaf_moves_the_limits_copy_in_every_draw():
    problem = cart_problem(distributions={"plant": {"k": Uniform(0.5, 1.5)}})

    # The realization and one draw carry the plant's draws at the limit's path too
    tree = problem.realize(3, 4)
    np.testing.assert_array_equal(tree["U"]["field"]["k"], tree["plant"]["k"])
    np.testing.assert_array_equal(
        tree["cost"]["FieldCost"]["field"]["k"], tree["plant"]["k"]
    )
    draw = problem.sample_params(5)
    assert draw["U"]["field"]["k"] == draw["plant"]["k"]
    assert problem.sys.params["k"] == 1.0  # the parts untouched

    # The margin of P ≤ 5 follows each trial's k: 5 − 9 k
    report = cart_evaluator(problem).evaluate(n_trials=4, key=3)
    np.testing.assert_allclose(
        report.feasibility_margin, 5.0 - 9.0 * tree["plant"]["k"]
    )


def test_a_field_on_another_system_has_its_own_first_path():
    # The limit on a deep copy of the plant, mismatched on purpose: k = 2 there
    model = copy.deepcopy(Cart())
    model.params["k"] = 2.0
    J = cart_evaluator(cart_problem(field_system=model))
    assert J.shared_params == {("U", "field"): ("cost", "FieldCost", "field")}

    # An edit of the plant's k does not reach the model's limit
    p = copy.deepcopy(J.params)
    p["plant"]["k"] = 3.0
    np.testing.assert_allclose(J.evaluate(p).feasibility_margin, [5.0 - 9.0 * 2.0])


def test_a_problem_with_no_shared_part_keeps_its_tree_and_digest():
    plant = Pendulum()
    problem = PlanningProblem(
        plant, x0=[0.3, 0.0], cost=QuadraticCost.from_system(plant), horizon=0.5
    )
    J = problem.compile(Step(final_value=[0.0]), dt=0.05, backend="numpy")
    assert J.shared_params == {}
    assert list(J.params) == [
        "controller",
        "plant",
        "cost",
        "X",
        "U",
        "x0",
        "t0",
        "discount_rate",
    ]
    assert tree_digest(copy.deepcopy(J.params)) == tree_digest(J.params)

    # A shared tree's digest reads the values only: one dict or two copies alike
    shared = cart_evaluator().params
    split = {key: copy.deepcopy(value) for key, value in shared.items()}
    assert split["U"]["field"] is not split["plant"]
    assert tree_digest(split) == tree_digest(shared)
    assert tree_digest(copy.deepcopy(shared)) == tree_digest(shared)


@pytest.mark.optional
@pytest.mark.jax
def test_a_law_on_the_mass_keeps_one_trial_axis_and_the_gradient_at_k():
    pytest.importorskip("jax")
    problem = cart_problem(distributions={"plant": {"m": Uniform(0.8, 1.2)}})
    J = cart_evaluator(problem, backend="jax")

    report = J.evaluate(n_trials=5, key=1)
    assert report.J.shape == (5,) and report.feasibility_margin.shape == (5,)

    # dJ/dk over the draws, by the program's gradient and by central differences
    program = J.program(wrt=["plant.k"], n_trials=5, key=1)
    h = 1e-5
    up = J(with_leaf(J.params, "plant.k", np.asarray(1.0 + h)), key=1, n_trials=5)
    down = J(with_leaf(J.params, "plant.k", np.asarray(1.0 - h)), key=1, n_trials=5)
    np.testing.assert_allclose(
        program.grad_J(program.z0), [(up - down) / (2 * h)], rtol=1e-6
    )


@pytest.mark.optional
@pytest.mark.jax
def test_a_tree_rebuilt_by_tree_map_or_json_keeps_its_plain_shape():
    jax = pytest.importorskip("jax")
    J = cart_evaluator(backend="jax")

    # Plain dicts: tree_map and JSON round-trips preserve the pruned structure
    rebuilt = jax.tree_util.tree_map(lambda leaf: leaf, J.params)
    assert rebuilt["U"]["field"] == {}
    rebuilt["plant"]["k"] = np.asarray(3.0)
    np.testing.assert_allclose(J(rebuilt), 27.95, atol=1e-8)

    roundtrip = json.loads(
        json.dumps(jax.tree_util.tree_map(lambda x: np.asarray(x).tolist(), J.params))
    )
    roundtrip["plant"]["k"] = 3.0
    np.testing.assert_allclose(J(roundtrip), 27.95, atol=1e-8)

    rebuilt["U"]["field"]["k"] = np.asarray(3.0)
    with pytest.raises(ValueError, match="'U.field.k' is 'plant.k'"):
        J(rebuilt)


# The planners, the step tools and the RL environment


def cart_planner(problem=None):
    """Direct collocation on the cart, a few knots and iterations."""
    from minilink.planning.trajectory_optimization.planner import (
        TrajectoryOptimizationPlanner,
    )

    problem = cart_problem() if problem is None else problem
    return TrajectoryOptimizationPlanner(
        problem, n_steps=5, backend="jax", options={"maxiter": 10}
    )


@pytest.mark.optional
@pytest.mark.jax
def test_a_planners_pruned_tree_and_face_read_the_first_path():
    pytest.importorskip("jax")
    from minilink import Optimizer

    planner = cart_planner()
    pv = planner.compile()
    for tree in (planner.params, pv.params):
        assert tree["U"]["field"] == {}
        assert tree["cost"]["FieldCost"]["field"] == {}
    assert pv.shared_params == {
        ("cost", "FieldCost", "field"): ("plant",),
        ("U", "field"): ("plant",),
    }

    # Editing plant.k works across pv.merged, pv.solve, planner.solve, and solution round-trip
    edited = with_leaf(pv.params, "plant.k", np.asarray(3.0))
    assert pv.merged(edited)["plant"]["k"] == 3.0
    z, status = pv.solve(edited)
    sol = pv.solution(z, edited, status)
    assert sol.params["U"]["field"] == {}
    assert sol.problem.U.params["field"]["k"] == 3.0
    assert planner.solve(params=sol.params).problem.U.params["field"]["k"] == 3.0

    # Writing into a pruned slot is refused
    with pytest.raises(ValueError, match="'U.field.k' is 'plant.k'"):
        pv.merged(with_leaf(pv.params, "U.field.k", np.asarray(3.0)))

    # Standalone Optimizer on transcribe_jax + reconstruct_result with program.params
    program = planner.transcription.transcribe(cart_problem(), backend="jax")
    assert program.params["U"]["field"] == {}
    opt = Optimizer(program, z0=np.zeros(program.n_z))
    opt_p = opt.params
    opt_p["plant"]["k"] = 3.0
    res = opt.solve(params=opt_p)
    traj = planner.transcription.reconstruct_result(
        res, problem=cart_problem(), backend="jax", params=opt_p
    )
    assert traj.n_samples == 6


@pytest.mark.optional
@pytest.mark.jax
def test_mppis_tree_holds_a_shared_part_once():
    pytest.importorskip("jax")
    from minilink.planning import MPPIPlanner

    cart = Cart()
    cart.inputs["u"].lower = np.array([-5.0])
    cart.inputs["u"].upper = np.array([5.0])
    X = OutputField(cart, "spring", "F").as_set(upper=10.0)
    problem = PlanningProblem(
        cart,
        x0=np.zeros(2),
        cost=QuadraticCost.from_system(cart),
        horizon=0.5,
        X=X,
        U=cart.input_box,
    )
    planner = MPPIPlanner(problem, dt=0.1, n_rollouts=8)
    tree = planner.params
    assert tree["X"]["field"] == {}
    pv = planner.compile()
    assert pv.shared_params == {("X", "field"): ("plant",)}
    p = planner.params
    p["plant"]["k"] = 2.0
    z, status = pv.solve(p)
    fan = pv.samples(p, z, n_shown=4)
    assert fan["plan"].shape == (6, 2)
    sol = pv.solution(z, p, status)
    assert sol.params["X"]["field"] == {}
    assert sol.problem.X.params["field"]["k"] == 2.0


@pytest.mark.optional
@pytest.mark.jax
def test_a_routed_tree_keeps_an_edit_at_the_plant():
    pytest.importorskip("jax")

    # The problem's setter: the limit, routed after the plant, writes the same k
    problem = cart_problem()
    problem.params = with_leaf(copy.deepcopy(problem.params), "plant.k", 3.0)
    assert problem.sys.params["k"] == 3.0 == problem.U.params["field"]["k"]

    # A solve at a tree: the problem it solved holds k = 3, the planner's stays
    planner = cart_planner()
    tree = with_leaf(planner.params, "plant.k", np.asarray(3.0))
    solution = planner.solve(params=tree)
    assert solution.problem.sys.params["k"] == 3.0
    assert solution.problem.U.params["field"]["k"] == 3.0
    assert planner.problem.sys.params["k"] == 1.0


@pytest.mark.optional
@pytest.mark.jax
def test_a_stochastic_planners_limits_read_the_laws_mean():
    pytest.importorskip("jax")
    problem = cart_problem(distributions={"plant": {"k": Uniform(2.5, 3.5)}})
    planner = cart_planner(problem)

    # The planner's tree is a pruned copy: the plant at its design point, secondary slots {}
    tree = planner.params
    assert tree["plant"]["k"] == 3.0
    assert tree["U"]["field"] == {}
    assert problem.sys.params["k"] == 1.0

    # Solving at planner.params or pv.params keeps k = 3.0 at the limit too
    pv = planner.compile()
    assert pv.problem_at(planner.params).U.params["field"]["k"] == 3.0
    bad = planner.params
    bad["U"]["field"]["k"] = 4.0
    with pytest.raises(ValueError, match="'U.field.k' is 'plant.k'"):
        planner.solve(params=bad)


@pytest.mark.optional
@pytest.mark.jax
def test_an_edit_of_a_stochastic_planners_tree_reaches_its_face():
    pytest.importorskip("jax")
    problem = cart_problem(distributions={"plant": {"k": Uniform(2.5, 3.5)}})
    planner = cart_planner(problem)
    problem.U.params["upper"] = 0.5
    problem.cost.params["FieldCost"]["weight"] = 7.0
    defaults = planner.compile().params
    assert defaults["U"]["upper"] == 0.5
    assert defaults["cost"]["FieldCost"]["weight"] == 7.0
    assert defaults["U"]["field"] == {}


@pytest.mark.parametrize("backend", BACKENDS)
@pytest.mark.parametrize("transcription", ["collocation", "shooting"])
def test_a_stochastic_plan_holds_the_limit_at_the_laws_mean(transcription, backend):
    from minilink.core.sets import BoxSet
    from minilink.planning.trajectory_optimization.planner import (
        TrajectoryOptimizationPlanner,
    )
    from minilink.planning.trajectory_optimization.shooting import (
        ShootingTranscription,
    )

    # The cart toward x̄ = 2 under P = k u ẋ ≤ 0.5, k ~ U(2.5, 3.5)
    cart = Cart()
    power = OutputField(cart, "power", "P")
    cost = QuadraticCost.from_system(
        cart, R=1e-4 * np.eye(1), x_bar=np.array([2.0, 0.0])
    )
    problem = PlanningProblem(
        cart,
        x0=np.zeros(2),
        cost=cost,
        horizon=1.0,
        X=BoxSet([-10.0, -10.0], [10.0, 10.0]),
        U=power.as_input_set(upper=0.5),
        distributions={"plant": {"k": Uniform(2.5, 3.5)}},
    )
    if transcription == "shooting":
        grid = {"transcription": ShootingTranscription(n_steps=10)}
    else:
        grid = {"n_steps": 10}
    planner = TrajectoryOptimizationPlanner(
        problem, backend=backend, options={"maxiter": 100}, **grid
    )

    # The plan's power at the design point k = 3 rides the limit
    plan = planner.solve().trajectory
    power_at_mean = 3.0 * plan.u[0] * plan.x[1]
    assert np.max(power_at_mean) == pytest.approx(0.5, abs=1e-3)


def test_a_law_on_the_plant_moves_every_step_tool():
    from minilink.planning.environment import RolloutEnvironment
    from minilink.planning.planner import step_evaluation
    from minilink.planning.step_model import step_model_of

    problem = cart_problem(distributions={"plant": {"k": Uniform(2.5, 3.5)}})
    stepped = problem.discretize(0.1)

    # The step problem's draws, at the limit's path too
    tree = stepped.realize(2, 3)
    np.testing.assert_array_equal(tree["U"]["field"]["k"], tree["plant"]["k"])

    # The step model's design point: the cost's copy of k at the law's mean
    model = step_model_of(stepped)
    assert model.params["cost"]["FieldCost"]["field"]["k"] == 3.0

    # The judge's margin of P ≤ 5 on each trial, as on the problem at that k
    def push(x, t):
        return np.array([3.0])

    report = step_evaluation(stepped, push, n_trials=3, key=2)
    for i, k in enumerate(tree["plant"]["k"]):
        fixed = cart_problem()
        fixed.sys.params["k"] = float(k)
        margin = step_evaluation(fixed.discretize(0.1), push).feasibility_margin
        np.testing.assert_allclose(report.feasibility_margin[i], margin[0])

    # The environment's reward at an episode's draw, as on the problem at that k
    env = RolloutEnvironment(problem, dt=0.1, reward="stage", backend="numpy")
    draw = env.sample_params(7)
    fixed = cart_problem()
    fixed.sys.params["k"] = float(draw["plant"]["k"])
    env_k = RolloutEnvironment(fixed, dt=0.1, reward="stage", backend="numpy")
    x, u = np.array([0.0, 1.0]), np.array([1.0])
    assert env.step(x, u, 0.0, None, draw)[2] == env_k.step(x, u, 0.0, None)[2]
    assert env.step(x, u, 0.0, None, draw)[2] != env.step(x, u, 0.0, None)[2]


# A track a lane keeper and the cost both read


class LaneKeeper(System):
    """``u = [1, −K (y − y_path(s))]``: a holonomic robot held on the path's lateral position."""

    def __init__(self, path):
        super().__init__()
        self.path = path
        self.params = {"path": path.params, "gain": 2.0}
        self.add_input_port("y", dim=2, nominal_value=np.zeros(2))
        self.add_output_port("u", dim=2, function=self.ctl, dependencies=("y",))

    def ctl(self, x, u, t=0.0, params=None):
        params = self.params if params is None else params
        xp = array_module(u)
        s, _ = self.path.project(u, params=params["path"])
        p_s = self.path.at(s, params=params["path"])
        return xp.stack([1.0 + 0.0 * u[0], -params["gain"] * (u[1] - p_s[1])])


def track_problem():
    """A holonomic robot along a straight track: the distance to it a cost, its corridor ``X``."""
    from minilink.core.geometry.paths import from_waypoints
    from minilink.dynamics.catalog.vehicles.steering import HolonomicMobileRobot
    from minilink.planning.spatial.collision import mount, point_probe
    from minilink.planning.spatial.track import ReferenceTrack

    robot = HolonomicMobileRobot()
    track = ReferenceTrack(from_waypoints([[0.0, 0.0], [10.0, 0.0]]), half_width=1.0)
    body = mount(point_probe(), on=robot)
    effort = QuadraticCost.from_system(robot, Q=np.zeros((2, 2)), R=0.1 * np.eye(2))
    cost = effort + track.distance_field(body).as_cost(weight=1.0)
    X = track.corridor_field(body).as_set()
    problem = PlanningProblem(robot, x0=[0.0, 0.5], cost=cost, horizon=1.0, X=X)
    return problem, track


TRACK = ("cost", "FieldCost", "field", "track")


def test_a_track_read_by_a_law_and_the_cost_has_its_first_path_under_the_cost():
    problem, track = track_problem()
    J = problem.compile(LaneKeeper(track.path), dt=0.05, backend="numpy")
    assert J.shared_params == {
        ("X", "field", "track"): TRACK,
        ("controller", "path"): (*TRACK, "path"),
    }

    # The law's tuning names the track under the cost
    leaf = next(iter(track.path.params))
    with pytest.raises(
        ValueError, match=f"'controller.path.{leaf}' is '{'.'.join(TRACK)}.path.{leaf}'"
    ):
        J.program(wrt=[f"controller.path.{leaf}"])

    # The pruned tree holds the track once under cost: secondary slots are {}
    p = J.params
    assert lookup(p, ("controller", "path")) == {}
    assert lookup(p, ("X", "field", "track")) == {}
    assert lookup(p, TRACK)["half_width"] == 1.0

    # An edit of the cost's track reaches the law and X
    p = with_leaf(p, (*TRACK, "half_width"), np.asarray(0.25))
    assert J.evaluate(p).feasibility_margin[0] == pytest.approx(-0.25)


@pytest.mark.optional
@pytest.mark.jax
def test_a_planners_track_has_its_first_path_under_the_cost():
    pytest.importorskip("jax")
    from minilink.planning.trajectory_optimization.planner import (
        TrajectoryOptimizationPlanner,
    )

    problem, _ = track_problem()
    planner = TrajectoryOptimizationPlanner(
        problem, n_steps=5, backend="jax", options={"maxiter": 10}
    )
    assert planner.compile().shared_params == {("X", "field", "track"): TRACK}


# The MPC: a port binds the first path, and its tree is its own


@pytest.mark.optional
@pytest.mark.jax
def test_an_mpc_port_at_the_plant_reaches_the_limits_and_another_is_refused():
    pytest.importorskip("jax")
    from minilink.control import ModelPredictiveController

    problem = cart_problem(distributions={"plant": {"k": Uniform(2.5, 3.5)}})
    planner = cart_planner(problem)
    mpc = ModelPredictiveController(planner, inputs={"x0": "y", "plant.k": "k"})
    assert list(mpc.inputs) == ["y", "k"]

    # One estimate on the port: the plant and its limit read it at the solve
    solve = mpc.subsystems["solve"]
    ports = np.concatenate([[0.0, 0.0], [2.0], mpc.pv.initial()])
    P, _ = solve.solve_inputs(np.zeros(0), ports, 0.0)
    assert tied(mpc.pv.merged(P), mpc.pv.shared_params)["U"]["field"]["k"] == 2.0

    with pytest.raises(ValueError, match="'U.field.k' is 'plant.k'"):
        ModelPredictiveController(planner, inputs={"x0": "y", "U.field.k": "k"})


@pytest.mark.optional
@pytest.mark.jax
def test_an_mpc_in_a_loop_keeps_its_models_numbers():
    pytest.importorskip("jax")
    from minilink.control import ModelPredictiveController

    # The model: a copy of the cart with k = 2, its limit on the copy; the plant k = 1
    model = Cart()
    model.params["k"] = 2.0
    power = OutputField(model, "power", "P")
    cost = QuadraticCost.from_system(model, x_bar=np.array([2.0, 0.0]))
    model_problem = PlanningProblem(
        model,
        x0=np.zeros(2),
        cost=cost + power.as_cost(),
        horizon=1.0,
        U=power.as_input_set(upper=5.0),
    )
    mpc = ModelPredictiveController(cart_planner(model_problem))
    J = cart_problem().compile(mpc % 0.2, backend="numpy")

    # PlanSolver holds its own pruned tree: the MPC's limits read its model, never the true plant
    assert J.params["controller"]["solve"]["U"]["field"] == {}
    assert all(
        first != ("plant",)
        for other, first in J.shared_params.items()
        if other[0] == "controller"
    )
    p = with_leaf(J.params, "plant.k", np.asarray(3.0))
    solve_p = tied(p, J.shared_params)["controller"]["solve"]
    assert tied(solve_p, mpc.pv.shared_params)["U"]["field"]["k"] == 2.0


@pytest.mark.optional
@pytest.mark.jax
def test_an_mpc_on_a_shared_track_binds_it_under_the_cost():
    pytest.importorskip("jax")
    from minilink.control import ModelPredictiveController
    from minilink.planning.trajectory_optimization.planner import (
        TrajectoryOptimizationPlanner,
    )

    problem, _ = track_problem()
    planner = TrajectoryOptimizationPlanner(
        problem, n_steps=5, backend="jax", options={"maxiter": 10}
    )
    at_cost = ".".join((*TRACK, "half_width"))
    mpc = ModelPredictiveController(planner, inputs={"x0": "y", at_cost: "w"})
    assert list(mpc.inputs) == ["y", "w"]
    with pytest.raises(ValueError, match=f"'X.field.track.half_width' is '{at_cost}'"):
        ModelPredictiveController(
            planner, inputs={"x0": "y", "X.field.track.half_width": "w"}
        )


# A diagram whose two blocks hold one part: the compiled tree holds it once


class SpringCart(DynamicSystem):
    """``ẍ = u − k x``: a cart on a spring, the spring a part of its numbers."""

    def __init__(self, spring):
        super().__init__(state_dim=2, input_dim=1, output_dim=2)
        self.params = {"spring": spring}

    def f(self, x, u, t=0.0, params=None):
        params = self.params if params is None else params
        xp = array_module(x, u, params["spring"]["k"])
        return xp.stack([x[1], u[0] - params["spring"]["k"] * x[0]])


class SpringLaw(System):
    """``u = −k x``: a second spring of the same ``k``, the law holding the cart's spring."""

    def __init__(self, spring):
        super().__init__()
        self.params = {"spring": spring}
        self.add_input_port("y", dim=2, nominal_value=np.zeros(2))
        self.add_output_port("u", dim=1, function=self.ctl, dependencies=("y",))

    def ctl(self, x, u, t=0.0, params=None):
        params = self.params if params is None else params
        xp = array_module(u, params["spring"]["k"])
        return xp.stack([-params["spring"]["k"] * u[0]])


@pytest.mark.parametrize("backend", BACKENDS)
def test_a_simulators_and_evaluators_pruned_tree_reaches_both_blocks(backend):
    from minilink.simulation.simulator import Simulator

    spring = {"k": 1.0}
    cart = SpringCart(spring)
    cart.x0 = np.array([1.0, 0.0])
    loop = SpringLaw(spring) @ cart
    sim = Simulator(loop, tf=1.0, dt=0.001, solver="rk4", backend=backend)
    assert sim.params["controller"]["spring"] == {}
    assert sim.evaluator.call_params() is None

    # ẍ = −2 k x with k = 2 in both blocks via with_leaf or item edit: x(t) = cos(2 t)
    p = with_leaf(sim.params, "plant.spring.k", 2.0)
    run = sim.solve(params=p)
    np.testing.assert_allclose(run.x[0, -1], np.cos(2.0), atol=1e-4)
    assert spring["k"] == 1.0

    # Writing into the pruned slot is refused
    bad = sim.params
    bad["controller"]["spring"]["k"] = 2.0
    with pytest.raises(ValueError, match="'controller.spring.k' is 'plant.spring.k'"):
        sim.solve(params=bad)

    # ev.jacobian and sys.jacobian differentiate the shared leaf once (total ∂ẍ/∂k = −2 x₀)
    x = np.array([1.0, 0.0])
    ev_jac = sim.evaluator.jacobian(
        "f", "params", x, np.zeros(0), 0.0, sim.evaluator.params
    )
    sys_jac = loop.jacobian(
        "f", "params", x, np.zeros(0), 0.0, method="jax" if backend == "jax" else "fd"
    )
    for jac in (ev_jac, sys_jac):
        np.testing.assert_allclose(jac["plant"]["spring"]["k"], [0.0, -2.0], atol=1e-6)
        assert "controller" not in jac


@pytest.mark.optional
@pytest.mark.jax
def test_diagram_evaluator_grad_batch_and_nested_problem_compile():
    jax = pytest.importorskip("jax")

    spring = {"k": 1.0}
    cart = SpringCart(spring)
    loop = SpringLaw(spring) @ cart
    ev = loop.compile(backend="jax")

    # jax.grad on ev.f gives total derivative −2 x₀ at plant.spring.k and {} at controller
    x = np.array([1.0, 0.0])
    g_ev = jax.grad(lambda p: ev.f(x, np.zeros(0), 0.0, p)[1])(ev.params)
    np.testing.assert_allclose(g_ev["plant"]["spring"]["k"], -2.0)
    assert g_ev["controller"]["spring"] == {}

    # rollout_batch sweeps both plant and controller together
    ks = np.array([0.5, 2.0])
    xs = ev.rollout_batch(
        np.tile(x, (2, 1)),
        t0=0.0,
        dt=0.002,
        n_steps=500,
        params=with_leaf(ev.params, "plant.spring.k", ks),
    )
    np.testing.assert_allclose(xs[:, -1, 0], [np.cos(1.0), np.cos(2.0)], atol=1e-4)

    # Nested inside ProblemEvaluator: loop_params pruned cleanly for ev on both backends
    problem = PlanningProblem(
        cart,
        x0=x,
        cost=QuadraticCost.from_system(cart),
        horizon=0.5,
    )
    for backend in ("numpy", "jax"):
        J = problem.compile(loop, dt=0.05, backend=backend)
        assert J.params["controller"]["spring"] == {}
        p = with_leaf(J.params, "plant.spring.k", np.asarray(2.0))
        val = J(p)
        assert np.isfinite(float(val))


@pytest.mark.parametrize("backend", BACKENDS)
def test_nested_diagram_sharing_track_with_cost_and_observer(backend):
    from minilink.core.diagram import DiagramSystem
    from minilink.core.geometry.paths import from_waypoints
    from minilink.dynamics.catalog.vehicles.steering import HolonomicMobileRobot
    from minilink.planning.spatial.collision import mount, point_probe
    from minilink.planning.spatial.track import ReferenceTrack

    robot = HolonomicMobileRobot()
    track = ReferenceTrack(from_waypoints([[0.0, 0.0], [10.0, 0.0]]), half_width=1.0)
    body = mount(point_probe(), on=robot)
    cost = QuadraticCost.from_system(robot, Q=np.zeros((2, 2)), R=0.1 * np.eye(2))
    cost = cost + track.distance_field(body).as_cost(weight=1.0)
    X = track.corridor_field(body).as_set()
    problem = PlanningProblem(robot, x0=[0.0, 0.5], cost=cost, horizon=0.2, X=X)

    # Diagram with two blocks (controller + observer) both holding track.path, also in cost
    diagram = DiagramSystem()
    diagram.add_subsystem(robot, "plant")
    diagram.add_subsystem(LaneKeeper(track.path), "controller")
    diagram.add_subsystem(LaneKeeper(track.path), "observer")
    diagram.connect("plant", "y", "controller", "y")
    diagram.connect("plant", "y", "observer", "y")
    diagram.connect("controller", "u", "plant", "u")

    J = problem.compile(diagram, dt=0.05, backend=backend)
    assert J.params["controller"]["path"] == {}
    assert J.params["observer"]["path"] == {}
    val = J(with_leaf(J.params, (*TRACK, "half_width"), np.asarray(0.5)))
    assert np.isfinite(float(val))


@pytest.mark.optional
@pytest.mark.jax
def test_pruned_tree_does_not_retrace_on_edited_values():
    pytest.importorskip("jax")
    J = cart_evaluator(backend="jax")
    p1 = with_leaf(J.params, "plant.k", np.asarray(2.0))
    p2 = with_leaf(J.params, "plant.k", np.asarray(3.0))
    J(J.params)
    J(p1)
    assert len(J.trials_fn) == 1
    np.testing.assert_allclose(J(p2), 27.95, atol=1e-8)
    assert len(J.trials_fn) == 1


def test_tunes_failure_cost_accepts_slash_separator():
    J = cart_evaluator(cart_problem(penalize_failure=True), backend="numpy")
    assert tunes(["plant/k"], "cost", J.shared_params)
    z = np.array([3.0])
    np.testing.assert_allclose(
        J.program(wrt=["plant/k"]).J(z), J.program(wrt=["plant.k"]).J(z)
    )


def test_three_hop_nested_pruned_slot_refuses_leaf_naming_first_path():
    d0 = {"a": np.array([1.0])}
    d1 = {"d0": d0}
    d2 = {"d1": d1}
    live = {
        "plant": {"d0": d0},
        "cost": {"d1": d1},
        "X": {"d2": d2},
        "controller": {"d2": d2},
    }
    shared = shared_paths(live)
    ref = prune(live, shared)
    bad = copy.deepcopy(ref)
    bad["controller"]["d2"] = {"d1": {"d0": {"a": np.array([9.0])}}}
    with pytest.raises(ValueError, match="'controller.d2.d1.d0.a' is 'plant.d0.a'"):
        require_complete(bad, ref, shared=shared)


# A collision body on the plant: the workspace fields hold its system's numbers


class TwoLinkArm(DynamicSystem):
    """``q̇ = u``, a planar arm of links ``l1``, ``l2``; its frame ``"tip"`` at the effector."""

    def __init__(self):
        super().__init__(state_dim=2, input_dim=2, output_dim=2)
        self.params = {"l1": 1.0, "l2": 1.0}

    def f(self, x, u, t=0.0, params=None):
        xp = array_module(u)
        return xp.asarray(u)

    def tf(self, x, u, t=0.0, params=None):
        from minilink.core.kinematics import translation

        params = self.params if params is None else params
        xp = array_module(x, params["l1"], params["l2"])
        l1 = params["l1"]
        l2 = params["l2"]

        # p = l1 (cos q1, sin q1) + l2 (cos(q1 + q2), sin(q1 + q2))
        px = l1 * xp.cos(x[0]) + l2 * xp.cos(x[0] + x[1])
        py = l1 * xp.sin(x[0]) + l2 * xp.sin(x[0] + x[1])

        return {"tip": translation(px, py, 0.0)}


def arm_problem(body_system=None, **fields):
    """The arm from ``q = 0`` (its tip at (2, 0)), a disc of 0.1 at the tip, an obstacle of 0.2 at (2.5, 0): ``X`` the free states, the clearance a running cost."""
    from minilink.planning import Scene, Sphere, mount
    from minilink.planning.spatial.collision import disc

    arm = TwoLinkArm()
    body = mount(disc(0.1), on=arm if body_system is None else body_system, frame="tip")
    scene = Scene(obstacles=[Sphere((2.5, 0.0), 0.2)])
    cost = QuadraticCost.from_system(arm) + scene.clearance_field(body).as_cost()
    X = scene.clearance_field(body).as_set()
    return PlanningProblem(arm, x0=np.zeros(2), cost=cost, horizon=1.0, X=X, **fields)


def arm_evaluator(problem=None, backend="numpy"):
    """The arm turned by ``q̇1 = 0.2`` for 1 s, ``dt = 0.05``: the tip leaves the obstacle."""
    problem = arm_problem() if problem is None else problem
    turn = Step(final_value=[0.2, 0.0], step_time=0.0)
    return problem.compile(turn, dt=0.05, backend=backend)


@pytest.mark.optional
@pytest.mark.jax
def test_the_gradient_of_a_link_length_reaches_the_clearance():
    jax = pytest.importorskip("jax")
    J = arm_evaluator(backend="jax")
    assert J.shared_params[("cost", "FieldCost", "field", "system")] == ("plant",)
    assert J.shared_params[("X", "field", "system")] == ("plant",)

    # dJ/dl2 by central differences, at plant.l2; the field's own path is {}
    h = 1e-5
    up = J(with_leaf(J.params, "plant.l2", np.asarray(1.0 + h)))
    down = J(with_leaf(J.params, "plant.l2", np.asarray(1.0 - h)))
    dJ = jax.grad(J)(J.params)
    assert abs(dJ["plant"]["l2"]) > 0.1
    np.testing.assert_allclose(dJ["plant"]["l2"], (up - down) / (2 * h), rtol=1e-6)
    assert dJ["X"]["field"]["system"] == {}

    # The margin: clearance 2.5 − (1 + l2) − 0.2 − 0.1 at the start, so −1 per metre of l2
    p = copy.deepcopy(J.params)
    p["plant"]["l2"] = 1.1
    np.testing.assert_allclose(J.evaluate(p).feasibility_margin, [0.1], atol=1e-9)


def test_a_law_on_a_link_length_moves_the_clearance_margin():
    problem = arm_problem(distributions={"plant": {"l2": Uniform(0.9, 1.1)}})

    # Each trial's body follows its plant: the margin 1.2 − l2
    tree = problem.realize(3, 4)
    np.testing.assert_array_equal(
        tree["X"]["field"]["system"]["l2"], tree["plant"]["l2"]
    )
    margins = arm_evaluator(problem).evaluate(n_trials=4, key=3).feasibility_margin
    np.testing.assert_allclose(margins, 1.2 - tree["plant"]["l2"], atol=1e-9)
    assert np.ptp(margins) > 0.01


@pytest.mark.optional
@pytest.mark.jax
def test_an_mpc_port_at_a_link_length_reaches_the_obstacle_limit():
    pytest.importorskip("jax")
    from minilink.control import ModelPredictiveController
    from minilink.planning.trajectory_optimization.planner import (
        TrajectoryOptimizationPlanner,
    )

    planner = TrajectoryOptimizationPlanner(
        arm_problem(), n_steps=5, backend="jax", options={"maxiter": 10}
    )
    mpc = ModelPredictiveController(planner, inputs={"x0": "y", "plant.l2": "l2"})

    # One estimate on the port: the plant and the body on it read it at the solve
    solve = mpc.subsystems["solve"]
    ports = np.concatenate([[0.0, 0.0], [0.8], mpc.pv.initial()])
    P, _ = solve.solve_inputs(np.zeros(0), ports, 0.0)
    assert (
        tied(mpc.pv.merged(P), mpc.pv.shared_params)["X"]["field"]["system"]["l2"]
        == 0.8
    )


def test_an_entry_at_the_bodys_path_is_refused_naming_the_plant():
    J = arm_evaluator()
    with pytest.raises(ValueError, match="'X.field.system.l2' is 'plant.l2'"):
        J.program(wrt=["X.field.system.l2"])


def test_a_body_on_a_copy_of_the_plant_keeps_its_own_numbers():
    model = copy.deepcopy(TwoLinkArm())
    model.params["l2"] = 1.1
    J = arm_evaluator(arm_problem(body_system=model))
    assert ("plant",) not in J.shared_params.values()

    # The plant's l2 does not reach the body: the margin reads the copy's 1.1
    p = copy.deepcopy(J.params)
    p["plant"]["l2"] = 0.9
    np.testing.assert_allclose(J.evaluate(p).feasibility_margin, [0.1], atol=1e-9)


@pytest.mark.optional
@pytest.mark.jax
def test_a_body_on_a_catalog_arm_reads_its_link_lengths_on_jax():
    pytest.importorskip("jax")
    from minilink.dynamics.catalog.manipulators.arms import TwoLinkManipulator
    from minilink.planning import Scene, Sphere, mount
    from minilink.planning.spatial.collision import disc

    arm = TwoLinkManipulator()
    body = mount(disc(0.1), on=arm, frame="link1")
    X = Scene(obstacles=[Sphere((2.5, 0.0), 0.2)]).clearance_field(body).as_set()
    cost = QuadraticCost.from_system(arm)
    problem = PlanningProblem(arm, x0=np.zeros(4), cost=cost, X=X, horizon=0.2)

    # The arm's frames on the tree's numbers, traced on JAX: both backends agree
    hold = Step(final_value=np.zeros(2), step_time=0.0)
    margins = [
        problem.compile(hold, dt=0.05, backend=backend).evaluate().feasibility_margin
        for backend in ("numpy", "jax")
    ]
    np.testing.assert_allclose(margins[1], margins[0], rtol=1e-12)
    np.testing.assert_allclose(margins[0], [2.2495], atol=1e-4)
