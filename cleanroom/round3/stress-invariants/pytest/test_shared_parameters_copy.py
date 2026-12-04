# A copy of tests/unittest/test_shared_parameters.py (dev-alex), run on both sides by run_unit_tests.sh.
#
# Two changes: NativeSampledSystem, which the prototype drops, imports when it exists; tools()
# builds each tool on its own, so a tool the prototype cannot build fails its own test only.
"""A part two holders hold (DESIGN §4, "Parameters", rule 2): one dict at every path, in every copy of the tree."""

import copy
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

try:
    from minilink.core.discrete.sampled_system import NativeSampledSystem
except ImportError:  # the prototype drops it (round 2, core 3f): its one test is skipped
    NativeSampledSystem = object
from minilink.core.fields import OutputField
from minilink.core.params import (
    ParamTree,
    held_twice,
    lookup,
    merge_known,
    require_named_once,
    tree_digest,
    with_leaf,
)

# The cart's boxes are open and its plan reads a law's mean: both are announced
pytestmark = [
    pytest.mark.filterwarnings("ignore:the state or input box has no finite bound"),
    pytest.mark.filterwarnings(
        "ignore:TrajectoryOptimizationPlanner is a deterministic"
    ),
]

# The pieces: a part held twice is one dict, and every tree function keeps it one


def test_a_part_held_twice_stays_one_dict_through_every_tree_function():
    inner = {"s": np.array([1.0])}
    plant = {"k": np.array([1.0]), "terrain": inner}
    track = {"width": np.array([2.0]), "terrain": inner}
    view = {"plant": plant, "U": {"field": plant}, "cost": {"path": track}}

    # An edit at any path is one write, the ground under the plant and the track too
    for path in ("plant.terrain.s", "U.field.terrain.s", "cost.path.terrain.s"):
        tree = with_leaf(view, path, np.array([9.0]))
        assert tree["U"]["field"] is tree["plant"]
        assert tree["cost"]["path"]["terrain"] is tree["plant"]["terrain"]
        np.testing.assert_array_equal(tree["cost"]["path"]["terrain"]["s"], [9.0])
    np.testing.assert_array_equal(inner["s"], [1.0])  # the parts untouched

    # The part given as one dict merges; given as two dicts, equal or not, it is refused
    merged = merge_known(view, copy.deepcopy(view))
    assert merged["U"]["field"] is merged["plant"]
    plain = copy.deepcopy(view)
    plain["U"]["field"] = copy.deepcopy(plain["plant"])
    with pytest.raises(ValueError, match="'U.field' and 'plant' hold one part"):
        merge_known(view, plain)
    with pytest.raises(ValueError, match="hold one part"):
        merge_known(view, {"plant": {"k": [2.0]}, "U": {"field": {"k": [2.0]}}})

    # Two names of one number, or of one part, in one list: refused
    require_named_once(view, ["plant.k", "cost.path.width"])
    with pytest.raises(ValueError, match="'U.field.k' and 'plant.k' are one number"):
        require_named_once(view, ["plant.k", "U.field.k"])
    with pytest.raises(ValueError, match="'plant' names a part"):
        require_named_once(view, ["plant", "U.field"])

    # A path that names no number: refused, naming the path and the entries there
    with pytest.raises(KeyError, match=re.escape("'plant.kk' names no number")):
        require_named_once(view, ["plant.kk"])


@pytest.mark.optional
@pytest.mark.jax
def test_jax_reads_each_number_once():
    pytest.importorskip("jax")
    from minilink.core.backends import ensure_jax_x64

    jax = ensure_jax_x64()
    plant = {"k": np.array([1.0])}
    tree = ParamTree({"plant": plant, "U": {"field": plant}})
    assert len(jax.tree_util.tree_leaves(tree)) == 1

    @jax.jit
    def read(tree):
        return tree["U"]["field"]["k"] * 10.0 + tree["plant"]["k"]

    # The derivative of the one number, read at either path
    np.testing.assert_array_equal(read(tree), [11.0])
    dread = jax.grad(lambda tree: read(tree)[0])(tree)
    assert dread["U"]["field"] is dread["plant"]
    np.testing.assert_array_equal(dread["plant"]["k"], [11.0])


@pytest.mark.optional
@pytest.mark.jax
def test_jax_names_each_number_by_its_first_path():
    pytest.importorskip("jax")
    from minilink.core.backends import ensure_jax_x64

    jax = ensure_jax_x64()
    J = cart_evaluator(backend="jax")
    paths = [
        jax.tree_util.keystr(path, simple=True, separator=".")
        for path, _ in jax.tree_util.tree_flatten_with_path(J.params)[0]
    ]
    assert "plant.k" in paths and "U.upper" in paths
    assert not any(path.startswith("U.field") for path in paths)

    # A mask by path, the plant's k alone: one tree, the part still one dict
    mask = jax.tree_util.tree_map_with_path(
        lambda path, _: jax.tree_util.keystr(path) == "['plant']['k']", J.params
    )
    assert mask["U"]["field"] is mask["plant"]
    assert mask["plant"]["k"] and not mask["plant"]["m"]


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


PUSH = Step(final_value=[3.0], step_time=0.0)


def cart_evaluator(problem=None, backend="numpy"):
    """The cart pushed by a step input of 3 for 1 s, ``dt = 0.01``."""
    problem = cart_problem() if problem is None else problem
    push = Step(final_value=[3.0], step_time=0.0)
    return problem.compile(push, dt=0.01, backend=backend)


CART_PATHS = [("plant",), ("U", "field"), ("cost", "FieldCost", "field")]
BACKENDS = ["numpy", pytest.param("jax", marks=[pytest.mark.optional, pytest.mark.jax])]


@pytest.mark.parametrize("backend", BACKENDS)
@pytest.mark.parametrize("path", CART_PATHS)
def test_an_item_edit_of_a_deep_copy_lands_at_every_path_of_the_cart(path, backend):
    J = cart_evaluator(backend=backend)
    tree = J.params
    assert tree["U"]["field"] is tree["plant"]

    # The defaults: J = 18.95, the power's margin 5 − 9 = −4
    report = J.evaluate()
    np.testing.assert_allclose(
        [report.J[0], report.feasibility_margin[0]], [18.95, -4.0]
    )

    # k = 3 written at any path of a deep copy: the cost and the limit follow
    p = copy.deepcopy(J.params)
    lookup(p, path)["k"] = 3.0
    assert p["U"]["field"] is p["plant"]
    report = J.evaluate(p)
    np.testing.assert_allclose(
        [report.J[0], report.feasibility_margin[0]], [27.95, -22.0], atol=1e-9
    )

    # An edit along any path is the same write
    edited = with_leaf(J.params, path + ("k",), np.asarray(3.0))
    np.testing.assert_allclose(J(edited), 27.95, atol=1e-8)


def test_every_tool_hands_out_a_tree_jax_reads_once():
    problem = cart_problem()
    J = cart_evaluator(problem)
    trees = (problem.params, problem.parts_view(), J.params, problem.realize(None, 1))
    for tree in trees:
        assert isinstance(tree, ParamTree)
        assert tree["U"]["field"] is tree["plant"]


@pytest.mark.parametrize("backend", BACKENDS)
def test_a_split_tree_is_refused_at_the_evaluator(backend):
    J = cart_evaluator(backend=backend)

    # A shallow copy keeps the part one dict: it runs
    np.testing.assert_allclose(J(dict(J.params)), 18.95, atol=1e-8)

    # The plant's numbers given as two equal copies (a tree read back from a file)
    split = {key: copy.deepcopy(value) for key, value in J.params.items()}
    assert split["U"]["field"] is not split["plant"]
    with pytest.raises(ValueError, match="hold one part, given here as two dicts"):
        J(split)


@pytest.mark.optional
@pytest.mark.jax
def test_a_plain_dict_split_by_a_jax_transform_is_refused():
    jax = pytest.importorskip("jax")
    J = cart_evaluator(backend="jax")

    # JAX flattens a plain dict's entries apart: the part arrives as two dicts
    with pytest.raises(ValueError, match="hold one part"):
        jax.grad(J)(dict(J.params))
    assert jax.grad(J)(J.params)["plant"]["k"] == pytest.approx(4.5)


@pytest.mark.optional
@pytest.mark.jax
def test_the_gradient_of_a_shared_number_is_one_number():
    jax = pytest.importorskip("jax")
    J = cart_evaluator(backend="jax")

    # dJ/dk = 4.5 by central differences, every use summed, read at every path
    h = 1e-5
    up = J(with_leaf(J.params, "plant.k", np.asarray(1.0 + h)))
    down = J(with_leaf(J.params, "plant.k", np.asarray(1.0 - h)))
    dJ = jax.grad(J)(J.params)
    np.testing.assert_allclose(dJ["plant"]["k"], (up - down) / (2 * h), rtol=1e-6)
    np.testing.assert_allclose(dJ["plant"]["k"], 4.5, rtol=1e-6)
    assert dJ["U"]["field"] is dJ["plant"] is dJ["cost"]["FieldCost"]["field"]

    # The program over the number, named at either path: one entry of z, 4.5
    for path in ("plant.k", "U.field.k"):
        program = J.program(wrt=[path])
        assert program.n_z == 1
        np.testing.assert_allclose(program.grad_J(program.z0), [4.5], rtol=1e-6)


def test_one_number_named_twice_is_refused():
    J = cart_evaluator()
    message = "'U.field.k' and 'plant.k' are one number"
    with pytest.raises(ValueError, match=re.escape(message)):
        J.program(wrt=["plant.k", "U.field.k"])
    with pytest.raises(ValueError, match=re.escape(message)):
        cart_problem(
            distributions={
                "plant": {"k": Uniform(0.5, 1.5)},
                "U": {"field": {"k": Uniform(0.5, 1.5)}},
            }
        )

    # A misspelled path and a whole part: refused, naming the path
    with pytest.raises(KeyError, match=re.escape("'plant.kk' names no number")):
        J.program(wrt=["plant.kk"])
    with pytest.raises(ValueError, match="'plant' names a part"):
        J.program(wrt=["plant"])

    # A bound at another path of the tuned number names the path wrt gives it
    with pytest.raises(ValueError, match="bound it as 'plant.k'"):
        J.program(wrt=["plant.k"], bounds={"U.field.k": (0.0, 5.0)})


def test_the_split_refusal_names_its_causes():
    J = cart_evaluator()
    split = with_leaf(J.params, "U.field", {"m": 1.0, "k": 3.0})
    with pytest.raises(ValueError) as refusal:
        J.evaluate(split)
    message = str(refusal.value)
    assert "'U.field' and 'plant' hold one part" in message
    for cause in ("a dict set at one path", "JAX transform", "read back from a file"):
        assert cause in message


@pytest.mark.optional
@pytest.mark.jax
def test_an_optimizers_tree_holds_a_shared_part_once():
    pytest.importorskip("jax")
    planner = cart_planner()
    planner.solve()
    tree = planner.last_optimizer.params
    assert isinstance(tree, ParamTree)
    first, other = held_twice(tree)[0]
    assert lookup(tree, first) is lookup(tree, other)


def test_a_law_at_a_limits_path_draws_the_plant_too():
    problem = cart_problem(distributions={"U": {"field": {"k": Uniform(0.5, 1.5)}}})
    for tree in (problem.realize(3, 4), problem.discretize(0.1).realize(3, 4)):
        np.testing.assert_array_equal(tree["plant"]["k"], tree["U"]["field"]["k"])
        assert np.ptp(tree["plant"]["k"]) > 0.01


def test_a_law_at_a_limits_path_is_the_plants_law_at_the_design_point():
    from minilink.planning.environment import RolloutEnvironment
    from minilink.planning.problems import nominal_plant_params
    from minilink.planning.step_model import step_model_of

    at_plant = cart_problem(distributions={"plant": {"k": Uniform(2.5, 3.5)}})
    at_limit = cart_problem(distributions={"U": {"field": {"k": Uniform(2.5, 3.5)}}})

    # The design point: the plant at the law's mean k = 3, as problem.nominal() reads
    assert nominal_plant_params(at_limit)["k"] == 3.0
    assert at_limit.nominal().sys.params["k"] == 3.0
    model = step_model_of(at_limit, 0.1)
    assert model.params["plant"]["k"] == 3.0 == model.params["U"]["field"]["k"]

    # The RL episode draws it as the plant's law
    envs = [
        RolloutEnvironment(problem, dt=0.1, reward="stage", backend="numpy")
        for problem in (at_plant, at_limit)
    ]
    draws = [env.sample_params(7) for env in envs]
    assert draws[1]["plant"]["k"] == draws[0]["plant"]["k"]
    assert "randomized params ['k']" in envs[1].describe()
    x, u = np.array([0.0, 1.0]), np.array([1.0])
    rewards = [env.step(x, u, 0.0, None, d)[2] for env, d in zip(envs, draws)]
    assert rewards[0] == rewards[1]


def boxed_cart_problem(k_law=None):
    """The cart in a box under |u| ≤ 2 and P = k u ẋ ≤ 5, toward x ≥ 1."""
    from minilink.core.sets import BoxSet

    cart = Cart()
    cart.inputs["u"].lower = np.array([-2.0])
    cart.inputs["u"].upper = np.array([2.0])
    power = OutputField(cart, "power", "P")
    return PlanningProblem(
        cart,
        x0=np.zeros(2),
        cost=QuadraticCost.from_system(cart),
        horizon=1.0,
        X=BoxSet([-2.0, -2.0], [2.0, 2.0]),
        U=cart.input_box & power.as_input_set(upper=5.0),
        Xf=BoxSet([1.0, -2.0], [2.0, 2.0]),
        distributions=None if k_law is None else {"plant": {"k": k_law}},
    )


@pytest.mark.parametrize("backend", BACKENDS)
def test_dynamic_programmings_limits_read_the_design_point(backend):
    from minilink.planning.dynamic_programming.discretizer import StateSpaceGrid

    # The admissible pairs at k ~ U(2.5, 3.5): those of the plant at its mean k = 3
    random_k = boxed_cart_problem(Uniform(2.5, 3.5))
    fixed_k = boxed_cart_problem()
    fixed_k.sys.params["k"] = 3.0
    counts = [
        np.sum(
            StateSpaceGrid(
                problem,
                x_grid=(11, 11),
                u_grid=(5,),
                dt=0.1,
                precompute_backend=backend,
            ).action_ok
        )
        for problem in (random_k, fixed_k)
    ]
    assert counts[0] == counts[1] == 517


def test_rrts_limits_read_the_design_point():
    from minilink.planning import RRTPlanner
    from minilink.planning.search.edge import Edge

    # u = 2 at ẋ = 1: P = 6 > 5 at the law's mean k = 3, P = 2 at the live k = 1
    edge = Edge(
        states=np.array([[0.0, 1.0], [0.1, 1.2]]),
        inputs=np.array([[2.0]]),
        times=np.array([0.0, 0.1]),
        cost=0.1,
    )
    assert not RRTPlanner(boxed_cart_problem(Uniform(2.5, 3.5))).edge_is_free(edge)
    assert RRTPlanner(boxed_cart_problem()).edge_is_free(edge)


def test_a_composite_set_refuses_a_shared_part_given_as_two_dicts():
    car = Cart()
    S = OutputField(car, "power").as_set(upper=5) & OutputField(car, "spring").as_set(
        upper=3
    )
    tree = copy.deepcopy(S.params)
    assert tree["FieldSet"]["field"] is tree["FieldSet_2"]["field"]
    tree["FieldSet"]["field"]["m"] = 2.0
    S.params = tree
    assert car.params["m"] == 2.0

    split = with_leaf(tree, "FieldSet_2.field", {"m": 3.0, "k": 1.0})
    with pytest.raises(ValueError, match="hold one part"):
        S.params = split
    assert car.params["m"] == 2.0


def test_an_assignment_swapping_two_subtrees_reads_them_before_writing():
    from minilink.core.params import own_params

    class Axles:
        params = own_params()

    axles = Axles()
    axles.params = {"front": {"a": 1.0}, "rear": {"a": 2.0}}
    front, rear = axles.params["front"], axles.params["rear"]
    axles.params = {"front": axles.params["rear"], "rear": axles.params["front"]}
    assert axles.params == {"front": {"a": 2.0}, "rear": {"a": 1.0}}
    assert axles.params["front"] is front and axles.params["rear"] is rear


def test_an_assignment_swapping_two_parts_reads_them_before_writing():
    from minilink.core.sets import BallSet

    S = BallSet([0.0, 0.0], 1.0) & BallSet([1.0, 1.0], 2.0)
    S.params = {"BallSet": S.params["BallSet_2"], "BallSet_2": S.params["BallSet"]}
    assert S.params["BallSet"]["radius"] == 2.0
    assert S.params["BallSet_2"]["radius"] == 1.0

    loop = spring_loop()
    loop.params = {
        "plant": loop.params["controller"],
        "controller": loop.params["plant"],
    }
    assert loop.params["plant"]["spring"] is loop.params["controller"]["spring"]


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


def test_a_law_on_a_plant_leaf_moves_the_limits_copy_in_every_draw():
    problem = cart_problem(distributions={"plant": {"k": Uniform(0.5, 1.5)}})

    # The realization and one draw carry the plant's draws at the limit's path too
    tree = problem.realize(3, 4)
    np.testing.assert_array_equal(tree["U"]["field"]["k"], tree["plant"]["k"])
    np.testing.assert_array_equal(
        tree["cost"]["FieldCost"]["field"]["k"], tree["plant"]["k"]
    )
    draw = problem.sample_params(5)
    assert list(draw) == ["plant"]  # the number once, at the path its law names
    assert problem.sys.params["k"] == 1.0  # the parts untouched

    # The margin of P ≤ 5 follows each trial's k: 5 − 9 k
    J = cart_evaluator(problem)
    report = J.evaluate(J.realize(3, 4))
    np.testing.assert_allclose(
        report.feasibility_margin, 5.0 - 9.0 * tree["plant"]["k"]
    )


def test_a_field_on_another_system_has_its_own_numbers():
    # The limit on a deep copy of the plant, mismatched on purpose: k = 2 there
    model = copy.deepcopy(Cart())
    model.params["k"] = 2.0
    J = cart_evaluator(cart_problem(field_system=model))
    tree = J.params
    assert tree["U"]["field"] is not tree["plant"]
    assert tree["U"]["field"] is tree["cost"]["FieldCost"]["field"]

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

    runs = J.realize(1, 5)
    report = J.evaluate(runs)
    assert report.J.shape == (5,) and report.feasibility_margin.shape == (5,)

    # dJ/dk over the draws, by the program's gradient and by central differences
    program = J.program(wrt=["plant.k"], params=runs)
    h = 1e-5
    up = J(with_leaf(runs, "plant.k", np.asarray(1.0 + h)))
    down = J(with_leaf(runs, "plant.k", np.asarray(1.0 - h)))
    np.testing.assert_allclose(
        program.grad_J(program.z0), [(up - down) / (2 * h)], rtol=1e-6
    )


@pytest.mark.optional
@pytest.mark.jax
def test_a_tree_rebuilt_by_tree_map_holds_the_part_once():
    jax = pytest.importorskip("jax")
    J = cart_evaluator(backend="jax")

    # The rebuilt tree holds one dict: an edit at the limit's path is read
    rebuilt = jax.tree_util.tree_map(lambda leaf: leaf, J.params)
    assert rebuilt["U"]["field"] is rebuilt["plant"]
    rebuilt["U"]["field"]["k"] = np.asarray(3.0)
    np.testing.assert_allclose(J(rebuilt), 27.95, atol=1e-8)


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
def test_an_item_edit_of_a_planners_deep_copy_lands_at_every_path():
    pytest.importorskip("jax")
    planner = cart_planner()
    pv = planner.compile()
    for tree in (copy.deepcopy(planner.params), pv.params):
        tree["U"]["field"]["k"] = 3.0
        assert tree["plant"]["k"] == 3.0 == tree["cost"]["FieldCost"]["field"]["k"]

    # The face reads an edit along any path at every path
    for path in ("plant.k", "U.field.k"):
        face = pv.merged(with_leaf(pv.params, path, np.asarray(3.0)))
        assert face["U"]["field"]["k"] == 3.0 == face["plant"]["k"]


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
    tree = copy.deepcopy(planner.params)
    assert tree["X"]["field"] is tree["plant"]
    face = planner.compile().params
    assert face["X"]["field"] is face["plant"]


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
    tree = with_leaf(copy.deepcopy(planner.params), "plant.k", np.asarray(3.0))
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

    # The planner's tree: the plant at its design point, at every path that holds it
    tree = planner.params
    assert tree["plant"]["k"] == 3.0
    assert tree["U"]["field"] is tree["plant"]
    assert problem.sys.params["k"] == 1.0

    # The face reads the limit's copy of k at the design point
    merged = planner.compile().merged(None)
    assert merged["U"]["field"] is merged["plant"]
    assert merged["U"]["field"]["k"] == 3.0


@pytest.mark.optional
@pytest.mark.jax
def test_an_edit_of_a_stochastic_planners_tree_reaches_its_face():
    pytest.importorskip("jax")
    problem = cart_problem(distributions={"plant": {"k": Uniform(2.5, 3.5)}})
    planner = cart_planner(problem)

    # The limit holds the plant at its design point: its entry is the planner's copy,
    # not the problem's own dict
    tree = planner.params
    assert tree["U"] is not problem.U.params

    # A solve at an edited copy reaches the face, the limit and the cost alike
    tree = copy.deepcopy(planner.params)
    tree["U"]["upper"] = 0.5
    tree["cost"]["FieldCost"]["weight"] = 7.0
    face = planner.compile().merged(tree)
    assert face["U"]["upper"] == 0.5
    assert face["cost"]["FieldCost"]["weight"] == 7.0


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

    report = stepped.evaluate(push, n_trials=3, key=2)
    for i, k in enumerate(tree["plant"]["k"]):
        fixed = cart_problem()
        fixed.sys.params["k"] = float(k)
        margin = fixed.discretize(0.1).evaluate(push).feasibility_margin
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


def test_a_track_read_by_a_law_and_the_cost_is_one_dict():
    problem, track = track_problem()
    J = problem.compile(LaneKeeper(track.path), dt=0.05, backend="numpy")

    # The law's tuning names the track at the law's path or at the cost's alike
    leaf = next(iter(track.path.params))
    at_law = J.program(wrt=[f"controller.path.{leaf}"])
    at_cost = J.program(wrt=[f"{'.'.join(TRACK)}.path.{leaf}"])
    np.testing.assert_allclose(at_law.J(at_law.z0), at_cost.J(at_cost.z0))

    # A deep copy holds the track once: an item edit of it reaches the law and X
    p = copy.deepcopy(J.params)
    assert lookup(p, ("controller", "path")) is lookup(p, (*TRACK, "path"))
    assert lookup(p, ("X", "field", "track")) is lookup(p, TRACK)


@pytest.mark.optional
@pytest.mark.jax
def test_a_planners_track_is_one_dict():
    pytest.importorskip("jax")
    from minilink.planning.trajectory_optimization.planner import (
        TrajectoryOptimizationPlanner,
    )

    problem, _ = track_problem()
    planner = TrajectoryOptimizationPlanner(
        problem, n_steps=5, backend="jax", options={"maxiter": 10}
    )
    face = planner.compile().params
    assert lookup(face, ("X", "field", "track")) is lookup(face, TRACK)


# The MPC: a port binds the number at any path, and its tree is its own


@pytest.mark.optional
@pytest.mark.jax
def test_an_mpc_port_at_the_plant_reaches_the_limits():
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
    assert mpc.pv.merged(P)["U"]["field"]["k"] == 2.0

    # The same number at the limit's path binds the same port; both at once refused
    at_limit = ModelPredictiveController(planner, inputs={"x0": "y", "U.field.k": "k"})
    P, _ = at_limit.subsystems["solve"].solve_inputs(np.zeros(0), ports, 0.0)
    assert at_limit.pv.merged(P)["plant"]["k"] == 2.0
    with pytest.raises(ValueError, match="are one number"):
        ModelPredictiveController(
            planner, inputs={"x0": "y", "plant.k": "k", "U.field.k": "k2"}
        )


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

    # The MPC's limits hold its model, never the true plant
    solve = J.params["controller"]["solve"]
    assert solve["U"]["field"] is solve["plant"]
    assert solve["plant"] is not J.params["plant"]
    p = copy.deepcopy(J.params)
    p["plant"]["k"] = 3.0
    assert p["controller"]["solve"]["U"]["field"]["k"] == 2.0


@pytest.mark.optional
@pytest.mark.jax
def test_an_mpc_on_a_shared_track_binds_it_at_either_path():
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
    at_set = ModelPredictiveController(
        planner, inputs={"x0": "y", "X.field.track.half_width": "w"}
    )
    assert list(at_set.inputs) == ["y", "w"]


# A diagram whose two blocks hold one part: the compiled tree holds it once


class SpringCart(DynamicSystem):
    """``ẍ = u − k x``: a cart on a spring, the spring a part of its numbers."""

    def __init__(self, spring):
        super().__init__(state_dim=2, input_dim=1, output_dim=2)
        self.params = {"spring": spring}

    def f(self, x, u, t=0.0, params=None):
        params = self.params if params is None else params
        xp = array_module(x, u)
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
        xp = array_module(u)
        return xp.stack([-params["spring"]["k"] * u[0]])


def test_an_item_edit_of_a_simulators_deep_copy_reaches_both_blocks():
    from minilink.simulation.simulator import Simulator

    spring = {"k": 1.0}
    cart = SpringCart(spring)
    cart.x0 = np.array([1.0, 0.0])
    sim = Simulator(SpringLaw(spring) @ cart, tf=1.0, dt=0.001)
    p = copy.deepcopy(sim.params)
    assert p["controller"]["spring"] is p["plant"]["spring"]
    p["controller"]["spring"]["k"] = 2.0

    # ẍ = −2 k x with k = 2 in both blocks: x(t) = cos(2 t)
    run = sim.solve(params=p)
    np.testing.assert_allclose(run.x[0, -1], np.cos(2.0), atol=1e-4)
    assert spring["k"] == 1.0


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
    tree = J.params
    assert tree["X"]["field"]["system"] is tree["plant"]

    # dJ/dl2 by central differences, read at every path of the one number
    h = 1e-5
    up = J(with_leaf(J.params, "plant.l2", np.asarray(1.0 + h)))
    down = J(with_leaf(J.params, "plant.l2", np.asarray(1.0 - h)))
    dJ = jax.grad(J)(J.params)
    assert abs(dJ["plant"]["l2"]) > 0.1
    np.testing.assert_allclose(dJ["plant"]["l2"], (up - down) / (2 * h), rtol=1e-6)
    assert dJ["X"]["field"]["system"] is dJ["plant"]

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
    J = arm_evaluator(problem)
    margins = J.evaluate(J.realize(3, 4)).feasibility_margin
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
    assert mpc.pv.merged(P)["X"]["field"]["system"]["l2"] == 0.8


def test_an_entry_at_the_bodys_path_is_the_plants_number():
    J = arm_evaluator()
    at_body = J.program(wrt=["X.field.system.l2"])
    at_plant = J.program(wrt=["plant.l2"])
    z = np.array([1.1])
    np.testing.assert_allclose(at_body.J(z), at_plant.J(z))


def test_a_body_on_a_copy_of_the_plant_keeps_its_own_numbers():
    model = copy.deepcopy(TwoLinkArm())
    model.params["l2"] = 1.1
    J = arm_evaluator(arm_problem(body_system=model))
    tree = J.params
    assert tree["X"]["field"]["system"] is not tree["plant"]

    # The plant's l2 does not reach the body: the margin reads the copy's 1.1
    p = copy.deepcopy(J.params)
    p["plant"]["l2"] = 0.9
    np.testing.assert_allclose(J.evaluate(p).feasibility_margin, [0.1], atol=1e-9)


@pytest.mark.parametrize("backend", BACKENDS)
def test_a_parameter_jacobian_reads_the_shared_number_once(backend):
    # ẍ = −k x − k x: the cart's spring and the law's, one dict
    spring = {"k": 1.0}
    evaluator = (SpringLaw(spring) @ SpringCart(spring)).compile(backend=backend)
    x = np.array([1.0, 0.0])
    jacobian = evaluator.jacobian("f", "params", x, np.zeros(0), 0.0, evaluator.params)

    # ∂ẍ/∂k = −2 x at either path
    for path in (("plant", "spring", "k"), ("controller", "spring", "k")):
        np.testing.assert_allclose(np.ravel(lookup(jacobian, path)), [0.0, -2.0])


@pytest.mark.parametrize("backend", BACKENDS)
def test_a_simulators_tree_holds_a_shared_spring_once(backend):
    from minilink.simulation.simulator import Simulator

    # A law and a cart holding one spring, simulated
    spring = {"k": 1.0}
    cart = SpringCart(spring)
    cart.x0 = np.array([1.0, 0.0])
    loop = SpringLaw(spring) @ cart
    sim = Simulator(
        loop, x0=np.array([1.0, 0.0]), tf=1.0, dt=0.001, solver="rk4", backend=backend
    )

    # The tree holds the spring once: an edit at the plant reaches the law, ẍ = −2 k x
    p = sim.params
    assert isinstance(p, ParamTree)
    assert p["controller"]["spring"] is p["plant"]["spring"]
    p = with_leaf(p, "plant.spring.k", 2.0)
    assert p["controller"]["spring"] is p["plant"]["spring"]
    traj = sim.solve(params=p)
    np.testing.assert_allclose(traj.x[0, -1], np.cos(2.0), atol=1e-4)

    # The spring given as two dicts: refused
    bad = copy.deepcopy(sim.params)
    bad["controller"]["spring"] = {"k": 2.0}
    with pytest.raises(ValueError, match="hold one part"):
        sim.solve(params=bad)


@pytest.mark.optional
@pytest.mark.jax
def test_a_compiled_evaluators_gradient_and_family_read_the_spring_once():
    jax = pytest.importorskip("jax")
    spring = {"k": 1.0}
    loop = SpringLaw(spring) @ SpringCart(spring)
    ev = loop.compile(backend="jax")
    x = np.array([1.0, 0.0])

    # ∂ẍ/∂k = −2 x: the total, read at either path
    g = jax.grad(lambda p: ev.f(x, np.zeros(0), 0.0, p)[1])(ev.params)
    np.testing.assert_allclose(g["plant"]["spring"]["k"], -2.0)
    assert g["controller"]["spring"] is g["plant"]["spring"]

    # A family on k: each member's spring one dict, x(1) = cos(√(2k))
    ks = np.array([0.5, 2.0])
    xs = ev.rollout_batch(
        np.tile(x, (2, 1)),
        t0=0.0,
        dt=0.002,
        n_steps=500,
        params=with_leaf(ev.params, "plant.spring.k", ks),
    )
    np.testing.assert_allclose(xs[:, -1, 0], [np.cos(1.0), np.cos(2.0)], atol=1e-4)


@pytest.mark.optional
@pytest.mark.jax
def test_a_random_problems_solve_at_an_edited_tree_plans_on_the_edit():
    pytest.importorskip("jax")
    from minilink.planning.trajectory_optimization.planner import (
        TrajectoryOptimizationPlanner,
    )

    problem = cart_problem(distributions={"plant": {"m": Uniform(0.9, 1.1)}})
    planner = TrajectoryOptimizationPlanner(
        problem, n_steps=5, backend="jax", options={"maxiter": 10}
    )
    # m set by hand drops its law: the plan is the deterministic problem's at the edit
    p = copy.deepcopy(planner.params)
    p["plant"]["m"] = 2.0
    p["plant"]["k"] = 3.0
    sol = planner.solve(params=p)

    det_sol = TrajectoryOptimizationPlanner(
        cart_problem(), n_steps=5, backend="jax", options={"maxiter": 10}
    ).solve(params=p)
    np.testing.assert_allclose(sol.trajectory.x, det_sol.trajectory.x, atol=1e-6)


def test_a_tuned_number_named_with_slashes_moves_the_failure_charge():
    # A nested box's path written "plant/k" is the path "plant.k"
    J = cart_evaluator(cart_problem(penalize_failure=True), backend="numpy")
    z = np.array([3.0])
    np.testing.assert_allclose(
        J.program(wrt=["plant/k"]).J(z), J.program(wrt=["plant.k"]).J(z)
    )


def test_a_number_set_in_a_solves_tree_drops_its_own_law_only():
    from minilink.planning.planner import planner_tree_parts, problem_with
    from minilink.planning.trajectory_optimization.planner import (
        TrajectoryOptimizationPlanner,
    )

    def solved(problem, edit):
        own = TrajectoryOptimizationPlanner(problem, n_steps=5, backend="numpy").params
        tree, _, _ = planner_tree_parts(copy.deepcopy(own))
        edit(tree)
        return problem_with(problem, tree, own)

    laws = {"plant": {"m": Uniform(0.9, 1.1), "k": Uniform(2.5, 3.5)}}
    problem = cart_problem(distributions=laws)

    # The tree as it is: every law stays
    assert solved(problem, lambda tree: None).distributions == laws

    # m set by hand: its law goes, the law on k stays
    copy_at_m = solved(problem, lambda tree: tree["plant"].update(m=2.0))
    assert copy_at_m.distributions == {"plant": {"k": laws["plant"]["k"]}}
    assert copy_at_m.sys.params["m"] == 2.0

    # A law written at the limit's path is the plant's number: setting it drops it
    at_limit = cart_problem(distributions={"U": {"field": {"k": Uniform(2.5, 3.5)}}})
    assert (
        solved(at_limit, lambda tree: tree["plant"].update(k=4.0)).distributions == {}
    )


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


@pytest.mark.optional
@pytest.mark.jax
def test_a_random_problems_planner_reads_an_edit_at_the_limits_path():
    pytest.importorskip("jax")

    # A law on the plant: the planner's tree holds the plant at the law's mean
    problem = cart_problem(distributions={"plant": {"m": Uniform(0.9, 1.1)}})
    pv = cart_planner(problem).compile()

    # k written at the limit's path is the plant's k: the face reads it at both
    p = pv.params
    p["U"]["field"]["k"] = 3.0
    face = pv.merged(p)
    assert face["U"]["field"] is face["plant"]
    assert face["plant"]["k"] == 3.0


def test_assigning_a_tree_writes_numbers_in_place_and_keeps_one_dict():
    spring = {"k": 1.0}
    cart, law = SpringCart(spring), SpringLaw(spring)
    loop = law @ cart
    assert isinstance(loop.params, ParamTree)

    # A tree edited from a copy: every holder, and the part itself, read the new k
    p = copy.deepcopy(loop.params)
    p["plant"]["spring"]["k"] = 4.0
    loop.params = p
    assert law.params["spring"] is cart.params["spring"] is spring
    assert spring["k"] == 4.0

    # A leaf's own assignment writes into the dict it holds
    cart.params = {"spring": {"k": 5.0}}
    assert law.params["spring"] is spring and spring["k"] == 5.0

    # A tree giving the shared part as two dicts is refused before any write
    split = copy.deepcopy(loop.params)
    split["controller"]["spring"] = {"k": 9.0}
    with pytest.raises(ValueError, match="hold one part"):
        loop.params = split
    assert spring["k"] == 5.0


@pytest.mark.parametrize("backend", BACKENDS)
def test_every_evaluator_verb_refuses_a_shared_part_given_as_two_dicts(backend):
    spring = {"k": 1.0}
    evaluator = (SpringLaw(spring) @ SpringCart(spring)).compile(backend=backend)
    x, u = np.array([1.0, 0.0]), np.zeros(0)
    split = copy.deepcopy(evaluator.params)
    split["controller"]["spring"] = {"k": 4.0}

    calls = (
        lambda p: evaluator.f(x, u, 0.0, p),
        lambda p: evaluator.jacobian("f", "params", x, u, 0.0, p),
        lambda p: evaluator.rollout_batch(
            np.tile(x, (2, 1)), t0=0.0, dt=0.01, n_steps=3, params=p
        ),
    )
    for call in calls:
        call(evaluator.params)
        with pytest.raises(ValueError, match="hold one part"):
            call(split)


class Damped(DynamicSystem):
    """``ẍ = −k x − w · x``: a family on ``k`` beside a vector leaf ``w``."""

    def __init__(self):
        super().__init__(state_dim=2, input_dim=1, output_dim=2)
        self.params = {"w": np.array([1.0, 0.5]), "k": 1.0}

    def f(self, x, u, t=0.0, params=None):
        params = self.params if params is None else params
        xp = array_module(x, u)

        k = params["k"]
        w = params["w"]

        ddx = -k * x[0] - xp.sum(w * x)
        dx = xp.stack([x[1], ddx])

        return dx


@pytest.mark.optional
@pytest.mark.jax
def test_a_family_finds_its_batch_axis_by_path_in_any_key_order():
    pytest.importorskip("jax")
    evaluator = Damped().compile(backend="jax")
    x0s = np.tile([1.0, 0.0], (2, 1))
    ks = np.array([1.0, 4.0])

    # The family on k, the tree's keys in another order than the compiled one
    given = {"k": ks, "w": np.array([1.0, 0.5])}
    xs = evaluator.rollout_batch(x0s, n_steps=50, dt=0.01, params=given)
    for i, k in enumerate(ks):
        single = evaluator.rollout(
            x0s[i], np.zeros((50, 1)), 0.0, 0.01, {"w": given["w"], "k": float(k)}
        )
        np.testing.assert_allclose(np.asarray(xs[i]), np.asarray(single), atol=1e-12)


# Every tool: its tree a ParamTree, the shared part one dict, its entry refusing a split


def spring_loop():
    """A law and a cart holding one spring: a diagram whose two blocks share a part."""
    spring = {"k": 1.0}
    cart = SpringCart(spring)
    cart.x0 = np.array([1.0, 0.0])
    return SpringLaw(spring) @ cart


def tools():
    """``{name: (tree, entry)}``: each tool's tree and the call that takes a tree back.

    In this copy each entry is built on its own: a tool the prototype cannot build leaves
    ``(None, None)``, and its test fails on that, not at collection.
    """
    from minilink.planning import RRTPlanner
    from minilink.planning.environment import RolloutEnvironment
    from minilink.planning.planner import planner_at
    from minilink.simulation.simulator import Simulator

    x, u = np.array([1.0, 0.0]), np.zeros(0)

    def assign(holder):
        def entry(tree):
            holder.params = tree

        return entry

    def problem_entry():
        problem = cart_problem()
        return problem.params, assign(problem)

    def step_problem_entry():
        stepped = cart_problem().discretize(0.1)
        return stepped.params, assign(stepped)

    def evaluator_entry():
        J = cart_evaluator(cart_problem())
        return J.params, J

    def host_planner_entry():
        rrt = RRTPlanner(cart_problem())
        return rrt.params, lambda tree: planner_at(rrt, tree)

    def diagram_entry():
        loop = spring_loop()
        return loop.params, assign(loop)

    def simulator_entry():
        sim = Simulator(spring_loop(), tf=0.1, dt=0.01)
        return sim.params, lambda tree: sim.solve(params=tree)

    def compiled_entry():
        evaluator = spring_loop().compile()
        return evaluator.params, lambda tree: evaluator.f(x, u, 0.0, tree)

    def environment_entry():
        env = RolloutEnvironment(cart_problem(), dt=0.1, reward="stage", backend="numpy")
        return env.model_params, None

    entries = {
        "problem": problem_entry,
        "step problem": step_problem_entry,
        "evaluator J": evaluator_entry,
        "host planner": host_planner_entry,
        "diagram": diagram_entry,
        "simulator": simulator_entry,
        "compiled evaluator": compiled_entry,
        "RL environment": environment_entry,
    }
    built = {}
    for name, build in entries.items():
        try:
            built[name] = build()
        except Exception:  # noqa: BLE001 - a tool the prototype cannot build fails in its test
            built[name] = (None, None)
    return built


@pytest.mark.parametrize("name", list(tools()))
def test_every_tool_holds_a_shared_part_once_and_refuses_it_split(name):
    tree, entry = tools()[name]
    assert isinstance(tree, ParamTree)

    # The shared part: one dict, and an edit at either path one write
    pairs = held_twice(tree)
    assert pairs, "the tool's problem shares a part"
    first, other = pairs[0]
    assert lookup(tree, first) is lookup(tree, other)
    key = next(k for k, v in lookup(tree, first).items() if not isinstance(v, dict))
    edited = with_leaf(tree, (*other, key), np.asarray(7.0))
    assert lookup(edited, (*first, key)) == 7.0

    # The tool's entry takes its own tree, and refuses the part given as two dicts
    if entry is None:
        return
    entry(copy.deepcopy(tree))
    split = copy.deepcopy(tree)
    split = with_leaf(split, other, copy.deepcopy(lookup(split, first)))
    with pytest.raises(ValueError, match="hold one part"):
        entry(split)


@pytest.mark.optional
@pytest.mark.jax
@pytest.mark.parametrize("planner_kind", ["trajectory", "mppi"])
def test_a_compiled_planners_tree_and_face_hold_a_shared_part_once(planner_kind):
    pytest.importorskip("jax")
    from minilink.planning import MPPIPlanner

    if planner_kind == "trajectory":
        planner = cart_planner()
    else:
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
    face = planner.compile()

    for tree in (planner.params, face.params):
        assert isinstance(tree, ParamTree)
        first, other = held_twice(tree)[0]
        assert lookup(tree, first) is lookup(tree, other)

    split = copy.deepcopy(face.params)
    split = with_leaf(split, other, copy.deepcopy(lookup(split, first)))
    with pytest.raises(ValueError, match="hold one part"):
        face.merged(split)


class SampledSpringLaw(NativeSampledSystem):
    """``u = −k y₀`` every 0.01 s, ``k`` the cart's spring: a native sampled law sharing a part."""

    def __init__(self, spring):
        super().__init__(
            0, sample_period=0.01, input_dim=2, output_dim=1, y_dependencies=("u",)
        )
        self.params = {"spring": spring}

    def update(self, x, u, t, params=None):
        return x

    def h(self, x, u, t=0.0, params=None):
        params = self.params if params is None else params
        xp = array_module(u)

        k = params["spring"]["k"]

        y = xp.stack([-k * u[0]])

        return y


def test_every_holder_writes_an_assigned_tree_in_place():
    # A native sampled law and a cart holding one spring: still one dict after the loop's
    spring = {"k": 1.0}
    cart, law = SpringCart(spring), SampledSpringLaw(spring)
    loop = law @ cart
    p = copy.deepcopy(loop.params)
    p["plant"]["spring"]["k"] = 2.0
    loop.params = p
    assert law.params["spring"] is cart.params["spring"] is spring
    assert spring["k"] == 2.0

    # A sum cost whose two terms hold one cart refuses the cart given as two dicts
    cart = Cart()
    cost = (
        OutputField(cart, "power", "P").as_cost()
        + OutputField(cart, "spring", "F").as_cost()
    )
    split = copy.deepcopy(cost.params)
    first, other = held_twice(cost.params)[0]
    split = with_leaf(split, other, copy.deepcopy(lookup(split, first)))
    with pytest.raises(ValueError, match="hold one part"):
        cost.params = split


def test_a_law_standing_for_a_vector_number_is_assigned_to_a_diagram():
    spring = {"k": 1.0}
    cart = SpringCart(spring)
    cart.params["w"] = np.zeros(2)
    loop = SpringLaw(spring) @ cart
    p = copy.deepcopy(loop.params)
    p["plant"]["w"] = Uniform(np.zeros(2), np.ones(2))
    loop.params = p
    assert isinstance(cart.params["w"], Uniform)


@pytest.mark.optional
@pytest.mark.jax
def test_a_tree_built_before_jax_is_jaxs_pytree_once_copied():
    import subprocess
    import sys

    pytest.importorskip("jax")
    script = (
        "import copy, sys\n"
        "from minilink import Pendulum\n"
        "from minilink.core.params import ParamTree\n"
        "assert 'jax' not in sys.modules\n"
        "tree = ParamTree({'plant': Pendulum().params})\n"
        "import jax\n"
        "print(len(jax.tree_util.tree_leaves(copy.deepcopy(tree))))\n"
    )
    run = subprocess.run(
        [sys.executable, "-c", script], capture_output=True, text=True, check=True
    )
    assert run.stdout.strip() == str(len(Pendulum().params))


def test_a_law_draws_one_stream_wherever_it_is_written():
    at_plant = cart_problem(distributions={"plant": {"k": Uniform(2.5, 3.5)}})
    at_limit = cart_problem(distributions={"U": {"field": {"k": Uniform(2.5, 3.5)}}})
    np.testing.assert_array_equal(
        at_plant.realize(3, 3)["plant"]["k"], at_limit.realize(3, 3)["plant"]["k"]
    )
    np.testing.assert_array_equal(
        at_plant.evaluate(PUSH, dt=0.01, backend="numpy", key=3, n_trials=3).J,
        at_limit.evaluate(PUSH, dt=0.01, backend="numpy", key=3, n_trials=3).J,
    )


def test_a_number_a_law_draws_is_not_tuned():
    problem = cart_problem(distributions={"U": {"field": {"k": Uniform(2.5, 3.5)}}})
    J = cart_evaluator(problem)
    runs = J.realize(3, 4)
    with pytest.raises(ValueError, match="'plant.k' holds one value per run"):
        J.program(wrt=["plant.k"], params=runs)
    with pytest.raises(ValueError, match="'U.field.k' holds one value per run"):
        J.program(wrt=["U.field.k"], params=runs)
    assert J.program(wrt=["plant.m"], params=runs).n_z == 1


@pytest.mark.optional
@pytest.mark.jax
def test_a_law_on_a_number_the_planners_tree_leaves_out_is_kept():
    pytest.importorskip("jax")
    from minilink.planning import MPPIPlanner

    # Trajectory optimization lowers the input box to its bounds: the box's law stays
    cart = Cart()
    cart.inputs["u"].lower = np.array([-5.0])
    cart.inputs["u"].upper = np.array([5.0])
    problem = PlanningProblem(
        cart,
        x0=np.zeros(2),
        cost=QuadraticCost.from_system(cart, x_bar=np.array([2.0, 0.0])),
        horizon=1.0,
        U=cart.input_box,
        distributions={"U": {"upper": Uniform([4.0], [6.0])}},
    )
    planner = cart_planner(problem)
    face = planner.compile()
    assert face.problem_at(None).distributions == problem.distributions

    # MPPI's tree has no U: a law at the limit's path is read at the plant's path
    U = cart.input_box & OutputField(cart, "power", "P").as_input_set(upper=5.0)
    law = {"U": {"FieldInputSet": {"field": {"k": Uniform(0.5, 1.5)}}}}
    problem = PlanningProblem(
        cart,
        x0=np.zeros(2),
        cost=QuadraticCost.from_system(cart),
        horizon=0.5,
        U=U,
        distributions=law,
    )
    MPPIPlanner(problem, dt=0.1, n_rollouts=8).solve()


def test_a_program_beside_a_law_the_evaluators_tree_leaves_out():
    from minilink.control import PID
    from minilink.core.sets import BoxSet

    plant = Pendulum()
    problem = PlanningProblem(
        plant,
        cost=QuadraticCost.from_system(plant),
        x0=BoxSet([0.1, -0.1], [0.3, 0.1]),
        horizon=1.0,
        distributions={"X0": {"upper": Uniform([0.3, 0.1], [0.5, 0.2])}},
    )
    J = problem.compile(PID(Kp=5.0, Kd=1.0), dt=0.05)
    runs = J.realize(1, 2)
    program = J.program(wrt=["controller.Kp"], params=runs)
    np.testing.assert_allclose(program.J(program.z0), J.evaluate(runs).objective)


def test_a_leafs_assignment_refuses_its_own_part_given_as_two_dicts():
    tire = {"mu": 1.0}
    cart = SpringCart({"k": 1.0})
    cart.params = {"spring": cart.params["spring"], "front": tire, "rear": tire}
    p = copy.deepcopy(cart.params)
    p["rear"] = {"mu": 2.0}
    with pytest.raises(ValueError, match="'rear' and 'front' hold one part"):
        cart.params = p
    assert tire["mu"] == 1.0

    # None is no numbers, {}
    cart.params = None
    assert cart.params == {}


@pytest.mark.parametrize("backend", BACKENDS)
def test_two_laws_on_one_part_written_at_two_paths(backend):
    at_plant = {"plant": {"m": Uniform(1.9, 2.1), "k": Uniform(2.5, 3.5)}}
    at_two = {
        "plant": {"m": Uniform(1.9, 2.1)},
        "U": {"field": {"k": Uniform(2.5, 3.5)}},
    }
    reports = [
        cart_problem(distributions=laws).evaluate(
            PUSH, dt=0.01, backend=backend, key=3, n_trials=4
        )
        for laws in (at_plant, at_two)
    ]
    np.testing.assert_array_equal(reports[0].J, reports[1].J)
    nominal = cart_problem(distributions=at_two).nominal()
    assert nominal.sys.params == {"m": 2.0, "k": 3.0}


def test_every_planners_tree_holds_the_plant_at_its_design_point():
    from minilink.planning import RRTPlanner
    from minilink.planning.planner import planner_at

    rrt = RRTPlanner(boxed_cart_problem(Uniform(2.5, 3.5)))
    tree = rrt.params
    assert tree["plant"]["k"] == 3.0 and tree["U"]["FieldInputSet"]["field"]["k"] == 3.0
    assert rrt.problem.sys.params["k"] == 1.0

    # The tree as it is keeps the law; k set by hand, even at the live k, drops it
    assert planner_at(rrt, copy.deepcopy(tree)).problem.distributions
    edited = with_leaf(copy.deepcopy(tree), "plant.k", np.asarray(1.0))
    at_one = planner_at(rrt, edited).problem
    assert not at_one.distributions and at_one.sys.params["k"] == 1.0


def test_a_body_that_places_itself_reads_its_own_numbers():
    from minilink.planning import Sphere
    from minilink.planning.spatial.collision import CollisionBody
    from minilink.planning.spatial.scene import Scene

    class OffsetBody(CollisionBody):
        """A disc at the state's position shifted by its own ``dx``."""

        def __init__(self):
            self.params = {"dx": 1.0}

        @property
        def shapes(self):
            return (Sphere(np.zeros(2), 0.1),)

        def body_poses(self, x, u=None, t=0.0, params=None):
            params = self.params if params is None else params
            return (
                np.array([[1.0, 0, x[0] + params["dx"]], [0, 1.0, x[1]], [0, 0, 1.0]]),
            )

    field = Scene(obstacles=[Sphere((2.5, 0.0), 0.2)]).clearance_field(OffsetBody())
    np.testing.assert_allclose(field.value(np.zeros(2)), 1.2)


@pytest.mark.parametrize("law", [False, True])
def test_a_random_plant_keeps_its_seeds_in_a_planners_tree(law):
    from minilink import DiagramSystem, NoisyPendulum, WhiteNoise
    from minilink.planning import DynamicProgrammingPlanner
    from minilink.planning.planner import planner_at

    plant = DiagramSystem()
    plant.add_subsystem(NoisyPendulum(), "plant")
    plant.add_subsystem(WhiteNoise(seed=5), "sensor_noise")
    plant.connect("sensor_noise", "y", "plant", "n")
    plant.add_input_port("u", dim=1)
    plant.connect("input", "u", "plant", "u")
    plant.inputs["u"].lower = np.array([-2.0])
    plant.inputs["u"].upper = np.array([2.0])
    problem = PlanningProblem(
        plant,
        x0=np.array([0.5, 0.0]),
        cost=QuadraticCost.from_system(plant),
        horizon=1.0,
        U=plant.input_box,
        distributions={"plant": {"plant": {"m": Uniform(0.8, 1.2)}}} if law else None,
    )
    planner = DynamicProgrammingPlanner(
        problem, x_grid=(5, 5), u_grid=(3,), dt=0.1, max_iterations=5
    )

    # The tree's seed is the source's, the plant's numbers the problem's (the law's
    # mean with one); a copy on every problem, which rebuilds a random plant
    tree = planner.params
    assert tree["plant"]["sensor_noise"]["seed"] == 5
    assert tree["plant"]["plant"]["m"] == 1.0
    assert tree["plant"]["plant"] is not plant.subsystems["plant"].params
    assert planner_at(planner, tree).problem.sys.is_random


def test_a_trajectory_planners_tree_holds_a_random_plants_blocks_as_a_copy():
    from minilink import DiagramSystem, NoisyPendulum, WhiteNoise
    from minilink.planning.trajectory_optimization.planner import (
        TrajectoryOptimizationPlanner,
    )

    plant = DiagramSystem()
    plant.add_subsystem(NoisyPendulum(), "plant")
    plant.add_subsystem(WhiteNoise(seed=5), "sensor_noise")
    plant.connect("sensor_noise", "y", "plant", "n")
    plant.add_input_port("u", dim=1)
    plant.connect("input", "u", "plant", "u")
    problem = PlanningProblem(
        plant,
        x0=np.array([0.5, 0.0]),
        cost=QuadraticCost.from_system(plant),
        horizon=1.0,
    )
    tree = TrajectoryOptimizationPlanner(problem, n_steps=5, backend="numpy").params

    # The noise at its mean, the pendulum's numbers a copy of the problem's
    assert tree["plant"]["sensor_noise"]["seed"] is None
    assert tree["plant"]["plant"] == plant.subsystems["plant"].params
    assert tree["plant"]["plant"] is not plant.subsystems["plant"].params
