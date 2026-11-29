"""A part two holders hold (DESIGN §4, "Parameters", rule 2): read at its first path, its other paths following it."""

import copy
import re

import numpy as np
import pytest

from minilink import (
    DynamicSystem,
    Pendulum,
    PlanningProblem,
    QuadraticCost,
    Uniform,
)
from minilink.blocks import Step
from minilink.core.backends import array_module
from minilink.core.fields import OutputField
from minilink.core.params import (
    require_first,
    shared_paths,
    tied,
    tree_digest,
    with_leaf,
)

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
    assert list(shared) == [("cost", "T", "path", "terrain"), *list(shared)[1:]]
    assert list(view) == ["controller", "U", "cost", "plant", "x0"]

    # A share inside a share: met once, under its first holder
    nested = {"cost": {"a": inner}, "X": {"b": track}, "U": {"b": track}}
    assert shared_paths(nested) == {
        ("X", "b", "terrain"): ("cost", "a"),
        ("U", "b"): ("X", "b"),
    }

    # The tie: each other path holds its first path's subtree, in the table's order
    tree = copy.deepcopy(nested)
    tree["X"]["b"] = {"width": np.array([5.0]), "terrain": {"s": np.array([9.0])}}
    tree["U"]["b"] = {"width": np.array([7.0]), "terrain": {"s": np.array([8.0])}}
    out = tied(tree, shared_paths(nested))
    assert (
        out["U"]["b"] is out["X"]["b"] and out["X"]["b"]["terrain"] is out["cost"]["a"]
    )
    np.testing.assert_array_equal(out["U"]["b"]["terrain"]["s"], [1.0])
    np.testing.assert_array_equal(out["U"]["b"]["width"], [5.0])
    np.testing.assert_array_equal(tree["X"]["b"]["terrain"]["s"], [9.0])  # a copy

    # A path through an other path is refused, naming the first
    require_first("plant.k", shared)
    with pytest.raises(ValueError, match="'U.field.k' is 'plant.k'"):
        require_first("U.field.k", shared)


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
    """``m ẍ = u``, with the power ``P = k u ẋ`` on the port ``"power"``."""

    def __init__(self):
        super().__init__(state_dim=2, input_dim=1, output_dim=2)
        self.params = {"m": 1.0, "k": 1.0}
        self.add_output_port("power", function=self.power, labels=["P"])

    def f(self, x, u, t=0.0, params=None):
        params = self.params if params is None else params
        xp = array_module(x, u)
        return xp.stack([x[1], u[0] / params["m"]])

    def power(self, x, u, t=0.0, params=None):
        params = self.params if params is None else params
        xp = array_module(x, u)
        return xp.stack([params["k"] * u[0] * x[1]])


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


def at(tree, path):
    """The subtree of ``tree`` at the keys ``path``."""
    for key in path:
        tree = tree[key]
    return tree


CART_PATHS = [("plant",), ("U", "field"), ("cost", "FieldCost", "field")]
BACKENDS = ["numpy", pytest.param("jax", marks=[pytest.mark.optional, pytest.mark.jax])]


@pytest.mark.parametrize("backend", BACKENDS)
@pytest.mark.parametrize("path", CART_PATHS)
def test_an_item_edit_of_a_deep_copy_lands_at_every_path_of_the_cart(path, backend):
    J = cart_evaluator(backend=backend)
    assert J.shared == {
        ("cost", "FieldCost", "field"): ("plant",),
        ("U", "field"): ("plant",),
    }

    # The defaults: J = 18.95, the power's margin 5 − 9 = −4
    report = J.evaluate()
    np.testing.assert_allclose(
        [report.J[0], report.feasibility_margin[0]], [18.95, -4.0]
    )

    # k = 3 written at any path of a deep copy: the cost and the limit follow
    p = copy.deepcopy(J.params)
    at(p, path)["k"] = 3.0
    assert p["U"]["field"] is p["plant"]
    report = J.evaluate(p)
    np.testing.assert_allclose(
        [report.J[0], report.feasibility_margin[0]], [27.95, -22.0], atol=1e-9
    )

    # An edit along one path only: the first path wins
    split = with_leaf(J.params, path + ("k",), np.asarray(3.0))
    expected = 27.95 if path == ("plant",) else 18.95
    np.testing.assert_allclose(J(split), expected, atol=1e-8)


@pytest.mark.optional
@pytest.mark.jax
def test_the_gradient_of_a_shared_number_is_summed_at_its_first_path():
    jax = pytest.importorskip("jax")
    J = cart_evaluator(backend="jax")

    # dJ/dk = 4.5 by central differences, every use summed at plant.k, 0 elsewhere
    h = 1e-5
    up = J(with_leaf(J.params, "plant.k", np.asarray(1.0 + h)))
    down = J(with_leaf(J.params, "plant.k", np.asarray(1.0 - h)))
    dJ = jax.grad(J)(J.params)
    np.testing.assert_allclose(dJ["plant"]["k"], (up - down) / (2 * h), rtol=1e-6)
    np.testing.assert_allclose(dJ["plant"]["k"], 4.5, rtol=1e-6)
    assert dJ["U"]["field"]["k"] == 0.0 == dJ["cost"]["FieldCost"]["field"]["k"]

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
        cart_problem(distributions={"U": {"field": {"k": Uniform(0.5, 1.5)}}})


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
    assert J.shared == {("U", "field"): ("cost", "FieldCost", "field")}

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
    assert J.shared == {}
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
def test_a_tree_rebuilt_by_tree_map_reads_the_first_path():
    jax = pytest.importorskip("jax")
    J = cart_evaluator(backend="jax")

    # The rebuilt tree holds two copies: an edit at the other path alone is not read
    rebuilt = jax.tree_util.tree_map(lambda leaf: leaf, J.params)
    assert rebuilt["U"]["field"] is not rebuilt["plant"]
    rebuilt["U"]["field"]["k"] = np.asarray(3.0)
    np.testing.assert_allclose(J(rebuilt), 18.95, atol=1e-8)
