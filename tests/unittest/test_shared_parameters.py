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
    System,
    Uniform,
)
from minilink.blocks import Step
from minilink.core.backends import array_module
from minilink.core.fields import OutputField
from minilink.core.params import (
    lookup,
    require_first,
    shared_paths,
    tied,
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
    lookup(p, path)["k"] = 3.0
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
    assert pv.shared == {
        ("cost", "FieldCost", "field"): ("plant",),
        ("U", "field"): ("plant",),
    }

    # The face reads an edit along the plant's path at every path, and one along
    # another path not at all
    face = pv.merged(with_leaf(pv.params, "plant.k", np.asarray(3.0)))
    assert face["U"]["field"]["k"] == 3.0
    face = pv.merged(with_leaf(pv.params, "U.field.k", np.asarray(3.0)))
    assert face["U"]["field"]["k"] == 1.0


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
    assert planner.compile().shared == {("X", "field"): ("plant",)}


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

    # The planner's tree stays live: the plant at its design point, the other roles
    # the problem's own dicts
    tree = planner.params
    assert tree["plant"]["k"] == 3.0
    assert tree["U"] is problem.U.params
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
    tree = planner.params
    tree["U"]["upper"] = 0.5
    tree["cost"]["FieldCost"]["weight"] = 7.0
    defaults = planner.compile().params
    assert defaults["U"]["upper"] == 0.5
    assert defaults["cost"]["FieldCost"]["weight"] == 7.0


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
    assert J.shared == {
        ("X", "field", "track"): TRACK,
        ("controller", "path"): (*TRACK, "path"),
    }

    # The law's tuning names the track under the cost
    leaf = next(iter(track.path.params))
    with pytest.raises(
        ValueError, match=f"'controller.path.{leaf}' is '{'.'.join(TRACK)}.path.{leaf}'"
    ):
        J.program(wrt=[f"controller.path.{leaf}"])

    # A deep copy holds the track once: an item edit of it reaches the law and X
    p = copy.deepcopy(J.params)
    assert lookup(p, ("controller", "path")) is lookup(p, (*TRACK, "path"))
    assert lookup(p, ("X", "field", "track")) is lookup(p, TRACK)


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
    assert planner.compile().shared == {("X", "field", "track"): TRACK}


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
    assert mpc.pv.merged(P)["U"]["field"]["k"] == 2.0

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

    # The loop's table: the MPC's limits read its model, never the true plant
    solve = ("controller", "solve")
    assert J.shared[(*solve, "U", "field")] == (*solve, "plant")
    assert all(
        first != ("plant",)
        for other, first in J.shared.items()
        if other[0] == "controller"
    )
    p = copy.deepcopy(J.params)
    p["plant"]["k"] = 3.0
    assert tied(p, J.shared)["controller"]["solve"]["U"]["field"]["k"] == 2.0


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
