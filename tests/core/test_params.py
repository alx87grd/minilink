"""Parameter trees: read, written, shared, bound to a port."""

import copy
import pickle
import re

import numpy as np
import pytest

from minilink import (
    PI,
    DiagramSystem,
    DynamicSystem,
    Integrator,
    Pendulum,
    PlanningProblem,
    PurePursuit,
    QuadraticCost,
    Stanley,
    Step,
    System,
    TimeCost,
    Uniform,
)
from minilink.core.backends import array_module
from minilink.core.fields import OutputField
from minilink.core.geometry.paths import from_waypoints
from minilink.core.params import (
    ParamTree,
    held_twice,
    lookup,
    with_leaf,
)

# A system deep-copies and pickles after a run


# A composite takes its whole tree: a partial one is refused and changes nothing


def test_a_sum_refuses_a_partial_term():
    total = QuadraticCost.from_system(Pendulum()) + TimeCost(np.zeros(2))
    term = next(iter(total.params))

    with pytest.raises(ValueError, match="missing"):
        total.params = {term: {"R": np.array([[10.0]])}}


# The program's form is decided once per bind, never per call


# planner.solve builds every call: it sees an in-place edit, a lowered box included


# A sum reads its own numbers when given none


# One params property: an assignment keeps the dict a composite holds


# Values hold their numbers: one home, edited in place


# Composites hold their own numbers: a write to one lands


def test_a_diagram_refuses_a_block_added_twice():
    from minilink import DiagramSystem

    plant = Pendulum()
    diagram = DiagramSystem()
    diagram.add_subsystem(plant, "plant")

    with pytest.raises(ValueError, match="already in the diagram as 'plant'"):
        diagram.add_subsystem(plant, "plant2")


# Complete trees everywhere: a verb takes None or its tool's whole tree


# A held simulator sweeps a parameter: one compile, each value read


# A held problem evaluator runs on the numbers taken at its compile


# The RRT extender reads the plant's numbers at each solve


# A tool's params is a copy of its snapshot: editing it never changes the tool


S = np.linspace(0.0, 20.0, 41)
CURVE = np.column_stack([S, 0.1 * S**1.5])
POSE_SPEED = np.array([1.0, 0.5, 0.1, 5.0])


def limited_pi():
    """A PI whose upper limit arrives on the port ``u_max``."""
    pi = PI(Kp=2.0, Ki=1.0, ports="reference", u_min=-5.0, u_max=5.0)
    return pi.param_ports({"u_max": "u_max"})


def command_of(block, x, u):
    return np.asarray(block.outputs["u"].compute(x, u, 0.0))


# The equations


@pytest.mark.parametrize(
    "law, kw",
    [(PurePursuit, dict(wheelbase=2.0, lookahead=3.0)), (Stanley, dict(gain=2.0))],
)
def test_a_law_on_a_path_port_is_the_law_built_on_that_path(law, kw):
    bound = law(from_waypoints(CURVE), state_dim=4, **kw).param_ports(
        {"path.waypoints": "waypoints"}
    )

    assert {k: v.dim for k, v in bound.inputs.items()} == {"y": 4, "waypoints": 82}
    assert bound.outputs["u"].dependencies == ("y", "waypoints")
    for waypoints in (CURVE, CURVE + np.array([0.0, 0.7])):
        plain = law(from_waypoints(waypoints), state_dim=4, **kw)
        u = np.concatenate([POSE_SPEED, waypoints.reshape(-1)])
        assert np.array_equal(
            command_of(bound, None, u), command_of(plain, None, POSE_SPEED)
        )


# The view and its source


def test_a_copy_reads_its_own_numbers():
    pi = limited_pi()
    twin = copy.deepcopy(pi)
    twin.params["Kp"] = 0.1
    u = np.array([1.0, 0.0, 9.0])

    assert command_of(pi, np.zeros(1), u) == pytest.approx(2.0)
    assert command_of(twin, np.zeros(1), u) == pytest.approx(0.1)
    assert twin.source is not pi.source


def test_it_pickles():
    pi = pickle.loads(pickle.dumps(limited_pi()))
    assert command_of(pi, np.zeros(1), np.array([10.0, 0.0, 3.0])) == pytest.approx(3.0)


def test_port_names_are_checked():
    pi = PI(Kp=2.0, Ki=1.0, ports="reference", u_min=-5.0, u_max=5.0)
    with pytest.raises(ValueError):
        pi.param_ports({"u_max": "r"})
    with pytest.raises(ValueError):
        pi.param_ports({"u_max": "limit", "u_min": "limit"})
    with pytest.raises(KeyError):
        pi.param_ports({"no_such_number": "p"})
    with pytest.raises(TypeError, match="on a clock"):
        (pi % 0.1).param_ports({"u_max": "u_max"})
    with pytest.raises(TypeError, match="is a diagram"):
        (pi >> Integrator()).param_ports({"Kp": "Kp"})


# In the library's tools


@pytest.mark.parametrize("backend", ["numpy", "jax"])
def test_a_loop_runs_on_the_ports_value(backend):
    if backend == "jax":
        pytest.importorskip("jax")

    def y_end(u_max):
        loop = DiagramSystem()
        loop.add_subsystem(limited_pi(), "pi")
        loop.add_subsystem(Integrator(), "plant")
        loop.connect("pi", "u", "plant", "u")
        loop.connect("plant", "y", "pi", "y")
        loop.expose("r", "u_max")
        loop.inputs["r"].nominal_value = np.array([1.0])
        loop.inputs["u_max"].nominal_value = np.array([u_max])
        traj = loop.compute_trajectory(tf=2.0, backend=backend)
        return float(np.asarray(traj.x)[-1, -1])

    assert y_end(0.2) == pytest.approx(0.4, abs=1e-6)
    assert y_end(5.0) > 1.0


# The cart's boxes are open and its plan reads a law's mean: both are announced
pytestmark = [
    pytest.mark.filterwarnings("ignore:the state or input box has no finite bound"),
    pytest.mark.filterwarnings(
        "ignore:TrajectoryOptimizationPlanner is a deterministic"
    ),
]

# The pieces: a part held twice is one dict, and every tree function keeps it one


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


BACKENDS = ["numpy", pytest.param("jax", marks=pytest.mark.jax)]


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


# The MPC: a port binds the number at any path, and its tree is its own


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


# Every tool: its tree a ParamTree, the shared part one dict, its entry refusing a split


def spring_loop():
    """A law and a cart holding one spring: a diagram whose two blocks share a part."""
    spring = {"k": 1.0}
    cart = SpringCart(spring)
    cart.x0 = np.array([1.0, 0.0])
    return SpringLaw(spring) @ cart


def tools():
    """``{name: (tree, entry)}``: each tool's tree and the call that takes a tree back."""
    from minilink.planning import RRTPlanner
    from minilink.planning.environment import RolloutEnvironment
    from minilink.planning.planner import planner_at
    from minilink.simulation.simulator import Simulator

    problem = cart_problem()
    stepped = problem.discretize(0.1)
    J = cart_evaluator(problem)
    rrt = RRTPlanner(cart_problem())
    loop = spring_loop()
    sim = Simulator(loop, tf=0.1, dt=0.01)
    evaluator = spring_loop().compile()
    env = RolloutEnvironment(cart_problem(), dt=0.1, reward="stage", backend="numpy")
    x, u = np.array([1.0, 0.0]), np.zeros(0)

    def assign(holder):
        def entry(tree):
            holder.params = tree

        return entry

    return {
        "problem": (problem.params, assign(problem)),
        "step problem": (stepped.params, assign(stepped)),
        "evaluator J": (J.params, J),
        "host planner": (rrt.params, lambda tree: planner_at(rrt, tree)),
        "diagram": (loop.params, assign(loop)),
        "simulator": (sim.params, lambda tree: sim.solve(params=tree)),
        "compiled evaluator": (
            evaluator.params,
            lambda tree: evaluator.f(x, u, 0.0, tree),
        ),
        "RL environment": (env.model_params, None),
    }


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


# Script 1


# Script 2


# Script 3


# Script 10


# Script 11


# Script 6


# Script 5


# Script 7


def test_a_held_loops_run_scores_on_the_step_problems_own_sum():
    from minilink.planning import DynamicProgrammingPlanner
    from minilink.planning.evaluation import evaluate_trajectory

    plant = Pendulum()
    problem = PlanningProblem(
        plant,
        cost=QuadraticCost.from_system(plant, S=10.0 * np.eye(2)),
        x0=np.array([0.5, 0.0]),
        horizon=3.0,
        U=plant.input_box,
        discount_rate=0.5,
    )
    vi = DynamicProgrammingPlanner(problem, x_grid=(21, 21), u_grid=(5,), dt=0.1)
    vi.solve()
    law = vi.controller

    def policy(x, t):
        return np.asarray(law.outputs["u"].compute(None, x, t)).reshape(-1)

    # The law held over each period on the step problem's own step: the run carries the
    # running cost, so its score is J = Σ γᵏ c_k + γᴺ h
    held = problem.compile(law % 0.1, substeps=1, backend="numpy").trajectory()
    J_step = problem.discretize(0.1).rollout(policy).signals["J"][0, -1]
    J = float(np.squeeze(evaluate_trajectory(problem, held).raw_cost))
    np.testing.assert_allclose(J, J_step, rtol=1e-12)
