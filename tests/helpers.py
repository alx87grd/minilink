"""What several test files share: the backends, small problems, a drawn frame."""

import copy
import importlib.util

import numpy as np

from minilink import DynamicSystem, Pendulum, QuadraticCost
from minilink.core.geometry import Sphere
from minilink.core.params import flatten, set_leaf
from minilink.core.sets import BallSet
from minilink.dynamics.catalog.vehicles.steering import HolonomicMobileRobot
from minilink.graphical.animation import Animator
from minilink.planning.problems import PlanningProblem
from minilink.planning.spatial.collision import disc, mount
from minilink.planning.spatial.scene import Scene

HAS_JAX = importlib.util.find_spec("jax") is not None

X_START = np.array([-4.0, -4.0])
X_GOAL = np.array([4.0, 4.0])
GOAL_TOLERANCE = 0.5  # The goal region's radius


def make_holonomic_obstacle_problem():
    """Small holonomic robot with one spherical obstacle (RRT contract fixture)."""
    sys = HolonomicMobileRobot()  # dx = u
    sys.state.lower = np.array([-6.0, -6.0])
    sys.state.upper = np.array([6.0, 6.0])
    sys.inputs["u"].lower = np.array([-1.0, -1.0])
    sys.inputs["u"].upper = np.array([1.0, 1.0])

    scene = Scene(obstacles=(Sphere([0.0, 0.0], 1.0),))
    body = mount(disc(0.2), on=sys)
    X = sys.state.box & scene.clearance_field(body).as_set()
    Xf = BallSet(X_GOAL, GOAL_TOLERANCE)
    return PlanningProblem(sys=sys, x0=X_START, Xf=Xf, X=X, U=sys.input_box), X


X_UP = np.array([np.pi, 0.0])


def bounded_pendulum():
    plant = Pendulum()
    plant.state.lower = np.array([-np.pi, -6.0])
    plant.state.upper = np.array([np.pi, 6.0])
    return plant


def regulation():
    plant = bounded_pendulum()
    cost = QuadraticCost.from_system(plant, Q=np.eye(2), R=0.1 * np.eye(1))
    return PlanningProblem(
        plant,
        x0=np.zeros(2),
        cost=cost,
        X=plant.state.box,
        U=plant.input_box,
        discount_rate=0.5,
    )


def reach():
    plant = bounded_pendulum()
    cost = QuadraticCost.from_system(plant, x_bar=X_UP)
    return PlanningProblem(
        plant,
        x0=np.zeros(2),
        cost=cost,
        X=plant.state.box,
        U=plant.input_box,
        Xf=BallSet(X_UP, 0.5),
        horizon=5.0,
    )


GRID = dict(x_grid=(9, 9), u_grid=(3,), dt=0.1)


def edited(tree, changes):
    """A deep copy of a tool's complete ``tree`` with the leaves of ``changes`` (a nested dict) set: the tree a verb takes."""
    tree = copy.deepcopy(tree)
    for path, value in flatten(changes):
        set_leaf(tree, path, value)

    return tree


def small_rl_planner(**method_numbers):
    """A small RL planner on a bounded pendulum, built without training."""
    import warnings

    import pytest

    pytest.importorskip("jax")
    from minilink.learning import ReinforcementLearningPlanner

    plant = Pendulum()
    plant.inputs["u"].lower = np.array([-4.0])
    plant.inputs["u"].upper = np.array([4.0])
    problem = PlanningProblem(
        plant,
        x0=[0.1, 0.0],
        cost=QuadraticCost.from_system(plant),
        U=plant.input_box,
        horizon=np.inf,
    )
    with warnings.catch_warnings():
        warnings.simplefilter("ignore")  # the default discount's notice
        return ReinforcementLearningPlanner(
            problem,
            dt=0.1,
            hidden=(4,),
            n_rollouts=2,
            n_steps_per_update=8,
            **method_numbers,
        )


def resolve_draw_frame(system, x=None, u=None, t=0.0):
    x = np.asarray(system.x0 if x is None else x, dtype=float)
    if x.shape != (system.n,):
        x = np.zeros(system.n)
    u = system.u_nominal if u is None else np.asarray(u, dtype=float)
    animator = Animator(system)
    kinematic = system.get_kinematic_geometry()
    return animator.resolve_frame(x, u, t, kinematic=kinematic)


def geometry_smoke(system, x=None, u=None, t=0.0):
    frame = resolve_draw_frame(system, x, u, t)
    assert len(frame["primitives"]) == len(frame["transforms"])
    for transform in frame["transforms"]:
        transform = np.asarray(transform, dtype=float)
        assert transform.shape == (4, 4)
        assert np.all(np.isfinite(transform))


class Clock(DynamicSystem):
    """ẋ = t + u, so x(t) = x0 + (t² − t0²) / 2 at rest."""

    def __init__(self):
        super().__init__(1, input_dim=1, output_dim=1, expose_state=True)

    def f(self, x, u, t=0.0, params=None):
        return t + u
