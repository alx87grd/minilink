"""Shared planning fixtures for RRT / RRT* contract tests."""

from __future__ import annotations

import copy

import numpy as np

from minilink.core.geometry import Sphere
from minilink.core.params import flatten, set_leaf
from minilink.core.sets import BallSet
from minilink.dynamics.catalog.vehicles.steering import HolonomicMobileRobot
from minilink.planning.problems import PlanningProblem
from minilink.planning.spatial.collision import disc, mount
from minilink.planning.spatial.scene import Scene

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
    from minilink import Pendulum, QuadraticCost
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
