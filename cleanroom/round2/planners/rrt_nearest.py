"""RRT*'s nearest search: brute force against the k-d tree, on teaching's rrt_star_live.py problem.

Usage (worktree root, headless): python cleanroom/round2/planners/rrt_nearest.py METHOD ITERATIONS
METHOD: brute_force | kd_tree. Same seed and settings as the script, no live plot.
"""

import sys
import time

import numpy as np

from minilink import BallSet, HolonomicMobileRobot, PlanningProblem, RRTStarPlanner
from minilink.core.geometry import Sphere
from minilink.planning.search.extenders import SteeringExtender
from minilink.planning.search.steering import StraightLineSteering
from minilink.planning.spatial.collision import disc, mount
from minilink.planning.spatial.scene import Scene

method, iterations = sys.argv[1], int(sys.argv[2])

robot = HolonomicMobileRobot()
robot.state.lower = np.array([-6.0, -6.0])
robot.state.upper = np.array([6.0, 6.0])
robot.inputs["u"].lower = np.array([-1.0, -1.0])
robot.inputs["u"].upper = np.array([1.0, 1.0])
scene = Scene(
    obstacles=(
        Sphere([0.0, 0.0], 1.1), Sphere([2.5, 1.0], 0.85), Sphere([-2.0, -1.5], 0.8),
        Sphere([1.0, -2.5], 0.75), Sphere([-3.0, 2.0], 0.7), Sphere([3.5, -2.0], 0.7),
        Sphere([-1.0, 3.0], 0.65), Sphere([4.0, 2.5], 0.6),
    )
)
body = mount(disc(0.22), on=robot)
free_space = robot.state.box & scene.clearance_field(body).as_set()
problem = PlanningProblem(
    robot, x0=np.array([-4.5, -4.5]), Xf=BallSet(np.array([4.5, 4.5]), 0.35),
    X=free_space, U=robot.input_box,
)
extender = SteeringExtender(StraightLineSteering(speed=1.0), max_distance=0.55, resolution=0.05)
planner = RRTStarPlanner(
    problem, extender=extender, seed=2, goal_bias=0.08, max_iterations=iterations,
    optimize_after_goal=True, cost_tol=0.02, convergence_patience=600, nearest_method=method,
)
start = time.perf_counter()
solution = planner.solve()
elapsed = time.perf_counter() - start
print(
    f"{method:11s} {elapsed:7.2f} s  nodes {len(planner.tree.nodes) if hasattr(planner.tree, 'nodes') else '?'}  "
    f"path_cost {solution.record.path_cost:.6f}"
)
