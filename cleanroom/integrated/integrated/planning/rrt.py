"""Rapidly-exploring random tree: a kinodynamic search from the start to the goal set.

The planners prototype (round 1) with round 2's amendments: an edge is integrated by RK4, as
today's extender does, and the record reports the path's ``∫ g dt`` where the problem has a cost
(its duration otherwise) beside its duration (defect 9, pick (b)). RRT* and the live drawing are
not built here: today's stay borrowed (BORROWED.md).
"""

from __future__ import annotations

import time
from dataclasses import dataclass

import numpy as np

from minilink.blocks.sources import TrajectorySource
from minilink.core.trajectory import Trajectory
from minilink.planning.planner import Planner
from minilink.planning.results import PlanningSolution

###############################################################################
# Public API
###############################################################################


class KinodynamicExtender:
    """
    Motion primitives: each control held for ``horizon`` from a node, integrated in ``n_steps`` RK4 steps.

    ``edges(x, t, sys)`` returns one edge per control, an edge being
    ``(t, x, u)`` sampled at its steps.
    """

    def __init__(self, controls, horizon=0.3, n_steps=6):
        self.controls = [np.atleast_1d(np.asarray(u, dtype=float)) for u in controls]
        self.horizon = float(horizon)
        self.n_steps = int(n_steps)

    @classmethod
    def bang_bang(cls, problem, horizon=0.3, n_steps=6):
        """The corners of the input box and its centre: the default primitives."""
        box = problem.U.bounding_box()
        lower, upper = box.lower, box.upper
        corners = np.stack(
            np.meshgrid(*zip(lower, upper), indexing="ij"), axis=-1
        ).reshape(-1, len(lower))
        controls = list(corners) + [0.5 * (lower + upper)]
        return cls(controls, horizon, n_steps)

    def edges(self, x, t, sys):
        dt = self.horizon / self.n_steps
        edges = []
        for u in self.controls:
            ts = t + dt * np.arange(self.n_steps + 1)
            xs = np.empty((self.n_steps + 1, x.size))
            xs[0] = x
            for k in range(self.n_steps):
                # x_{k+1} = x_k + (dt / 6)(k1 + 2 k2 + 2 k3 + k4), u held
                k1 = sys.f(xs[k], u, ts[k])
                k2 = sys.f(xs[k] + 0.5 * dt * k1, u, ts[k] + 0.5 * dt)
                k3 = sys.f(xs[k] + 0.5 * dt * k2, u, ts[k] + 0.5 * dt)
                k4 = sys.f(xs[k] + dt * k3, u, ts[k] + dt)
                xs[k + 1] = xs[k] + dt / 6.0 * (k1 + 2.0 * k2 + 2.0 * k3 + k4)
            edges.append((ts, xs, u))
        return edges


@dataclass(frozen=True, kw_only=True)
class TreeSearchRecord:
    """The account of the search: whether the goal was reached, the tree, the path's cost."""

    reached_goal: bool
    n_nodes: int
    n_iterations: int
    path_cost: float
    duration: float
    solve_time_s: float
    states: np.ndarray
    parents: np.ndarray

    @property
    def success(self) -> bool:
        return self.reached_goal

    def __str__(self):
        state = (
            "goal reached" if self.reached_goal else "goal not reached (best effort)"
        )
        return (f"RRT: {state}, {self.n_nodes} nodes after {self.n_iterations} iterations, path cost "
                f"{self.path_cost:.3g} over {self.duration:.3g} s, {self.solve_time_s:.2f} s")


class RRTPlanner(Planner):
    """
    RRT (LaValle): grow a tree from ``x0`` toward random states of ``X`` until a node lies in ``Xf``.

    The plan is the tree's path to the goal (else to the node nearest the
    goal), handed out as the held inputs of its edges.
    """

    def __init__(
        self, problem, *, extender=None, seed=0, max_iterations=5000, goal_bias=0.05
    ):
        super().__init__(problem)
        self.extender = (
            KinodynamicExtender.bang_bang(problem) if extender is None else extender
        )
        self.seed = seed
        self.max_iterations = int(max_iterations)
        self.goal_bias = float(goal_bias)

    def solve(self, *, verbose=False) -> PlanningSolution:
        problem = self.problem
        sys = problem.sys
        X = problem.X
        Xf = problem.Xf
        goal = np.asarray(problem.goal_point(), dtype=float)
        lower, upper = sampling_box_of(problem)
        rng = np.random.default_rng(self.seed)
        start = time.perf_counter()

        # The tree: one row per node, its parent, the edge that reached it
        states = [np.asarray(problem.x0, dtype=float)]
        times = [problem.t0]
        parents = [-1]
        edges = [None]
        costs = [0.0]
        goal_node = None

        i = 0
        for i in range(1, self.max_iterations + 1):
            # Sample: the goal with probability goal_bias, else a state of the box
            if rng.random() < self.goal_bias:
                x_rand = goal
            else:
                x_rand = rng.uniform(lower, upper)

            # Nearest: the node closest to the sample
            nearest = int(
                np.argmin(np.linalg.norm(np.asarray(states) - x_rand, axis=1))
            )

            # Extend: the primitive whose end comes closest, every sample of it in X
            candidates = [
                edge
                for edge in self.extender.edges(states[nearest], times[nearest], sys)
                if all(X.contains(x) for x in edge[1])
            ]
            if not candidates:
                continue
            edge = min(candidates, key=lambda e: np.linalg.norm(e[1][-1] - x_rand))

            # Add: the edge's end as a node
            states.append(edge[1][-1])
            times.append(edge[0][-1])
            parents.append(nearest)
            edges.append(edge)
            costs.append(costs[nearest] + edge_cost(edge, problem.cost))


            # Goal: stop on the first node in Xf
            if Xf.contains(states[-1]):
                goal_node = len(states) - 1
                break

        reached = goal_node is not None
        if not reached:
            goal_node = int(
                np.argmin(np.linalg.norm(np.asarray(states) - goal, axis=1))
            )
        path = path_to(goal_node, parents)
        trajectory = trajectory_of(path, edges, states[0], problem.t0, sys.m)

        record = TreeSearchRecord(
            reached_goal=reached,
            n_nodes=len(states),
            n_iterations=i,
            path_cost=costs[goal_node],
            duration=float(times[goal_node] - problem.t0),
            solve_time_s=time.perf_counter() - start,
            states=np.asarray(states),
            parents=np.asarray(parents),
        )
        if verbose:
            print(record)

        controller = TrajectorySource(trajectory.t, trajectory.u, hold="zoh")
        self.last_solution = PlanningSolution(
            problem=problem, controller=controller, record=record, trajectory=trajectory
        )
        return self.last_solution

    def plot_tree(self, *, x_axis=0, y_axis=1, show=True):
        """The tree's edges and the path, on two state axes."""
        import matplotlib.pyplot as plt

        record = self.last_solution.record
        fig, ax = plt.subplots()
        for child, parent in enumerate(record.parents):
            if parent >= 0:
                a, b = record.states[parent], record.states[child]
                ax.plot(
                    [a[x_axis], b[x_axis]], [a[y_axis], b[y_axis]], color="0.7", lw=0.5
                )
        x = self.last_solution.trajectory.x
        ax.plot(x[x_axis], x[y_axis], color="tab:red")
        return fig


###############################################################################
# Internal machinery
###############################################################################


def sampling_box_of(problem):
    """The box the samples are drawn in: ``X``'s bounding box held inside the plant's state box."""
    box = problem.X.bounding_box()
    lower = np.maximum(box.lower, problem.sys.state.lower)
    upper = np.minimum(box.upper, problem.sys.state.upper)
    return lower, upper


def edge_cost(edge, cost):
    """``∫ g dt`` along an edge, one Euler sum; its duration on a problem with no cost."""
    t, x, u = edge
    dt = np.diff(t)
    if cost is None:
        return float(t[-1] - t[0])
    return float(sum(cost.g(x[k], u, t[k]) * dt[k] for k in range(len(dt))))


def path_to(node, parents):
    path = []
    while node > 0:
        path.append(node)
        node = parents[node]
    return path[::-1]


def trajectory_of(path, edges, x0, t0, m):
    """The path's edges joined: ``(t, x, u)`` with the input held over each step, the last one repeated at the end."""
    if not path:
        return Trajectory(
            np.array([t0, t0 + 1e-6]), np.stack([x0, x0], axis=1), np.zeros((m, 2))
        )
    t = [edges[path[0]][0][0]]
    x = [edges[path[0]][1][0]]
    u = []
    for node in path:
        ts, xs, uk = edges[node]
        t.extend(ts[1:])
        x.extend(xs[1:])
        u.extend([uk] * (len(ts) - 1))
    u.append(u[-1])
    return Trajectory(np.asarray(t), np.asarray(x).T, np.asarray(u).T)
