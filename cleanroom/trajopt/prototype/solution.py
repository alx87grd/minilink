"""What a planner returns, and the base every planner shares."""

from __future__ import annotations

from dataclasses import dataclass


@dataclass(frozen=True)
class PlanningSolution:
    """
    The controller a loop closes on (or the source of an open-loop plan), the plan
    it predicts, the method's cost-to-go, its record, and the step its score
    integrates on.
    """

    problem: object
    controller: object
    trajectory: object = None
    cost_to_go: object = None
    record: object = None
    dt: float | None = None

    @property
    def success(self):
        return bool(self.record.success)

    @property
    def open_loop(self):
        return self.controller.m == 0

    def plot_trajectory(self, **kwargs):
        if self.trajectory is not None:
            return self.problem.sys.plot_trajectory(self.trajectory, **kwargs)
        return self.problem.compile(self).loop.plot_trajectory(**kwargs)

    def animate(self, **kwargs):
        return self.problem.sys.animate(self.trajectory, **kwargs)


class Planner:
    """The base: the problem, and the last solution its views draw (``solve`` is the planner's one verb)."""

    def __init__(self, problem):
        self.problem = problem
        self.last_solution = None

    @property
    def controller(self):
        return self.last_solution.controller

    def cost_to_go(self, x, t=None):
        return self.last_solution.cost_to_go(x) if t is None else self.last_solution.cost_to_go(x, t=t)

    def plot_trajectory(self, **kwargs):
        return self.last_solution.plot_trajectory(**kwargs)

    def animate(self, **kwargs):
        return self.last_solution.animate(**kwargs)
