"""The integrated value iteration's backup, restyled to RULES §5 with its design unchanged.

The integrated planner builds its Bellman backup as a closure over three engines
(``backup_of``); this class keeps that design (the transition matrix ``P``, the
per-node loop, the JAX engine) and writes each engine as a method in the six blocks.
"""

from functools import partial

import numpy as np
from integrated.planning.value_iteration import (
    DynamicProgrammingPlanner,
    jax_backup,
)


class RestyledPlanner(DynamicProgrammingPlanner):
    """The integrated planner with its backup written as two textbook methods."""

    def backup_of(self):
        """The Bellman backup ``J_next ↦ (J, π)`` of the planner's engine."""
        grid = self.grid

        if self.backend == "jax":
            return jax_backup(grid, self.gamma, self.out_of_bound_cost)
        if self.method == "loop":
            return self.backward_step_loop

        # The successors' weights on the nodes, built once for every sweep
        P = grid.P if grid.P is not None else grid.transition_matrix(grid.x_next)

        return partial(self.backward_step_table, P=P)

    def backward_step_table(self, J_next, P):
        """One backward Bellman step over the tables, the successors read through ``P``."""
        grid = self.grid
        gamma = self.gamma
        failure_cost = self.out_of_bound_cost

        G = grid.G
        admissible = grid.x_next_ok
        S, A = G.shape

        # (P J)_i = J_next(x⁺_i): the cost-to-go one step ahead at every successor
        J_arrival = (P @ J_next).reshape(S, A)

        # Q(x, u) = g(x, u) dt + γ J_next(x⁺), the failure cost where x⁺ leaves X
        Q = np.where(admissible, G + gamma * J_arrival, failure_cost)

        # J(x) = min_u Q(x, u), π(x) = argmin_u Q(x, u)
        J = Q.min(axis=1)
        pi = Q.argmin(axis=1)

        return J, pi

    def backward_step_loop(self, J_next):
        """The same step as an explicit loop over nodes and actions."""
        grid = self.grid
        gamma = self.gamma
        failure_cost = self.out_of_bound_cost

        G = grid.G
        admissible = grid.x_next_ok
        S, A = G.shape
        J_interpolated = grid.field(J_next)

        # For every node and every action: Q = g dt + γ J_next(x⁺), or the failure cost
        Q = np.full((S, A), failure_cost, dtype=float)
        for i in range(S):
            for a in range(A):
                if admissible[i, a]:
                    J_arrival = float(J_interpolated.value(grid.x_next[i, a]))
                    Q[i, a] = G[i, a] + gamma * J_arrival

        # J(x) = min_u Q(x, u), π(x) = argmin_u Q(x, u)
        J = Q.min(axis=1)
        pi = Q.argmin(axis=1)

        return J, pi
