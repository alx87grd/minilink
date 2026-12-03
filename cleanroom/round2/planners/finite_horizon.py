"""Value iteration on a finite horizon: today's law per stage, the prototype, and a small extension of it.

Usage (worktree root, headless): python cleanroom/round2/planners/finite_horizon.py

The case the finite mode was built for (the improvement scan's planning#1, ruled PP-D2 on
2026-11-06): a problem with horizon T, where the textbook's exact dynamic programming gives a
law per stage pi_0 ... pi_{N-1} and J_k(x), and LQR's finite design gives K(t). The problem is
test_finite_horizon.py's double integrator (T = 1 s, dt = 0.02, N = 50).
"""

import sys
from pathlib import Path

import numpy as np

root = Path(__file__).resolve().parents[2] / "planners" / "prototype"
sys.path.insert(0, str(root))
import value_iteration as proto  # noqa: E402

from minilink import (  # noqa: E402
    DoubleIntegrator,
    DynamicProgrammingPlanner,
    LQRPlanner,
    PlanningProblem,
    QuadraticCost,
)
from minilink.core.system import System  # noqa: E402


def double_integrator(horizon=1.0):
    sys_ = DoubleIntegrator()
    sys_.state.lower = np.array([-2.0, -2.0])
    sys_.state.upper = np.array([2.0, 2.0])
    sys_.inputs["u"].lower = np.array([-4.0])
    sys_.inputs["u"].upper = np.array([4.0])
    cost = QuadraticCost.from_system(sys_, Q=np.eye(2), R=np.eye(1), S=np.eye(2))
    return PlanningProblem(
        sys_, x0=np.array([0.5, 0.0]), cost=cost, X=sys_.state.box, U=sys_.input_box,
        horizon=horizon,
    )


GRID = dict(x_grid=(41, 41), u_grid=(41,), dt=0.02)
OOB = 1e3
problem = double_integrator()
N = 50
XS = [np.array(x) for x in ([0.5, 0.0], [0.0, 0.5], [-0.4, 0.3])]

# --- Today: the problem's horizon picks the finite mode
today = DynamicProgrammingPlanner(problem, **GRID, out_of_bound_cost=OOB).solve()
t_today, J_today, pi_today = today.record.schedule
lqr = LQRPlanner(problem).solve()

# --- The prototype: solve() reads no horizon
planner = proto.DynamicProgrammingPlanner(problem, **GRID, out_of_bound_cost=OOB)
stationary = planner.solve()
receding = planner.solve_steps(N)


# --- The extension: the same sweep, every stage kept, the law read at the stage of t
class StagedLookupPolicy(System):
    """u = pi_i(x) for t in [t_i, t_{i+1}); stage 0, the full-horizon law, outside the horizon."""

    def __init__(self, grid, pi_stages, t_stages):
        super().__init__()
        self.laws = [proto.LookupPolicy(grid, pi) for pi in pi_stages]
        self.t = np.asarray(t_stages)
        self.add_input_port("x", dim=grid.n)
        self.add_output_port("u", dim=grid.actions.shape[1], function=self.ctl, dependencies="all")

    def ctl(self, x, u, t=0.0, params=None):
        i = np.searchsorted(self.t, t + 1e-9 * (self.t[1] - self.t[0]), side="right") - 1
        i = i if 0 <= i < len(self.laws) else 0
        return self.laws[i].ctl(x, u, t)


def finite_sweep(planner, N):
    """N backups from J_N = h, each stage's (J_k, pi_k) kept, forward in time."""
    grid = planner.grid
    S, A = grid.G.shape
    J = grid.H.copy()
    J_stages, pi_stages = [J], []
    for _ in range(N):
        # Q(x, u) = g dt + gamma J_{k+1}(x + f dt), the failure cost where the step leaves X
        Q = np.where(grid.x_next_ok, grid.G + planner.gamma * (grid.P @ J).reshape(S, A), planner.out_of_bound_cost)
        J, pi = Q.min(axis=1), Q.argmin(axis=1)
        J_stages.append(J)
        pi_stages.append(pi)
    t = problem.t0 + grid.dt * np.arange(N + 1)
    return t, np.array(J_stages[::-1]), np.array(pi_stages[::-1])


t_ext, J_ext, pi_ext = finite_sweep(planner, N)
law_ext = StagedLookupPolicy(planner.grid, pi_ext, t_ext)


def J_at(J_stages, t_stages, grid_field_of, x, t):
    i = int(np.searchsorted(t_stages, t + 1e-9, side="right") - 1)
    return float(grid_field_of(J_stages[i])(x))


print("Cost-to-go at t = 0 and t = 0.9 s (three states): today finite, LQR finite, prototype solve(), extension")
for x in XS:
    row = [
        today.cost_to_go(x, t=0.0), lqr.cost_to_go(x, t=0.0), stationary.cost_to_go(x),
        J_at(J_ext, t_ext, lambda J: planner.grid.field(J, outside=OOB), x, 0.0),
        today.cost_to_go(x, t=0.9), lqr.cost_to_go(x, t=0.9),
        J_at(J_ext, t_ext, lambda J: planner.grid.field(J, outside=OOB), x, 0.9),
    ]
    print(
        f"  x {x}: t=0  today {row[0]:.6f}  LQR {row[1]:.6f}  proto solve() {row[2]:.6f}  ext {row[3]:.6f}"
        f" | t=0.9  today {row[4]:.6f}  LQR {row[5]:.6f}  ext {row[6]:.6f}"
    )
print(f"prototype solve(): {stationary.record.n_iterations} sweeps (to tol, the horizon ignored)")

# Stage tables, today against the extension, on the nodes feasible on both sides
feasible = (J_today < OOB * (1 - 2e-3)) & (J_ext < OOB * (1 - 2e-3))
dJ = np.max(np.abs(J_today[feasible] - J_ext[feasible]))
same_pi = np.mean((pi_today == pi_ext)[feasible[:-1]])
print(f"stage tables: max |J_today - J_ext| on feasible nodes {dJ:.3e}; pi equal on {same_pi:.4%} of them")
print(f"stage-0 J: receding solve_steps(N) equals ext J_0: {np.allclose(receding.record.J[feasible[0]], J_ext[0][feasible[0]], rtol=0, atol=1e-9)}")

# The laws at a state over time: today's staged law, the extension's, and the prototype's stage-0 law
x = np.array([1.0, 0.5])
for t in (0.0, 0.5, 0.95, 2.0):
    u_today = today.controller.action(x, t=t)
    u_ext = law_ext.ctl(None, x, t)
    u_rec = receding.controller.ctl(None, x, t)
    print(f"  u at x {x}, t {t:4.2f}: today {u_today}  extension {u_ext}  prototype solve_steps(N) {u_rec}")
