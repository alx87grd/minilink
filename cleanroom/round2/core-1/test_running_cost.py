"""Where the running cost is integrated: today's evaluator against a caller-side augmentation on core B.

The ruling it serves (the core-vision decision on the stage cost, 2026-10-27): the stage cost
``c_k = ∫ e^{−ρτ} g(x_plant, u_plant) dτ`` is integrated with the state, by the same scheme and
substeps, read at the plant's own state and input in the pass that computes ``dx``, so the
judge, value iteration and the learners score one ``J``. Every location of round 1's options
can meet it; the question is what the location costs.

Here a continuous loop ``PID @ Pendulum`` scored on a quadratic cost over 5 s at ``dt = 0.01``:
today's ``J`` (``problem.compile(loop, dt)``), then core B's compiled loop with the cost carried
by the caller in an augmented right side ``ż = [f; g]`` (RK4, the same step), the plant's input
read from ``signals`` (a second signal pass per stage), then from one pass that returns both.

Run from the worktree root: PYTHONPATH=$PWD.
"""

import sys

import numpy as np

sys.path.insert(0, "cleanroom/core-b/prototype")
sys.path.insert(0, "cleanroom/round2/core-1")

import minicore as mc  # noqa: E402
from test_numpy_speed import hosted  # noqa: E402

from minilink import PID, Pendulum, PlanningProblem, QuadraticCost  # noqa: E402

TF, DT = 5.0, 0.01

plant = Pendulum()
plant.x0 = np.array([0.5, 0.0])
loop = PID(Kp=10.0, Ki=1.0, Kd=2.0) @ plant
cost = QuadraticCost.from_system(plant, Q=np.eye(2), R=0.1 * np.eye(1))
problem = PlanningProblem(plant, x0=plant.x0, cost=cost, horizon=TF)

# Today: the judge's J, the cost integrated in core's evaluator (rollout_with_cost)
J = problem.compile(loop, DT)
J_today = float(J())

# Core B: the cost on the caller's side
compiled = mc.compile_system(hosted(loop), backend="numpy")
plant_slice = slice(compiled.n - plant.n, compiled.n)
for leaf in compiled.leaves:
    if leaf["path"] == ("plant",):
        plant_slice = leaf["x"]
r = np.asarray(loop.u_nominal, dtype=float)
passes = {"n": 0}
signals = compiled.signals


def counted_signals(*args, **kwargs):
    passes["n"] += 1
    return signals(*args, **kwargs)


compiled.signals = counted_signals
f_plain = compiled.f


def rhs_two_passes(z, t):
    x = z[:-1]
    dx = f_plain(x, r, t)
    u_plant = compiled.signals(x, r, t)["plant:u"]
    g = cost.g(x[plant_slice], u_plant, t)
    return np.concatenate([dx, [g]])


def rk4(rhs, z, t, h):
    k1 = rhs(z, t)
    k2 = rhs(z + 0.5 * h * k1, t + 0.5 * h)
    k3 = rhs(z + 0.5 * h * k2, t + 0.5 * h)
    k4 = rhs(z + h * k3, t + h)
    return z + h / 6.0 * (k1 + 2.0 * k2 + 2.0 * k3 + k4)


def run(rhs):
    x0 = np.concatenate([np.zeros(compiled.n - plant.n), plant.x0])
    x0[plant_slice] = plant.x0
    z = np.concatenate([x0, [0.0]])
    n = round(TF / DT)
    for k in range(n):
        z = rk4(rhs, z, k * DT, DT)
    return z[-1] + float(cost.h(z[:-1][plant_slice], TF))


J_caller = run(rhs_two_passes)
print(f"today's J (core evaluator, rollout_with_cost) : {J_today:.15f}")
print(f"core B, cost on the caller's side            : {J_caller:.15f}   "
      f"|diff| {abs(J_caller - J_today):.2e}, relative {abs(J_caller - J_today) / J_today:.2e}")
print(f"signal passes for the cost alone: {passes['n']} on {round(TF / DT)} RK4 steps "
      f"(one extra pass per stage beside f's own)")
