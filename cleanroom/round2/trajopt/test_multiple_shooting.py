"""Multiple shooting on the round-1 prototype: one defect function swapped into the one-body collocation.

The question: ROADMAP §4.1 names ``multiple_shooting`` as GRO860 surface and the robotics notes
define it (``planif_dyn.tex``, "Tir multiple"). Round 1 drops it as having no user. Can the
prototype's one-body transcription carry it in a few lines, with today's numbers?

Today's ``MultipleShootingTranscription`` keeps collocation's decision vector and objective and
replaces the trapezoid defect by ``x_{k+1} − RK4(x_k, u_k, u_{k+1})``, the input linear between
knots. The prototype below does the same by overriding one method.

Run from the worktree root, headless:

    MINILINK_HEADLESS=1 MPLBACKEND=Agg PYTHONPATH=$PWD \
        python cleanroom/round2/trajopt/test_multiple_shooting.py
"""

import pathlib
import sys
import time

import numpy as np

HERE = pathlib.Path(__file__).resolve().parent
PROTOTYPE = HERE.parent.parent / "trajopt" / "prototype"
sys.path.insert(0, str(PROTOTYPE))

import problem as proto_problem  # noqa: E402
import trajopt as proto_trajopt  # noqa: E402

import minilink as ml  # noqa: E402
from minilink.core.backends import array_module  # noqa: E402
from minilink.core.sets import SingletonSet  # noqa: E402


class MultipleShootingPlanner(proto_trajopt.TrajectoryOptimizationPlanner):
    """The prototype with the RK4 defect: the knots and the objective are collocation's."""

    def equalities(self, X, U, p, collocation):
        xp = array_module(X, U)
        h = self.knot_spacing
        t = p["t0"] + h * xp.arange(self.n_steps + 1)

        def f(x, u, t_k):
            return self.plant.f(x, u, t_k, p["plant"])

        # One RK4 step from x_k, the input linear from u_k to u_{k+1}
        def rk4(x, u0, u1, t_k):
            um = 0.5 * (u0 + u1)
            k1 = f(x, u0, t_k)
            k2 = f(x + 0.5 * h * k1, um, t_k + 0.5 * h)
            k3 = f(x + 0.5 * h * k2, um, t_k + 0.5 * h)
            k4 = f(x + h * k3, u1, t_k + h)
            return x + h / 6.0 * (k1 + 2.0 * k2 + 2.0 * k3 + k4)

        if xp is np:
            x_next = np.stack([rk4(*args) for args in zip(X[:-1], U[:-1], U[1:], t[:-1])])
        else:
            import jax

            x_next = jax.vmap(rk4)(X[:-1], U[:-1], U[1:], t[:-1])

        # x_{k+1} − RK4(x_k, u_k, u_{k+1}) = 0,  x_0 = x0,  x_N = x_f
        rows = [X[0] - p["x0"], (X[1:] - x_next).reshape(-1)]
        if isinstance(self.problem.Xf, SingletonSet):
            rows.append(X[-1] - self.problem.Xf.point)

        return xp.concatenate(rows)


def build(PlanningProblem):
    plant = ml.CartPole()
    plant.inputs["u"].lower[0] = -10.0
    plant.inputs["u"].upper[0] = 10.0
    x_goal = np.array([0.0, np.pi, 0.0, 0.0])
    cost = ml.QuadraticCost.from_system(plant, Q=np.diag([1.0, 1.0, 0.0, 0.0]), R=np.diag([0.01]), x_bar=x_goal)
    problem = PlanningProblem(
        plant, x0=np.zeros(4), Xf=ml.SingletonSet(x_goal), cost=cost, X=plant.state.box, U=plant.input_box, horizon=4.0
    )
    return problem


def main():
    options = {"maxiter": 500}
    rows = {}

    start = time.perf_counter()
    today = ml.TrajectoryOptimizationPlanner(
        build(ml.PlanningProblem), n_steps=40, transcription="multiple_shooting", backend="jax", options=options
    ).solve()
    rows["today"] = (today.record.J, today.record.success, today.record.n_iterations, time.perf_counter() - start)

    start = time.perf_counter()
    proto = MultipleShootingPlanner(
        build(proto_problem.PlanningProblem), n_steps=40, backend="jax", options=options
    ).solve()
    rows["prototype"] = (proto.record.J, proto.record.success, proto.record.n_iterations, time.perf_counter() - start)

    # The plan's open-loop replay: both plans' x(T) under the simulator, RK4 at 1 ms
    finals = {}
    for side, solution in (("today", today), ("prototype", proto)):
        plant = ml.CartPole()
        plant.x0 = np.zeros(4)
        trajectory = (solution.controller >> plant).compute_trajectory(tf=4.0, dt=1e-3, solver="rk4")
        finals[side] = trajectory.of("CartPole").x[:, -1]

    print("cart-pole swing-up, multiple shooting, 40 knots, JAX, SLSQP maxiter 500")
    print(f"{'side':>10} {'J':>14} {'success':>8} {'iterations':>10} {'wall [s]':>9}")
    for side, (J, success, n_it, wall) in rows.items():
        print(f"{side:>10} {J:>14.8f} {str(success):>8} {n_it:>10d} {wall:>9.2f}")
    print("relative J difference:", abs(rows["today"][0] - rows["prototype"][0]) / abs(rows["today"][0]))
    for side, x in finals.items():
        print(f"open-loop replay x(T) {side:>9}:", np.array2string(np.asarray(x), precision=4))
    print("override: 36 physical lines (the class above), no other change to the prototype")


if __name__ == "__main__":
    main()
