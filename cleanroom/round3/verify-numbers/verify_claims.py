"""Reproduce the synthesis figures that no runner prints, on today's code.

    MINILINK_HEADLESS=1 MPLBACKEND=Agg PYTHONPATH=$PWD \
        python cleanroom/round3/verify-numbers/verify_claims.py > cleanroom/round3/verify-numbers/reruns/verify_claims.txt

1. The flagship swing-up (R1 §5.1 d1, R2 §5.1 d1): at the default ``maxiter`` SLSQP stops
   unconverged with a defect of 1.6e-3; at 500 it converges in 179 iterations, "about 2 s".
2. The open-loop plan's score (R1 §5.1 d2): 41.22 on the knot spacing, 42.20 at 0.05 to 0.002 s.

Each figure is printed beside the claim. The scripts' own constructions are copied, not imported,
so the examples are not run with their plots.
"""

import time

import numpy as np

from minilink import (
    CartPole,
    PlanningProblem,
    QuadraticCost,
    SingletonSet,
    TrajectoryOptimizationPlanner,
)


def swing_up():
    plant = CartPole()
    plant.inputs["u"].lower[0] = -10.0
    plant.inputs["u"].upper[0] = 10.0
    x_start = np.array([0.0, 0.0, 0.0, 0.0])
    x_goal = np.array([0.0, np.pi, 0.0, 0.0])
    cost = QuadraticCost.from_system(
        plant, Q=np.diag([1.0, 1.0, 0.0, 0.0]), R=np.diag([0.01]), x_bar=x_goal
    )
    problem = PlanningProblem(
        plant,
        x0=x_start,
        Xf=SingletonSet(x_goal),
        cost=cost,
        X=plant.state.box,
        U=plant.input_box,
        horizon=4.0,
    )
    print("1. Swing-up (examples/cartpole_swingup_trajopt.py's problem, n_steps 40, JAX)")
    for options in (None, {"maxiter": 500}):
        planner = TrajectoryOptimizationPlanner(
            problem,
            n_steps=40,
            transcription="direct_collocation",
            backend="jax",
            **({"options": options} if options else {}),
        )
        start = time.perf_counter()
        solution = planner.solve()
        wall = time.perf_counter() - start
        record = solution.record
        fields = {
            name: getattr(record, name)
            for name in ("success", "n_iterations", "cost", "J", "max_defect", "constraint_violation")
            if hasattr(record, name)
        }
        print(f"   options={options}: {fields}  wall {wall:.1f} s (one warm-ish run)")
        print("   record:", str(record).replace("\n", " | "))


def open_loop_score():
    print("\n2. Open-loop plan scored on a step (examples/pendulum_compare_planner.py's problem)")
    # Only the problem and the trajectory-optimization plan are needed: rebuild them from the
    # script's first section, cut before value iteration.
    source = open("examples/pendulum_compare_planner.py").read()
    head = source.split("lqr = ")[0]
    namespace = {"__name__": "verify"}
    exec(compile(head, "pendulum_compare_planner(head)", "exec"), namespace)
    problem = namespace["problem"]
    plan = TrajectoryOptimizationPlanner(
        problem, n_steps=25, transcription="direct_collocation"
    ).solve()
    for dt in (None, 0.2, 0.05, 0.01, 0.002):
        result = problem.evaluate(plan, dt=dt)
        print(f"   dt={dt}: J = {float(result.mean):.4f}")


if __name__ == "__main__":
    swing_up()
    open_loop_score()
