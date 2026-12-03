"""What merging ``penalize_failure`` into ``failure_cost`` does to a script that passes only ``failure_cost``.

``teaching/reinforcement_learning/boat_parking_ppo.py`` writes ``PlanningProblem(..., failure_cost=50.0)``
without ``penalize_failure``: the learner charges 50 to a run that leaves the box (the tools always
charge a failure), and ``problem.evaluate`` reports the plain cost. Round 1 merges the two keywords,
``failure_cost`` a number meaning "charged", so the same line would make the judge charge it too.

This script takes a smaller case of the same shape (a pendulum, a box it leaves, a weak law) and
prints the judge's mean ``J`` under today's two readings: ``failure_cost=50`` alone (today's
``boat_parking_ppo``) and ``failure_cost=50`` with ``penalize_failure=True`` (what the merged keyword
would mean). The difference is what the teaching script's printed report would gain, silently.

    MINILINK_HEADLESS=1 MPLBACKEND=Agg PYTHONPATH=$PWD python cleanroom/round2/trajopt/test_failure_switch.py
"""

import numpy as np

import minilink as ml


def problem_with(**failure):
    plant = ml.Pendulum()
    box = ml.BoxSet(np.array([-1.0, -4.0]), np.array([1.0, 4.0]))
    cost = ml.QuadraticCost.from_system(plant, Q=np.eye(2), R=np.eye(1))
    return ml.PlanningProblem(
        plant,
        x0=ml.Uniform([-0.9, -0.5], [0.9, 0.5]),
        cost=cost,
        X=box,
        U=plant.input_box,
        horizon=5.0,
        **failure,
    )


def main():
    rows = []
    for label, failure in (
        ("failure_cost=50 (today's boat_parking_ppo)", {"failure_cost": 50.0}),
        ("failure_cost=50, penalize_failure=True (merged reading)", {"failure_cost": 50.0, "penalize_failure": True}),
    ):
        problem = problem_with(**failure)
        # A law that pushes the pendulum away from the bottom: some runs leave the box
        controller = ml.Gain(np.array([[8.0, 1.0]]))
        report = problem.evaluate(controller, dt=0.01, n_trials=40, key=1)
        failed = float(np.mean(np.asarray(report.failed)))
        rows.append((label, float(report.mean), failed))

    for label, mean, failed in rows:
        print(f"{label:<58} mean J = {mean:9.4f}   failed runs = {failed:.2f}")
    print(f"the judge's mean J moves by {rows[1][1] - rows[0][1]:.4f} under the merged reading")


if __name__ == "__main__":
    main()
