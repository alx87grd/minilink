"""Item 9 (i): the operators' merge rule on a plant box built by ``>>``.

Run from the worktree root, headless:
    MINILINK_HEADLESS=1 MPLBACKEND=Agg PYTHONPATH=$PWD python cleanroom/round2/core-2/test_merge_rule_plant_box.py

The case the nesting rule of ``@`` was built for (commit 752ee0358, 2026-10-13: "pid @ (sat >>
plant) keeps the roles ... A plant box gives its own state to an x controller"): a law closed on
a plant box made by ``>>``, here an input saturation ahead of the pendulum.

1. Today: ``lqr @ (Saturation >> Pendulum)`` builds, the law reads the pendulum's state, and the
   blocks sit under the roles ``controller`` and ``plant``.
2. Reviewer B's prototype (merge what an operator built): the same expression, through hosted
   leaves; does the law still find the state ``x``, and which ids does the loop hold?
3. The same with an error-driven law, ``PID @ (Saturation >> Pendulum)``, on both.
"""

import sys

import numpy as np

from minilink import PID, InvertedPendulum, Saturation, lqr

sys.path.insert(0, "cleanroom/core-b/prototype")
import minicore as mc  # noqa: E402


def today_case(law):
    plant = InvertedPendulum()
    loop = law @ (Saturation(-5.0, 5.0) >> plant)
    loop.x0 = np.concatenate([np.zeros(loop.n - 2), [0.4, 0.0]]) if loop.n > 2 else np.array([0.4, 0.0])
    traj = loop.compute_trajectory(tf=3.0)
    print(f"   blocks {sorted(loop.subsystems)}; traj.of('plant') has {list(traj.of('plant').signals)[:3]}")
    print(f"   final state {np.round(np.asarray(traj.x)[:, -1], 6)}")


def prototype_case(law):
    plant = InvertedPendulum()
    try:
        box = mc.Saturation(-5.0, 5.0) >> mc.Hosted(plant)
        loop = mc.Hosted(law) @ box
        print(f"   blocks {sorted(loop.subsystems)}; 'plant' among them: {'plant' in loop.subsystems}")
    except Exception as error:
        print(f"   {type(error).__name__}: {error}")


def main():
    plant = InvertedPendulum()
    K = lqr(plant, np.diag([10.0, 1.0]), np.eye(1))
    print("1. today, lqr @ (Saturation >> InvertedPendulum):")
    today_case(K)
    print("2. prototype, the same:")
    prototype_case(K)
    print("3. today, PID @ (Saturation >> InvertedPendulum):")
    today_case(PID(Kp=20.0, Kd=2.0))
    print("3. prototype, the same:")
    prototype_case(PID(Kp=20.0, Kd=2.0))


if __name__ == "__main__":
    main()
