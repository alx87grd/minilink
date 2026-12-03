"""The NumPy evaluation cost per call of a closed loop: today's evaluator against the two prototypes.

The compile-once work wrote the NumPy diagram evaluator's buffers in place "back to main's speed";
the Basic tier (CONSTITUTION invariant 5) runs every fixed-step simulation through this call.
``lqr @ CartPole`` (a static law on a plant) and ``pid @ Pendulum``; warm, median of 7 x 2 000 calls of ``f``.

Run from the worktree root: PYTHONPATH=$PWD (both prototypes are put on the path here).
"""

import sys
import time

import numpy as np

sys.path.insert(0, "cleanroom/core-b/prototype")
sys.path.insert(0, "cleanroom/core-a")

import minicore as mc  # noqa: E402
from prototype.adopt import adopt  # noqa: E402
from prototype.compile import compile_system  # noqa: E402

from minilink import PID, CartPole, Pendulum, lqr  # noqa: E402


def median_call(f, x, u):
    f(x, u, 0.0)
    times = []
    for _ in range(7):
        start = time.perf_counter()
        for _ in range(2000):
            f(x, u, 0.0)
        times.append((time.perf_counter() - start) / 2000)
    return 1e6 * sorted(times)[3]


def hosted(diagram):
    """The diagram rebuilt in core B's prototype, its leaves hosted."""
    proto = mc.DiagramSystem()
    for id, sub in diagram.subsystems.items():
        proto.add_subsystem(mc.Hosted(sub), id)
    for port, p in diagram.inputs.items():
        proto.add_input_port(port, p.dim, p.nominal_value)
    for target, wires in diagram.connections.items():
        for target_port, (source_id, source_port) in wires.items():
            if target == "output":
                proto.connect_new_output_port(source_id, source_port, target_port)
            else:
                proto.connect(source_id, source_port, target, target_port)
    return proto


def main():
    plant = CartPole()
    loops = {
        "lqr(CartPole) @ CartPole": lqr(
            plant, np.eye(4), np.eye(1), x_bar=np.zeros(4), u_bar=np.zeros(1)
        )
        @ plant,
        "PID @ Pendulum": PID(Kp=10.0, Kd=2.0) @ Pendulum(),
    }
    for name, loop in loops.items():
        x = np.array(loop.x0, dtype=float) + 0.1
        u = np.array(loop.u_nominal, dtype=float)
        today = loop.compile(backend="numpy")
        a = compile_system(adopt(loop), backend="numpy")
        row = {"today": median_call(today.f, x, u), "core A": median_call(a.f, x, u)}
        try:
            b = mc.compile_system(hosted(loop), backend="numpy")
            row["core B"] = median_call(b.f, x, u)
            agree_b = np.abs(b.f(x, u, 0.0) - today.f(x, u, 0.0)).max()
        except Exception as error:  # noqa: BLE001
            row["core B"] = float("nan")
            agree_b = f"{type(error).__name__}: {error}"
        agree_a = np.abs(a.f(x, u, 0.0) - today.f(x, u, 0.0)).max()
        print(
            f"{name:26s} "
            + "  ".join(f"{k} {v:6.1f} us" for k, v in row.items())
            + f"   |f_A - f_today| {agree_a:.1e}  |f_B - f_today| {agree_b}"
        )


if __name__ == "__main__":
    main()
