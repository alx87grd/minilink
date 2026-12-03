"""jaxnet's sampled diagram (an implicit net on its clock, a body and a cable integrated
inside each period) on today's library and on core A's prototype.

Today the continuous part is wrapped by hand as ``SampledSystem(plant, h, substeps=100,
kind="plant")`` (jaxnet ``tests/test_solvers.py``). The question: does a design with no
``kind=`` and no plant wrapper (the plant integrated by substeps inside the tick) carry the
case, and give the same numbers?

Run headless from the worktree root, with ``cleanroom/core-a`` and ``/home/user/jaxnet`` on
the path (see ``run_all.sh``).
"""

import sys
import time

import numpy as np

sys.path.insert(0, "/home/user/jaxnet")
sys.path.insert(0, "/home/user/jaxnet/tests")

from prototype.adopt import Foreign  # noqa: E402
from prototype.compile import compile_system  # noqa: E402
from prototype.diagram import DiagramSystem as ProtoDiagram  # noqa: E402
from prototype.diagram import SampledSystem as ProtoSampled  # noqa: E402
from test_solvers import Cable, RigidBody, hanging_panel  # noqa: E402

from minilink.core.diagram import DiagramSystem  # noqa: E402
from minilink.core.discrete.sampled_diagram import SampledDiagramSystem  # noqa: E402
from minilink.core.discrete.sampled_system import SampledSystem  # noqa: E402

H = 0.1  # [s] the net's clock
SUBSTEPS = 100
TF = 5.0  # [s]
N_TICKS = round(TF / H)


def parts():
    net = hanging_panel("implicit", step=H)
    mesh = net.source.mesh
    bottom = mesh.groups["bottom"]
    body = RigidBody(attachments={"eyes": mesh.X0[bottom] - [0.0, 0.0, 1.0]})
    return net, body, Cable(K=len(bottom), k=50.0, c=5.0, L0=1.0)


def today_plant(body, cable):
    plant = DiagramSystem()
    plant.add_subsystem(body, "body")
    plant.add_subsystem(cable, "cable")
    plant.connect("body", "p_eyes", "cable", "p_b")
    plant.connect("body", "v_eyes", "cable", "v_b")
    plant.connect("cable", "f_b", "body", "f_eyes")
    plant.expose_input("p_net", [("cable", "p_a")])
    plant.expose_input("v_net", [("cable", "v_a")])
    plant.connect_new_output_port("cable", "f_a", "f_net")
    return plant


def today_loop(wrap):
    net, body, cable = parts()
    plant = today_plant(body, cable)
    loop = SampledDiagramSystem()
    loop.add_subsystem(net, "net")
    if wrap:
        plant = SampledSystem(plant, H, substeps=SUBSTEPS, kind="plant")
    loop.add_subsystem(plant, "plant")
    loop.connect("net", "p_bottom", "plant", "p_net")
    loop.connect("net", "v_bottom", "plant", "v_net")
    loop.connect("plant", "f_net", "net", "f_bottom")
    return loop, net.source.n_nodes


def proto_loop():
    net, body, cable = parts()
    plant = ProtoDiagram()
    plant.add_subsystem(Foreign(body), "body")
    plant.add_subsystem(Foreign(cable), "cable")
    plant.connect("body", "p_eyes", "cable", "p_b")
    plant.connect("body", "v_eyes", "cable", "v_b")
    plant.connect("cable", "f_b", "body", "f_eyes")
    plant.add_input_port("p_net", cable.inputs["p_a"].dim)
    plant.add_input_port("v_net", cable.inputs["v_a"].dim)
    plant.connect("input", "p_net", "cable", "p_a")
    plant.connect("input", "v_net", "cable", "v_a")
    plant.connect_new_output_port("cable", "f_a", "f_net")
    loop = ProtoDiagram()
    loop.add_subsystem(ProtoSampled(Foreign(net.source), H), "net")
    loop.add_subsystem(plant, "plant")
    loop.connect("net", "p_bottom", "plant", "p_net")
    loop.connect("net", "v_bottom", "plant", "v_net")
    loop.connect("plant", "f_net", "net", "f_bottom")
    return loop, net.source.n_nodes


def main():
    rows = {}

    # Today, as jaxnet writes it: the plant wrapped by hand, kind="plant"
    loop, N = today_loop(wrap=True)
    start = time.perf_counter()
    traj = loop.compute_trajectory(tf=TF, backend="jax", verbose=False)
    rows["today, kind='plant' wrapper"] = (traj.x[:, -1], time.perf_counter() - start)

    # Today, the plant added bare, its step given at the run (rule 2 of the loop's grammar)
    try:
        loop, _ = today_loop(wrap=False)
        start = time.perf_counter()
        traj = loop.compute_trajectory(tf=TF, dt=H / SUBSTEPS, backend="jax", verbose=False)
        rows["today, bare plant, dt=1e-3"] = (traj.x[:, -1], time.perf_counter() - start)
    except Exception as error:  # noqa: BLE001
        print(f"today, bare plant: refused: {type(error).__name__}: {error}")

    # Core A's prototype: no kind, no wrapper; the plant integrated inside the tick
    loop, _ = proto_loop()
    compiled = compile_system(loop, backend="numpy")
    start = time.perf_counter()
    xs = compiled.rollout(compiled.x0, N_TICKS, n_substeps=SUBSTEPS)
    rows["core A prototype (NumPy)"] = (xs[-1], time.perf_counter() - start)
    print(f"prototype kind: {compiled.kind}, period {compiled.sample_period}")

    reference = rows["today, kind='plant' wrapper"][0]
    for name, (x, seconds) in rows.items():
        X = np.asarray(x)[: 3 * N].reshape(N, 3)
        X_ref = np.asarray(reference)[: 3 * N].reshape(N, 3)
        print(
            f"{name:34s} n={np.size(x):4d}  max |X - X_today| = "
            f"{np.abs(X - X_ref).max():.3e}  full-state max diff = "
            f"{np.abs(np.asarray(x) - np.asarray(reference)).max():.3e}  ({seconds:.1f} s)"
        )


if __name__ == "__main__":
    main()
