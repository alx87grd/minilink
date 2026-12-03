"""Is the interpreted reference (``DiagramSystem.f``, ``.h``) on the run path of a compiled diagram?

A diagram that holds a diagram (built by ``add_subsystem``, as jaxnet's game holds its rig and
its sampled loop holds its plant) is compiled with the default ``flatten=False``; count the calls
the run makes to the inner diagram's interpreted ``f`` and to its subsystems' gathering.
"""

import numpy as np

from minilink import Pendulum
from minilink.core.diagram import DiagramSystem
from minilink.core.wiring import WiredDiagramMixin

calls = {"DiagramSystem.f": 0, "get_local_input": 0}
f_reference = DiagramSystem.f
gather = WiredDiagramMixin.get_local_input


def counted_f(self, *args, **kwargs):
    calls["DiagramSystem.f"] += 1
    return f_reference(self, *args, **kwargs)


def counted_gather(self, *args, **kwargs):
    calls["get_local_input"] += 1
    return gather(self, *args, **kwargs)


DiagramSystem.f = counted_f
WiredDiagramMixin.get_local_input = counted_gather

inner = DiagramSystem()
inner.add_subsystem(Pendulum(), "pendulum")
inner.expose_input("u", [("pendulum", "u")])
inner.connect_new_output_port("pendulum", "y", "y")

outer = DiagramSystem()
outer.add_subsystem(inner, "rig")
outer.expose_input("u", [("rig", "u")])
outer.connect_new_output_port("rig", "y", "y")
inner.subsystems["pendulum"].x0 = np.array([0.5, 0.0])

for flatten in (False, True):
    for key in calls:
        calls[key] = 0
    ev = outer.compile(backend="numpy", flatten=flatten)
    x = np.array([0.5, 0.0])
    for _ in range(100):
        ev.f(x, np.zeros(1), 0.0)
    print(f"compile(flatten={flatten}): 100 calls of ev.f -> {calls}")

for key in calls:
    calls[key] = 0
traj = outer.compute_trajectory(tf=1.0, dt=0.01, solver="rk4", verbose=False)
print(f"outer.compute_trajectory(tf=1, dt=0.01, rk4): {calls}")

# The cost of the interpreted path on the run: 2 000 calls of ev.f, median of 5, warm
import time  # noqa: E402

DiagramSystem.f = f_reference
WiredDiagramMixin.get_local_input = gather
for flatten in (False, True):
    ev = outer.compile(backend="numpy", flatten=flatten)
    times = []
    for _ in range(5):
        start = time.perf_counter()
        for _ in range(2000):
            ev.f(x, np.zeros(1), 0.0)
        times.append(time.perf_counter() - start)
    print(f"compile(flatten={flatten}): 2 000 ev.f calls, median of 5: {1e3 * sorted(times)[2]:.1f} ms")
