"""The seam the host clock runner rides, used the way hardware in the loop would.

The host clock runner (simulation/discrete/clock_runner.py) ticks a sampled loop's pure
blocks on the host through two evaluator calls, ``port_signals`` and
``next_from_signals(advance=)``: the plant is advanced by whatever ``advance`` does. Here
``advance`` is a stand-in device (the integrator's exact solution with its input held,
as a real plant would answer between two ticks), and the loop is the multi-rate computer
of tests/unittest/test_sampled_loop.py. The ticks are compared with the compiled run.
"""

import numpy as np

from minilink import Integrator, P
from minilink.analysis import discretize
from minilink.core.discrete.sampled_diagram import SampledDiagramSystem
from tests.unittest.test_sampled_loop import LowPass


def loop_on_an_integrator():
    loop = SampledDiagramSystem()
    loop.add_subsystem(LowPass() % 0.01, "filter")
    loop.add_subsystem(P(10.0, ports="reference") % 0.1, "controller")
    loop.add_subsystem(discretize(Integrator(), 0.01, substeps=5), "plant")
    loop.add_input_port("r")
    loop.connect("input", "r", "controller", "r")
    loop.connect("plant", "y", "filter", "u")
    loop.connect("filter", "y", "controller", "y")
    loop.connect("controller", "u", "plant", "u")
    loop.connect_new_output_port("plant", "y", "y")
    return loop


loop = loop_on_an_integrator()
ev = loop.compile(backend="numpy")
h = loop.sample_period
n_ticks = 100
r = np.ones((n_ticks, 1))


def device(block, x_i, u_i, t, p):
    """The plant's answer after one period: ẋ = u held, x(t + h) = x + u h."""
    return np.asarray(x_i) + np.asarray(u_i) * h


x = np.asarray(loop.x0, dtype=float)
params = ev._frozen_params
host = [x]
for k in range(n_ticks):
    signals = ev.port_signals(x, r[k], k, params, t0=0.0)
    x = ev.next_from_signals(x, r[k], k, params, signals, t0=0.0, advance=device)
    host.append(x)
host = np.array(host)

scan = loop.compute_rollout(n_ticks, u=r.T)
gap = np.max(np.abs(host - scan.x.T))
print(f"{n_ticks} ticks on the host with a device as the plant: largest gap to the compiled run {gap:.1e}")
