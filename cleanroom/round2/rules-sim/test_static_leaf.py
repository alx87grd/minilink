"""A system without state run on a grid: today's StaticSimulator against the prototype's n = 0 branch.

The prototype's branch records only the signals named in ``record=`` through the
compiled class's record layout, which today's static evaluator does not have; today
records every boundary output. The fold that keeps today's result is the few lines of
``outputs_on_grid`` below, run on today's static evaluator.
"""

import numpy as np

from cleanroom.simulation.prototype.simulator import Simulator as Prototype
from minilink.blocks import Step
from minilink.simulation.static_simulator import StaticSimulator

block = Step()
today = StaticSimulator(block, tf=2.0, n_samples=201).solve()
print("today:", "x", today.x.shape, "signals", {k: np.shape(v) for k, v in today.signals.items()})

try:
    Prototype(block, tf=2.0, n_samples=201).solve(record=("y",))
except AttributeError as error:
    print("prototype n = 0 branch with record=('y',):", type(error).__name__, error)
bare = Prototype(block, tf=2.0, n_samples=201).solve()
print("prototype n = 0 branch, default record:", "x", bare.x.shape, "signals", dict(bare.signals or {}))


def outputs_on_grid(ev, t, u_samples, p):
    """The n = 0 branch's record: every boundary output at every sample."""
    x = np.zeros(0)
    rows = [ev.outputs(x, u_samples[:, k], t[k], p) for k in range(t.size)]
    return {name: np.stack([np.asarray(r[name]) for r in rows], axis=-1) for name in rows[0]}


sim = Prototype(block, tf=2.0, n_samples=201)
ev = sim.evaluator
signals = outputs_on_grid(ev, sim.t, np.repeat(np.asarray(ev.nominal_input).reshape(-1, 1), sim.t.size, 1), ev.call_params())
same = all(
    np.array_equal(np.asarray(today.signals[k]).reshape(-1), np.asarray(signals[k]).reshape(-1))
    for k in today.signals
)
print("the fold's record equals today's:", same, sorted(signals))
