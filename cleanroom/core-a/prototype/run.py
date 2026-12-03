"""A run and its record: the continuous run through the simulator, the clocked run tick by tick."""

from dataclasses import dataclass, field

import numpy as np

###############################################################################
# Public API
###############################################################################


@dataclass(frozen=True)
class Trajectory:
    """The sampled run: ``t`` (N,), ``x`` (n, N), ``u`` (m, N) and named signals ``"path:port"``."""

    t: np.ndarray
    x: np.ndarray
    u: np.ndarray
    signals: dict = field(default_factory=dict)

    def of(self, path):
        """The run of one subsystem, from its recorded state and inputs."""
        return Trajectory(self.t, self.signals[f"{path}:x"], self.signals[f"{path}:u"])

    def signal(self, name):
        return self.signals[name]


def simulate(sys, tf, dt=None, n_samples=None, solver=None, record=()):
    """Run ``sys`` from its ``x0`` to ``tf``: a clocked system tick by tick, a continuous one by the simulator."""
    compiled = sys.compile()
    if compiled.kind == "sampled":
        return clocked_run(compiled, tf, dt)
    return continuous_run(sys, compiled, tf, dt, n_samples, solver)


###############################################################################
# Internal machinery
###############################################################################


def clocked_run(compiled, tf, dt):
    """The sampled loop over ``[0, tf]``: each period's fine samples, every leaf's state and inputs recorded."""
    period = compiled.sample_period
    n_ticks = int(round(tf / period))
    n_substeps = int(round(period / dt))
    u = compiled.u_nominal
    P = compiled.snapshot

    x = compiled.x0
    t, xs, records = [], [], []
    for k in range(n_ticks):
        x_next, (path, held) = compiled.tick(x, u, k, P, n_substeps)
        for j, z in enumerate(path[:-1]):
            t_j = period * (k * n_substeps + j) / n_substeps
            t.append(t_j)
            xs.append(np.asarray(z))
            records.append(leaf_records(compiled, xs[-1], u, t_j, P, held))
        x = x_next
    t.append(period * (n_ticks * n_substeps) / n_substeps)
    xs.append(np.asarray(x))
    records.append(leaf_records(compiled, xs[-1], u, t[-1], P, held))

    signals = {name: np.stack([r[name] for r in records], axis=1) for name in records[0]}
    return Trajectory(np.asarray(t), np.stack(xs, axis=1), np.zeros((compiled.m, len(t))), signals)


def leaf_records(compiled, x, u, t, P, held):
    """Each leaf's state and stacked inputs at one sample, the clocked outputs held."""
    values = compiled.evaluate(x, u, t, P, held)
    record = {}
    for leaf in compiled.leaves:
        record[f"{leaf.path}:x"] = np.asarray(x[leaf.x])
        record[f"{leaf.path}:u"] = np.asarray(compiled.leaf_input(leaf, values, x, u, np))
        for port in leaf.sys.outputs:
            record[f"{leaf.path}:{port}"] = np.asarray(values[(leaf.path, port)])
    return record


def continuous_run(sys, compiled, tf, dt, n_samples, solver):
    """The continuous run: today's simulator integrates the compiled ``F`` (the simulation area's tool)."""
    # Lazy import: the bridge to today's simulator is the harness, not the design
    from minilink.simulation import Simulator
    from prototype.adopt import as_minilink

    simulator = Simulator(as_minilink(compiled), tf=tf, dt=dt, n_samples=n_samples, solver=solver)
    run = simulator.solve()

    u = compiled.u_nominal
    P = compiled.snapshot
    records = [leaf_records(compiled, x, u, t, P, None) for x, t in zip(run.x.T, run.t)]
    signals = {name: np.stack([r[name] for r in records], axis=1) for name in records[0]}
    return Trajectory(run.t, run.x, run.u, signals)
