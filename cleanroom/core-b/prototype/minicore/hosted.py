"""Today's catalog plants and control laws as leaves of the prototype's diagrams, through their equations."""

import numpy as np

from .system import Port, StepSystem, System


class Hosted(System):
    """A system of today's library seen through its page: its ports, state, parameters, ``f``."""

    def __init__(self, today):
        self.today = today
        self.name = today.name
        self.id = today.id
        self.traj = None
        self.inputs = {
            name: Port(p.dim, p.nominal_value, p.lower, p.upper, p.labels, p.units)
            for name, p in today.inputs.items()
        }
        self.outputs = {
            name: Port(p.dim, function=p.compute, dependencies=p.dependencies)
            for name, p in today.outputs.items()
        }
        if hasattr(today, "f"):
            self.f = today.f

    @property
    def state(self):
        s = self.today.state
        port = Port(self.today.n, self.today.x0, s.lower, s.upper)
        return port

    @property
    def x0(self):
        return self.today.x0

    @x0.setter
    def x0(self, value):
        self.today.x0 = value

    @property
    def params(self):
        return self.today.params


class HostedClock(StepSystem):
    """A clocked block of today's library (an MPC on its clock), stepped through today's compiled form."""

    def __init__(self, today):
        self.today = today
        self.name = today.name
        self.id = None
        self.traj = None
        self.sample_period = today.sample_period
        self.ev = today.compile(backend="numpy")
        self.inputs = {
            name: Port(p.dim, p.nominal_value, p.lower, p.upper) for name, p in today.inputs.items()
        }
        self.outputs = {
            name: Port(p.dim, function=self.output_of(name), dependencies="all")
            for name, p in today.outputs.items()
        }

    def output_of(self, name):
        def compute(x, u, t=0.0, params=None):
            return self.ev.outputs(x, u, self.tick(t), params)[name]

        return compute

    def tick(self, t):
        return int(round(t / self.sample_period))

    @property
    def state(self):
        return Port(self.today.n, self.today.x0)

    @property
    def x0(self):
        return np.array(self.today.x0, dtype=float)

    @property
    def params(self):
        return self.ev.params

    def step(self, x, u, t=0.0, params=None):
        return self.ev.step(x, u, self.tick(t), params)
