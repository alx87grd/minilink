"""The harness, not the design: today's leaves seen as prototype leaves, a prototype system seen by today's tools."""

import numpy as np

import minilink.core.system as ml_system
from minilink.core.diagram import DiagramSystem as MLDiagramSystem
from minilink.core.discrete.sampled_diagram import (
    SampledDiagramSystem as MLSampledDiagramSystem,
)
from minilink.core.discrete.step_system import StepSystem as MLStepSystem
from minilink.dynamics.abstraction.mechanical import (
    MechanicalSystem as MLMechanicalSystem,
)
from prototype.abstraction import MechanicalSystem
from prototype.diagram import DiagramSystem
from prototype.system import Port, System

###############################################################################
# Public API
###############################################################################


def adopt(ml):
    """A catalog plant, a control law or a block of today's minilink, as a prototype leaf or diagram.

    Its ports, dependencies, state and ``params`` (the same dict) are read;
    its output functions and its ``f`` or ``step`` are called as they are,
    except a mechanical plant's ``f``, which the prototype's mechanical page
    computes from the plant's ``H, C, g, B, d`` hooks.
    """
    if isinstance(ml, (MLDiagramSystem, MLSampledDiagramSystem)):
        return adopt_diagram(ml)
    return Foreign(ml)


class Foreign(System):
    """A leaf of today's minilink, behind the prototype's leaf interface."""

    def __init__(self, ml):
        super().__init__()
        self.ml = ml
        self.name = ml.name
        self.kind = ("step" if isinstance(ml, MLStepSystem)
                     else "continuous" if isinstance(ml, ml_system.DynamicSystem) else "static")
        self.state = Port("x", ml.n)
        self.state.lower, self.state.upper = ml.state.lower, ml.state.upper
        for id, port in ml.inputs.items():
            self.inputs[id] = Port(id, port.dim, port.nominal_value, port.lower, port.upper)
        for id, port in ml.outputs.items():
            self.outputs[id] = Port(id, port.dim, function=port.compute, dependencies=port.dependencies)
        if isinstance(ml, MLMechanicalSystem):
            self.dof = ml.dof
            self.f = lambda x, u, t=0.0, params=None: MechanicalSystem.f(self, x, u, t, params)

    @property
    def params(self):
        return self.ml.params

    @params.setter
    def params(self, value):
        pass

    @property
    def x0(self):
        return self.ml.x0

    @x0.setter
    def x0(self, value):
        pass

    @property
    def solver_info(self):
        return self.ml.solver_info

    @solver_info.setter
    def solver_info(self, value):
        pass

    def f(self, x, u, t=0.0, params=None):
        return self.ml.f(x, u, t, params)

    def step(self, x, u, k=0, params=None):
        return self.ml.step(x, u, k, params)

    def __getattr__(self, name):
        # The mechanical hooks (H, C, g, B, d, generalized_force) are the plant's own
        if name in ("H", "C", "g", "B", "d", "generalized_force"):
            return getattr(self.__dict__["ml"], name)
        raise AttributeError(name)


def adopt_diagram(ml):
    """Today's diagram rebuilt with the prototype's ``connect``, its leaves adopted."""
    diagram = DiagramSystem()
    diagram.name = ml.name
    for id, port in ml.inputs.items():
        diagram.add_input_port(id, port.dim, port.nominal_value)
    for id, sub in ml.subsystems.items():
        diagram.add_subsystem(adopt(sub), id)
    for target, wires in ml.connections.items():
        for target_port, (source_id, source_port) in wires.items():
            if target == "output":
                diagram.connect_new_output_port(source_id, source_port, target_port)
            else:
                diagram.connect(source_id, source_port, target, target_port)
    return diagram


def as_minilink(compiled):
    """A compiled prototype system as a leaf of today's minilink, for today's tools (simulator, analysis)."""
    return Bridge(compiled)


class Bridge(ml_system.DynamicSystem):
    """Today's ``DynamicSystem`` whose ``f`` and ``h`` are a prototype's compiled ones."""

    def __init__(self, compiled):
        super().__init__(state_dim=compiled.n, input_dim=compiled.m, output_dim=len(compiled.h(compiled.x0)))
        self.compiled = compiled
        self.name = compiled.sys.name
        self.x0 = np.array(compiled.x0, float)
        self.inputs["u"].nominal_value = np.array(compiled.u_nominal, float)
        self.solver_info = dict(compiled.sys.solver_info)

    def f(self, x, u, t=0.0, params=None):
        return self.compiled.f(x, u, t)

    def h(self, x, u, t=0.0, params=None):
        return self.compiled.h(x, u, t)
