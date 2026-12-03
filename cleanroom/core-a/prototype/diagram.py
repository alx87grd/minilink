"""Diagrams: subsystems and connections; the operators that build them; a block on a clock."""

import re

import numpy as np

from prototype.system import System

###############################################################################
# Public API
###############################################################################


class DiagramSystem(System):
    """Subsystems and connections; its numbers are its subsystems' own."""

    kind = "diagram"

    def __init__(self):
        super().__init__()
        self.subsystems = {}
        self.connections = {}
        self.output_sources = {}
        self.algebra = False

    @property
    def params(self):
        return {id: sub.params for id, sub in self.subsystems.items()}

    @params.setter
    def params(self, value):
        if value:
            raise ValueError("a diagram's params are its subsystems' own; edit them by id")

    @property
    def n(self):
        return sum(sub.n for sub in self.subsystems.values())

    @property
    def x0(self):
        return np.concatenate([np.asarray(sub.x0, float) for sub in self.subsystems.values()] or [np.zeros(0)])

    @x0.setter
    def x0(self, value):
        if np.size(value):
            raise ValueError("a diagram's x0 is its subsystems' own; set it on each")

    @property
    def solver_info(self):
        infos = [sub.solver_info for sub in self.subsystems.values()]
        taus = [info["smallest_time_constant"] for info in infos if "smallest_time_constant" in info]
        periods = [info["sample_period"] for info in infos if info.get("sample_period")]
        info = {"smallest_time_constant": min(taus)} if taus else {}
        if periods:
            info["sample_period"] = min(periods)
        return info

    @solver_info.setter
    def solver_info(self, value):
        pass

    def add_subsystem(self, sys, id):
        if id in self.subsystems or id == "input":
            raise ValueError(f"the id {id!r} is taken in {self.name}")
        self.subsystems[id] = sys
        return sys

    def connect(self, source_id, source_port, target_id, target_port):
        """Wire ``source_id:source_port`` (a slice allowed, ``y[0:3]``) into ``target_id:target_port``."""
        self.attach(self.source_of(source_id, source_port), target_id, target_port)

    def attach(self, source, target_id, target_port):
        """Wire a resolved source ``(id, port, slice)`` into ``target_id:target_port``."""
        source_id, source_port, _ = source
        target = self.subsystems[target_id].inputs[target_port]
        if (target_id, target_port) in self.connections:
            raise ValueError(f"{target_id}:{target_port} is already wired")
        if source_dim(source, self) != target.dim:
            raise ValueError(f"{source_id}:{source_port} has dim {source_dim(source, self)}, "
                             f"{target_id}:{target_port} takes {target.dim}")
        self.connections[(target_id, target_port)] = source

    def connect_new_output_port(self, source_id, source_port, id):
        source = self.source_of(source_id, source_port)
        self.output_sources[id] = source
        self.add_output_port(id, source_dim(source, self), dependencies="all")

    def of(self, path):
        sys = self
        for id in path.split("/"):
            sys = sys.subsystems[id] if not isinstance(sys, SampledSystem) else sys.sys.subsystems[id]
        return sys

    def subsystem_id(self, sys):
        return next(id for id, sub in self.subsystems.items() if sub is sys)

    def f(self, x, u, t=0.0, params=None):
        return self.compile().f(x, u, t, params)

    def h(self, x, u, t=0.0, params=None):
        return self.compile().h(x, u, t, params)

    def __str__(self):
        lines = [f"{self.name}: n={self.n}, inputs {list(self.inputs)}, outputs {list(self.outputs)}"]
        lines += [f"  {id}: {sub.name}" for id, sub in self.subsystems.items()]
        lines += [f"  {s[0]}:{s[1]} -> {t[0]}:{t[1]}" for t, s in self.connections.items()]
        return "\n".join(lines)

    ###########################################################################
    # Internal machinery
    ###########################################################################

    def source_of(self, source_id, source_port):
        """``(id, port, slice)``: the port's own name first, else ``port[i]`` or ``port[a:b]``."""
        ports = self.inputs if source_id == "input" else ports_of(self.subsystems[source_id])
        if source_port in ports or source_port == "x":
            return (source_id, source_port, None)
        match = re.fullmatch(r"(\w+)\[(\d*)(:?)(\d*)\]", source_port)
        if match is None or match.group(1) not in ports:
            raise KeyError(f"{source_id} has no output {source_port!r}; its outputs: {list(ports)}")
        id, a, colon, b = match.groups()
        start = int(a or 0)
        stop = int(b) if b else (start + 1 if not colon else ports[id].dim)
        return (source_id, id, slice(start, stop))


class SampledSystem(System):
    """A block on a clock of period ``sample_period``: a continuous one stepped by Euler, a step one ticked."""

    kind = "sampled"

    def __init__(self, sys, sample_period, solver="euler"):
        super().__init__()
        self.sys = sys
        self.sample_period = float(sample_period)
        self.solver = solver
        self.name = f"{sys.name} % {sample_period}"
        self.inputs = sys.inputs
        self.outputs = sys.outputs

    @property
    def params(self):
        return self.sys.params

    @params.setter
    def params(self, value):
        pass

    @property
    def n(self):
        return self.sys.n

    @property
    def x0(self):
        return self.sys.x0

    @x0.setter
    def x0(self, value):
        pass

    @property
    def solver_info(self):
        return {"sample_period": self.sample_period}

    @solver_info.setter
    def solver_info(self, value):
        pass


def series(a, b):
    """``a >> b``: ``a``'s first output into ``b``'s first input."""
    diagram, (id_a, id_b) = algebra_of(a, b, ("source", "plant"))
    diagram.name = f"{a.name} >> {b.name}"
    wire(diagram, id_a, next(iter(a.outputs)), id_b, next(iter(b.inputs)))
    expose_free_inputs(diagram)
    for port in b.outputs:
        expose_output(diagram, id_b, port, port)
    return diagram


def closing(controller, plant):
    """``controller @ plant``: ``plant.u ← controller.u``; ``controller.{y, x, e} ← plant``."""
    diagram, (c, p) = algebra_of(controller, plant, ("controller", "plant"))
    diagram.name = f"{controller.name} @ {plant.name}"
    command = "u" if "u" in controller.outputs else next(iter(controller.outputs))
    wire(diagram, c, command, p, "u")
    for port in controller.inputs:
        if port in ("y", "x"):
            wire(diagram, p, port, c, port)
    if "e" in controller.inputs:
        k = controller.inputs["e"].dim
        diagram.add_subsystem(Error(k), "error")
        wire(diagram, p, "y" if k == plant.outputs["y"].dim else f"y[0:{k}]", "error", "y")
        wire(diagram, "error", "e", c, "e")
    expose_free_inputs(diagram)
    expose_output(diagram, p, "y" if "y" in plant.outputs else next(iter(plant.outputs)), "y")
    return diagram


def side_by_side(a, b):
    """``a + b``: both, unconnected."""
    diagram, ids = algebra_of(a, b, (None, None))
    diagram.name = f"{a.name} + {b.name}"
    expose_free_inputs(diagram)
    for id, sys in zip(ids, (a, b)):
        for port in sys.outputs:
            expose_output(diagram, id, port, port if port not in diagram.outputs else f"{id}:{port}")
    return diagram


###############################################################################
# Internal machinery
###############################################################################


class Error(System):
    """``e = r − y``."""

    def __init__(self, dim=1):
        super().__init__()
        self.add_input_port("r", dim)
        self.add_input_port("y", dim)
        self.add_output_port("e", dim, function=self.error)

    def error(self, x, u, t=0.0, params=None):
        r, y = self.ports(u, "r", "y")

        e = r - y

        return e


def ports_of(sys):
    """A system's outputs."""
    return sys.outputs


def source_dim(source, diagram):
    id, port, part = source
    if id == "input":
        dim = diagram.inputs[port].dim
    elif port == "x" and "x" not in diagram.subsystems[id].outputs:
        dim = diagram.subsystems[id].n
    else:
        dim = diagram.subsystems[id].outputs[port].dim
    return dim if part is None else len(range(dim)[part])


def algebra_of(a, b, roles):
    """A new diagram holding ``a`` and ``b``; an operator-built operand is merged, not nested.

    Returns the diagram and, per operand, its id, or for a merged operand the
    operand itself (its ports are reached through its own wiring).
    """
    diagram = DiagramSystem()
    diagram.algebra = True
    refs = []
    for sys, role in zip((a, b), roles):
        if isinstance(sys, DiagramSystem) and sys.algebra:
            for id, sub in sys.subsystems.items():
                diagram.add_subsystem(sub, id)
            diagram.connections.update(sys.connections)
            diagram.inputs.update(sys.inputs)
            refs.append(sys)
        else:
            id = sys.id or role or type(sys).__name__.lower()
            while id in diagram.subsystems:
                id = id + "_"
            diagram.add_subsystem(sys, id)
            refs.append(id)
    return diagram, refs


def wire(diagram, source_ref, source_port, target_ref, target_port):
    """``connect`` through a merged operand: its output's source, the targets of its input."""
    if isinstance(source_ref, DiagramSystem):
        source = source_ref.output_sources[source_port]
    else:
        source = diagram.source_of(source_ref, source_port)
    if isinstance(target_ref, DiagramSystem):
        targets = [t for t, s in diagram.connections.items() if s == ("input", target_port, None)]
        del diagram.inputs[target_port]
    else:
        targets = [(target_ref, target_port)]
    for target in targets:
        diagram.connections.pop(target, None)
        diagram.attach(source, *target)


def expose_output(diagram, ref, port, id):
    source = ref.output_sources[port] if isinstance(ref, DiagramSystem) else (ref, port, None)
    diagram.output_sources[id] = source
    diagram.add_output_port(id, source_dim(source, diagram), dependencies="all")


def expose_free_inputs(diagram):
    """Every unwired input of a subsystem becomes the diagram's input of the same name."""
    for id, sub in diagram.subsystems.items():
        for port in sub.inputs.values():
            if (id, port.id) in diagram.connections:
                continue
            if port.id not in diagram.inputs:
                diagram.add_input_port(port.id, port.dim, port.nominal_value)
            diagram.connections[(id, port.id)] = ("input", port.id, None)
