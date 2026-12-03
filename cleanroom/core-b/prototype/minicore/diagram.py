"""The wiring: a diagram of subsystems, ``connect``, and the operators ``>>``, ``@``, ``+``."""

import re

import numpy as np

from .system import Port, System

###############################################################################
# Public API
###############################################################################


class DiagramSystem(System):
    """A system of systems: subsystems by id, and the connections between their ports.

    Its state stacks the subsystems' states in subsystem order; its parameters
    are the subsystems' own dicts by id. Both are read live.
    """

    def __init__(self):
        self.name = "DiagramSystem"
        self.id = None
        self.inputs = {}
        self.outputs = {}
        self.traj = None

        # The structure: who is in, and which output feeds which input
        self.subsystems = {}
        self.connections = {}  # (dst_id, dst_port) -> (src_id, src_port, index)
        self.output_sources = {}  # out_id -> (src_id, src_port, index)

        # A diagram an operator built is merged, not nested, by the next operator
        self.built_by_operator = False

    @property
    def state(self):
        ports = [sys.state for sys in self.subsystems.values()]
        state = Port(sum(p.dim for p in ports))
        if ports:
            state.lower = np.concatenate([p.lower for p in ports])
            state.upper = np.concatenate([p.upper for p in ports])
        return state

    @property
    def x0(self):
        values = [sys.x0 for sys in self.subsystems.values()]
        return np.concatenate(values) if values else np.zeros(0)

    @x0.setter
    def x0(self, value):
        value = np.array(value, dtype=float).reshape(self.n)
        i = 0
        for sys in self.subsystems.values():
            sys.x0 = value[i : i + sys.n]
            i += sys.n

    @property
    def params(self):
        return {sys_id: sys.params for sys_id, sys in self.subsystems.items()}

    def add_subsystem(self, sys, id):
        if id in self.subsystems or id == "input":
            raise ValueError(f"the diagram already has a subsystem {id!r}")
        self.subsystems[id] = sys
        return id

    def connect(self, src_id, src_port, dst_id, dst_port):
        """Wire ``src_id.src_port`` (a slice allowed: ``"y[0:3]"``) to ``dst_id.dst_port``."""
        name, index = self.split(src_id, src_port)
        dim = self.source_dim(src_id, name, index)
        target = self.subsystems[dst_id].inputs[dst_port]

        if (dst_id, dst_port) in self.connections:
            raise ValueError(f"{dst_id}.{dst_port} is already connected")
        if dim != target.dim:
            raise ValueError(
                f"{src_id}.{src_port} has dimension {dim}, {dst_id}.{dst_port} {target.dim}"
            )
        self.connections[(dst_id, dst_port)] = (src_id, name, index)

    def connect_new_output_port(self, src_id, src_port, out_id):
        name, index = self.split(src_id, src_port)
        self.outputs[out_id] = Port(self.source_dim(src_id, name, index), dependencies=None)
        self.output_sources[out_id] = (src_id, name, index)

    def split(self, src_id, src_port):
        """A port's name and slice: the port itself when it is named so, else ``"y[0:3]"`` parsed."""
        ports = self.inputs if src_id == "input" else self.subsystems[src_id].outputs
        if src_port in ports:
            return src_port, None
        return parse_port(src_port)

    def source_dim(self, src_id, name, index):
        """The dimension of a source once sliced; refuse an unknown id or port."""
        if src_id == "input":
            dim = self.inputs[name].dim
        else:
            sys = self.subsystems[src_id]
            if name in sys.outputs:
                dim = sys.outputs[name].dim
            elif name == "x" and sys.n > 0:
                dim = sys.n
            else:
                raise KeyError(f"{src_id!r} has no output {name!r}")
        return dim if index is None else len(index)


def feedback_loop(controller, plant):
    """``controller @ plant``: the controller's ``u`` drives the plant, the plant's ``y`` (or state ``x``) feeds back."""
    # Lazy import: the step algebra imports the diagram
    from .step import SampledDiagramSystem, is_clocked

    if is_clocked(controller) and not is_clocked(plant):
        return SampledDiagramSystem(controller, plant)

    diagram = new_operator_diagram(f"{controller.name} @ {plant.name}")
    k_in, k_out = place(diagram, controller, "controller")
    p_in, p_out = place(diagram, plant, "plant")

    plant_y = p_out["y"]

    # An error-driven law reads e = r − y through a comparison block
    if "e" in k_in and "y" not in k_in:
        e_in, e_out = place(diagram, Error(k_in["e"][0].dim), "error")
        wire(diagram, e_out["e"], k_in.pop("e"))
        k_in["r"] = e_in.pop("+")
        k_in["y"] = e_in.pop("-")
        # A single-channel law on a plant that measures more reads the first channel
        src_id, src_port, index = p_out["y"]
        dim = k_in["y"][0].dim
        if diagram.source_dim(src_id, src_port, index) > dim:
            p_out["y"] = (src_id, src_port, compose(index, tuple(range(dim))))

    # u = controller output → plant; y (or the state) → controller
    wire(diagram, k_out["u"], p_in.pop("u"))
    if "y" in k_in:
        wire(diagram, p_out["y"], k_in.pop("y"))
    if "x" in k_in:
        wire(diagram, p_out["x"], k_in.pop("x"))

    expose(diagram, {**p_in, **k_in}, {"y": plant_y})
    return diagram


def series(first, second):
    """``first >> second``: the first output of ``first`` feeds the first free input of ``second``."""
    diagram = new_operator_diagram(f"{first.name} >> {second.name}")
    a_in, a_out = place(diagram, first, role_of(first))
    b_in, b_out = place(diagram, second, role_of(second))

    a_name = next(name for name in a_out if name != "x" or "x" in outputs_of(first))
    b_name = next(iter(b_in))
    wire(diagram, a_out[a_name], b_in.pop(b_name))

    b_out = {name: src for name, src in b_out.items() if name != "x" or "x" in outputs_of(second)}
    expose(diagram, {**a_in, **b_in}, b_out)
    return diagram


def side_by_side(first, second):
    """``first + second``: both in one diagram, no wire."""
    diagram = new_operator_diagram(f"{first.name} + {second.name}")
    a_in, a_out = place(diagram, first, role_of(first))
    b_in, b_out = place(diagram, second, role_of(second))
    expose(diagram, {**a_in, **b_in}, {})
    return diagram


def closed_loop(controller, plant, observer=None, disturbance=None, noise=None, reference=None):
    """The textbook loop: a controller on a plant, an observer, a disturbance on ``d``, noise on ``n``."""
    diagram = new_operator_diagram(f"closed loop of {plant.name}")
    k_in, k_out = place(diagram, controller, "controller")
    p_in, p_out = place(diagram, plant, "plant")

    # u → plant, and the estimate or the measurement back to the law
    wire(diagram, k_out["u"], p_in.pop("u"))
    if observer is not None:
        o_in, o_out = place(diagram, observer, "observer")
        wire(diagram, p_out["y"], o_in.pop("y"))
        wire(diagram, k_out["u"], o_in.pop("u"))
        wire(diagram, o_out["x"], k_in.pop("x"))
        k_in.update(o_in)
    elif "x" in k_in:
        wire(diagram, p_out["x"], k_in.pop("x"))
    else:
        wire(diagram, p_out["y"], k_in.pop("y"))

    # The exogenous signals: a process disturbance, a measurement noise, a reference
    for source, role, port in ((disturbance, "disturbance", "d"), (noise, "noise", "n")):
        if source is not None:
            _, s_out = place(diagram, source, role)
            wire(diagram, s_out["y"], p_in.pop(port))
    if reference is not None:
        _, r_out = place(diagram, reference, "reference")
        wire(diagram, r_out["y"], k_in.pop("r"))

    expose(diagram, {**p_in, **k_in}, {"y": p_out["y"]})
    return diagram


class Error(System):
    """The comparison ``e = r − y`` of a feedback loop: ``+`` and ``−`` in, ``e`` out."""

    def __init__(self, dim=1):
        super().__init__()
        self.add_input_port("+", dim=dim)
        self.add_input_port("-", dim=dim)
        self.add_output_port("e", dim=dim, function=self.compute)

    def compute(self, x, u, t=0.0, params=None):
        r, y = self.ports(u, "+", "-")

        e = r - y

        return e


###############################################################################
# Internal machinery
###############################################################################


def new_operator_diagram(name):
    diagram = DiagramSystem()
    diagram.name = name
    diagram.built_by_operator = True
    return diagram


def place(diagram, sys, role):
    """Put ``sys`` in ``diagram``; return its free inputs and its outputs as endpoints.

    Inputs: ``{name: (port, [(dst_id, dst_port, index), ...])}``; outputs:
    ``{name: (src_id, src_port, index)}``. A diagram an operator built is
    merged: its subsystems join, its own inputs and outputs become endpoints.
    """
    if isinstance(sys, DiagramSystem) and sys.built_by_operator:
        rename = {}
        for sub_id, sub in sys.subsystems.items():
            rename[sub_id] = diagram.add_subsystem(sub, unique_id(diagram, sub_id))

        inputs = {name: (port, []) for name, port in sys.inputs.items()}
        for (dst_id, dst_port), (src_id, src_port, index) in sys.connections.items():
            if src_id == "input":
                inputs[src_port][1].append((rename[dst_id], dst_port, index))
            else:
                diagram.connections[(rename[dst_id], dst_port)] = (rename[src_id], src_port, index)
        outputs = {
            name: (rename[src_id], src_port, index)
            for name, (src_id, src_port, index) in sys.output_sources.items()
        }
        return inputs, outputs

    sys_id = diagram.add_subsystem(sys, unique_id(diagram, role))
    inputs = {name: (port, [(sys_id, name, None)]) for name, port in sys.inputs.items()}
    outputs = {name: (sys_id, name, None) for name in sys.outputs}
    if sys.n > 0 and "x" not in outputs:
        outputs["x"] = (sys_id, "x", None)
    return inputs, outputs


def wire(diagram, source, targets):
    """Connect one source endpoint to every target of an input endpoint."""
    src_id, src_port, src_index = source
    for dst_id, dst_port, index in targets[1]:
        diagram.connections[(dst_id, dst_port)] = (src_id, src_port, compose(src_index, index))


def expose(diagram, inputs, outputs):
    """The free inputs become the diagram's inputs, by name; the outputs its outputs."""
    for name, (port, targets) in inputs.items():
        diagram.inputs[name] = Port(port.dim, port.nominal_value, port.lower, port.upper, port.labels, port.units)
        for dst_id, dst_port, index in targets:
            diagram.connections[(dst_id, dst_port)] = ("input", name, index)
    for name, (src_id, src_port, index) in outputs.items():
        diagram.outputs[name] = Port(diagram.source_dim(src_id, src_port, index), dependencies=None)
        diagram.output_sources[name] = (src_id, src_port, index)


def compose(first, second):
    """The index of a slice of a slice: ``first`` taken, then ``second`` of it."""
    if first is None:
        return second
    if second is None:
        return first
    return tuple(first[i] for i in second)


def parse_port(name):
    """``"y[0:3]"`` → ``("y", (0, 1, 2))``; ``"u[1]"`` → ``("u", (1,))``; ``"y"`` → ``("y", None)``."""
    match = re.fullmatch(r"(.+)\[(\d*)(:?)(\d*)\]", name)
    if match is None:
        return name, None
    base, start, colon, stop = match.groups()
    if not colon:
        return base, (int(start),)
    return base, tuple(range(int(start or 0), int(stop)))


def role_of(sys):
    """The id a system takes in a series or side-by-side diagram: its ``id``, else its class name."""
    # A hosted system of today's library takes its own class's name
    return type(getattr(sys, "today", sys)).__name__ if sys.id is None else sys.id


def unique_id(diagram, base):
    sys_id = base
    i = 2
    while sys_id in diagram.subsystems:
        sys_id = f"{base}_{i}"
        i += 1
    return sys_id


def outputs_of(sys):
    return sys.outputs
