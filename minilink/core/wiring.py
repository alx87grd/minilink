"""Diagram wiring: blocks joined output to input, shared by flow and step diagrams."""

from __future__ import annotations

from collections.abc import Mapping
from typing import TYPE_CHECKING

import numpy as np

from minilink.core.backends import array_module
from minilink.core.distributions import child_seed
from minilink.core.params import ParamTree, assigned_tree
from minilink.core.roles import check_reserved_id
from minilink.core.signals import OutputPort, VectorSignal
from minilink.core.topology import (
    check_algebraic_loops,
    feedthrough_inputs,
)

if TYPE_CHECKING:
    from minilink.core.diagram import DiagramSystem


###############################################################################
# Public API
###############################################################################


class WiredDiagramMixin:
    """
    Evolution-agnostic diagram wiring, gather, and visualization helpers.

    Shared by :class:`~minilink.core.diagram.DiagramSystem` and
    :class:`~minilink.core.discrete.step_diagram.StepDiagramSystem`. Flow diagrams pass
    simulation time ``t`` (float) as the third gather slot; step diagrams pass
    step index ``k`` (int) in the same parameter position.
    """

    def init_wiring(self) -> None:
        """The wiring memory and the stacked state of a new diagram, set up by its ``__init__``.

        The diagram sets its subsystem registry and wiring table first, before
        ``System.__init__``, whose params setter reads them.
        """
        # The stacked state of the (still empty) subsystems
        self.n, self.state_index, self.state = state_layout(self.subsystems)

    @property
    def x0(self):
        """
        The diagram's initial state: a view stacked from its blocks' ``x0``.

        Read-only as an array; assigning a whole vector writes each block's
        slice through to the block, which owns its start.
        """
        x0 = stacked_x0(self.subsystems)
        x0.flags.writeable = False

        return x0

    @x0.setter
    def x0(self, value):
        write_through_x0(self, value, self.n)

    def h(self, x, u, t=0, params=None):
        """
        Output ``y = h(x, u, t; p)``: the diagram's ``y`` port, evaluated through its wiring.

        The same value the compiled evaluator and ``outputs["y"]`` give, so a
        tool that reads ``h`` sees a diagram exactly as it sees a leaf; a
        diagram without a ``y`` port has the empty output.

        Parameters
        ----------
        x : array of shape (n,)
        u : array of shape (m,)
        t : float, or the tick ``k`` on a step diagram
        params : dict, optional

        Returns
        -------
        y : array of shape (p,)
        """
        xp = array_module(x, u)

        if "y" not in self.outputs:
            return xp.zeros(0)

        y = self.outputs["y"].compute(x, u, t, params)

        return y

    @property
    def solver_info(self):
        """The diagram's solver hints, derived from its blocks at each read (set a hint on the block it describes)."""
        info = self.own_solver_info
        bubble_solver_info(info, self.subsystems)

        return info

    @solver_info.setter
    def solver_info(self, value):
        self.own_solver_info = dict(value)

    @property
    def params(self):
        """Nested live view ``{sys_id: subsystem.params}``.

        Subsystems remain the single source of truth: the dict is assembled
        fresh on each access from live references, so mutating
        ``diagram.params["plant"]["m"]`` mutates that subsystem's params —
        the same semantics as mutating ``sys.params`` on a leaf system.
        """
        return ParamTree(
            {sys_id: subsystem.params for sys_id, subsystem in self.subsystems.items()}
        )

    @params.setter
    def params(self, value):
        check_diagram_params(value, self.subsystems)
        if value is None:
            return

        # The whole tree checked before the first write: a refused tree changes nothing,
        # and a part two blocks hold is given as one dict
        value = assigned_tree(value, self.params)
        for sys_id, subsystem_params in value.items():
            self.subsystems[sys_id].params = subsystem_params

    @property
    def is_random(self):
        """Whether any subsystem draws random numbers from a seed in its ``params``."""
        return any(subsystem.is_random for subsystem in self.subsystems.values())

    # Building the diagram

    def add_subsystem(self, sys, sys_id=None):
        """Add a subsystem under a unique id, with all its inputs unconnected, and return the id.

        The ids ``plant``, ``controller`` and ``observer`` name the roles every
        tool reads (:func:`minilink.core.roles.roles`); one of each per level.
        ``sys_id=None`` takes the operators' default: the block's ``id``, else
        its class name, numbered on a repeat (``Pendulum``, ``Pendulum2``).
        """
        sys_id = self.new_subsystem_id(sys, sys_id)
        require_plain_id(sys_id)
        check_reserved_id(sys_id, self.subsystems)
        require_new_subsystem(sys, sys_id, self.subsystems)

        self.subsystems[sys_id] = sys
        self.connections[sys_id] = {port_id: None for port_id in sys.inputs}

        # The stacked state, with the new block
        self.n, self.state_index, self.state = state_layout(self.subsystems)

        return sys_id

    def new_subsystem_id(self, sys, sys_id=None) -> str:
        """``sys_id`` as given, else the operators' default id of ``sys`` not yet taken here."""
        if sys_id is not None:
            return sys_id

        # A real cycle: the assembly imports the diagrams built on this mixin
        from minilink.core.assembly import default_subsystem_id

        # A role (plant, controller, observer) once per level, as the operators place it
        base = default_subsystem_id(sys)
        check_reserved_id(base, self.subsystems)

        return unique_id(base, self.subsystems)

    def connect(self, source_sys_id, source_port_id, target_sys_id, target_port_id):
        """
        Connect a source output port to a target input port.

        ``source_sys_id="input"`` connects from a diagram boundary input;
        ``target_sys_id="output"`` connects to a diagram boundary output
        (used by :meth:`connect_new_output_port`). Existence and dimension
        are validated immediately so wiring mistakes fail at connect time,
        not at compile or simulation time. A subsystem input already connected
        is refused: :meth:`disconnect` it first to rewire it.
        """
        self.require_connectable(
            source_sys_id, source_port_id, target_sys_id, target_port_id
        )
        self.require_open_input(target_sys_id, target_port_id)

        # The target input reads the source output
        self.connections.setdefault(target_sys_id, {})[target_port_id] = (
            source_sys_id,
            source_port_id,
        )

    def disconnect(self, target_sys_id, target_port_id):
        """Open a subsystem input and return the ``(sys_id, port_id)`` it read, ``None`` if it was open."""
        require_subsystem_target(target_sys_id)
        self.target_port_of(target_sys_id, target_port_id)

        source = self.connections[target_sys_id][target_port_id]
        self.connections[target_sys_id][target_port_id] = None

        return source

    def connect_new_output_port(
        self,
        source_sys_id,
        source_port_id,
        output_port_id,
        dependencies=None,
        *,
        nominal_value=None,
        labels=None,
        units=None,
        lower=None,
        upper=None,
    ):
        """
        Expose a subsystem output port as a new diagram boundary output.

        ``dependencies=None`` derives the port's direct feedthrough from the
        wiring (see :class:`DiagramOutputPort`); a sequence of input ids or
        ``"all"`` declares it instead. The remaining keywords are the port's
        metadata, as in :meth:`add_output_port`.
        """
        port = self.subsystems[source_sys_id].outputs[source_port_id]
        if dependencies is not None:
            self.check_output_dependencies(output_port_id, dependencies)

        # The boundary output, evaluated through the diagram
        self.outputs[output_port_id] = DiagramOutputPort(
            self,
            source_sys_id,
            source_port_id,
            output_port_id,
            dim=port.dim,
            dependencies=dependencies,
            nominal_value=nominal_value,
            labels=labels,
            units=units,
            lower=lower,
            upper=upper,
        )

        # Wired from the subsystem port it exposes
        self.connect(source_sys_id, source_port_id, "output", output_port_id)

    def expose(self, *names, autowire=False):
        """
        Put inside ports on the diagram's edge, by name: ``box.expose("r", "y", "u")``.

        Each name is resolved in this order: the open inputs of that name inside
        the diagram become one edge input that feeds all of them; the one inside
        output of that name becomes an edge output; ``"x"`` with no such port is
        the box's own state, the stack of its blocks' states, as an edge output.
        A name that is none of these, or an output several blocks carry, is
        refused. Call it once the box is wired (after ``autowire`` or
        ``connect``: an input already connected is not open) and complete.
        Returns the diagram, for chaining.

        ``autowire=True`` wires the box by name first, then exposes: a group
        built in one call, ``box.expose("pose", "y", autowire=True)``. The
        inputs named here are meant to stay open inside, so the warning lists
        only an input that is neither wired nor exposed.
        """
        if autowire:
            # A real cycle: the operators import DiagramSystem, built on this mixin
            from minilink.core.operators import wire_by_name

            wire_by_name(self, expected_open=names, stacklevel=3)

        for name in names:
            open_inputs = [
                (sys_id, port_id)
                for sys_id, sys in self.subsystems.items()
                for port_id in sys.inputs
                if port_id == name and self.connections[sys_id][port_id] is None
            ]
            outputs = [
                sys_id for sys_id, sys in self.subsystems.items() if name in sys.outputs
            ]

            # The open inputs of that name: one edge input that feeds them all
            if open_inputs:
                self.expose_input(name, open_inputs)
                continue

            # Otherwise the one inside output of that name, or the box's own state
            self.require_exposable(name, outputs)

            if len(outputs) == 1:
                port = self.subsystems[outputs[0]].outputs[name]
                self.connect_new_output_port(
                    outputs[0],
                    name,
                    name,
                    nominal_value=port.nominal_value,
                    labels=port.labels,
                    units=port.units,
                    lower=port.lower,
                    upper=port.upper,
                )
            else:
                self.add_output_port(
                    "x",
                    dim=self.n,
                    function=self.compute_state,
                    dependencies=(),
                    labels=list(self.state.labels),
                    units=list(self.state.units),
                )

        return self

    def autowire(self, *, strict: bool = False) -> DiagramSystem:
        """
        Connect unconnected inputs by name: each takes the one output with its name and size.

        This is an optional diagram-building shortcut. It does not overwrite
        existing connections and returns ``self`` so it can be used fluently.
        """
        # A real cycle: the operators import DiagramSystem, built on this mixin
        from minilink.core.operators import autowire

        return autowire(self, strict=strict)

    # Naming a block and its signals

    def subsystem_id(self, subsystem):
        """The diagram id of a block: the id itself, checked, or the id of a block instance added to this diagram."""
        if isinstance(subsystem, str):
            require_known_id(subsystem, self.subsystems)
            return subsystem
        matches = [
            sys_id for sys_id, sub in self.subsystems.items() if sub is subsystem
        ]
        require_added_once(matches, self.subsystems)

        return matches[0]

    def of(self, block):
        """
        The block of this diagram named by its id or role, ``diagram.of("plant")``.

        A block inside a nested diagram is named by its path,
        ``"controller/mpc"``, through a diagram on a clock as through a plain
        one, or by its id alone, ``"mpc"``, when one block inside carries it:
        an id two blocks carry is refused with their paths. A block of this
        diagram's own level comes before one deeper of the same id.
        """
        if not isinstance(block, str):
            return self.subsystems[self.subsystem_id(block)]

        # An id alone that no block of this level carries: the one block inside that does
        sys_id, _, rest = block.partition("/")
        if not rest and sys_id not in self.subsystems:
            return block_named(self, sys_id)

        # A path: its first id here, the rest in the diagram that block holds
        subsystem = self.subsystems[self.subsystem_id(sys_id)]

        return subsystem if not rest else diagram_in(subsystem, sys_id).of(rest)

    def subsystem_signal(self, subsystem, port_id: str) -> str:
        """Return ``'{sys_id}:{port_id}'`` for a subsystem output port."""
        sys_id = self.subsystem_id(subsystem)
        outputs = self.subsystems[sys_id].outputs
        require_output_port(outputs, sys_id, port_id)

        return f"{sys_id}:{port_id}"

    # Random draws and topology

    def realize(self, key):
        """Nested params with every random block realized under its own stream, named by its id."""
        return {
            sys_id: subsystem.realize(None if key is None else child_seed(key, sys_id))
            for sys_id, subsystem in self.subsystems.items()
        }

    def check_algebraic_loops(self):
        """
        Check the wiring for algebraic loops; the port order is :func:`evaluation_order_of`.

        Raises
        ------
        RuntimeError
            If an algebraic loop is found (with full cycle path in the message).
        """
        check_algebraic_loops(self)

    # Gather: one block's state, input and params from the diagram's

    def subsystem_trajectory(self, path, traj, params=None):
        """
        The trajectory of one block inside the diagram's own ``traj``.

        As recorded when ``traj`` holds the block's input
        (:meth:`~minilink.core.trajectory.Trajectory.of`), else rebuilt through
        the diagram (:meth:`rebuilt_trajectory`). ``path`` is a block id, or
        ``"a/b"`` for a block inside a nested diagram; ``params`` is the tree
        the trajectory was made with (``None``: the blocks' current numbers).
        """
        recorded = traj.roles.get(path)
        if recorded is not None and recorded["u"] is not None:
            return traj.of(path)

        return self.rebuilt_trajectory(path, traj, params)

    def rebuilt_trajectory(self, path, traj, params=None):
        """A block's trajectory with its input computed again from ``traj``: refused where the diagram has no way to."""
        raise ValueError(
            f"this trajectory records no input for {path!r}: record=({path + ':u'!r},)"
        )

    def get_local_state(self, x, sys_id):
        """Extract one subsystem's state from the stacked state vector."""
        start, end = self.state_index[sys_id]
        return x[start:end]

    def get_local_input(self, x, u, t, sys_id, dependencies="all", params=None):
        """
        Assemble one subsystem's local input vector from its connected sources.

        On flow diagrams the third slot is simulation time ``t`` (float).
        On step diagrams the third slot is step index ``k`` (int).

        Input ports outside ``dependencies`` contribute their constant nominal
        value (used to break false feedthrough when evaluating output ports).
        """
        subsystem = self.subsystems[sys_id]

        # Each input port's value: its source's, or its nominal one outside dependencies
        pieces = []
        for port_id, port in subsystem.inputs.items():
            if dependencies != "all" and port_id not in dependencies:
                port_u = port.nominal_value
            else:
                port_u = self.get_subsystem_input_port(
                    x, u, t, sys_id, port_id, params=params
                )
            pieces.append(port_u)

        xp = array_module(x, u, *pieces)

        # The local input stacks the port values, one block per port
        if pieces:
            local_u = xp.concatenate(
                [xp.asarray(piece).reshape(-1) for piece in pieces]
            )
        else:
            local_u = xp.array([])

        return local_u

    def subsystem_params(self, params, sys_id):
        """Route nested diagram params to one subsystem (strict contract).

        ``None`` → ``None`` (subsystem uses its live ``self.params``);
        a mapping → ``params[sys_id]`` (every block id must be present).
        Anything else is a contract violation.
        """
        if params is None:
            return None
        require_params_mapping(params)

        return params[sys_id]

    def compute_subsystem_output_port(self, x, u, t, sys_id, port_id, params=None):
        """Evaluate one subsystem output port, recursing through its sources."""
        port = self.subsystems[sys_id].outputs[port_id]
        local_x = self.get_local_state(x, sys_id)
        local_u = self.get_local_input(
            x, u, t, sys_id, port.dependencies, params=params
        )
        local_params = self.subsystem_params(params, sys_id)

        return port.compute(local_x, local_u, t, local_params)

    # Graphics: every block's frames and geometry, under its id

    def get_kinematic_geometry(self):
        """Every subsystem's kinematic geometry, keyed under its id."""
        # Lazy import: the graphics load on first use, not with the core
        from minilink.graphical.animation.visualization import (
            merge_subsystem_geometry,
        )

        merged: dict[str, list] = {}
        for sys_id, subsystem in self.subsystems.items():
            merge_subsystem_geometry(merged, subsystem.get_kinematic_geometry(), sys_id)

        return merged

    def tf(self, x, u, t=0, params=None):
        """Every subsystem's frames ``T = tf(x, u, t)``, keyed under its id."""
        # Lazy import: the graphics load on first use, not with the core
        from minilink.graphical.animation.visualization import (
            namespace_subsystem_frames,
        )

        check_diagram_params(params, self.subsystems)

        frames = {}
        for sys_id, subsystem in self.subsystems.items():
            local_x = self.get_local_state(x, sys_id)
            local_u = self.get_local_input(x, u, t, sys_id, params=params)
            local_params = self.subsystem_params(params, sys_id)
            sub_frames = dict(subsystem.tf(local_x, local_u, t, local_params))
            frames.update(namespace_subsystem_frames(sub_frames, sys_id))

        return frames

    def get_dynamic_geometry(self, x, u, t=0, params=None):
        """Every subsystem's per-frame geometry, keyed under its id."""
        # Lazy import: the graphics load on first use, not with the core
        from minilink.graphical.animation.visualization import (
            merge_subsystem_geometry,
        )

        check_diagram_params(params, self.subsystems)

        merged: dict[str, list] = {}
        for sys_id, subsystem in self.subsystems.items():
            local_x = self.get_local_state(x, sys_id)
            local_u = self.get_local_input(x, u, t, sys_id, params=params)
            local_params = self.subsystem_params(params, sys_id)
            merge_subsystem_geometry(
                merged,
                subsystem.get_dynamic_geometry(local_x, local_u, t, local_params),
                sys_id,
            )

        return merged

    ###########################################################################
    # Internal machinery
    ###########################################################################

    def require_connectable(
        self, source_sys_id, source_port_id, target_sys_id, target_port_id
    ):
        """Refuse a connection whose ports do not exist or differ in size."""
        source_port = self.source_port_of(source_sys_id, source_port_id)
        target_port = self.target_port_of(target_sys_id, target_port_id)

        if source_port.dim != target_port.dim:
            raise ValueError(
                f"Port dimension mismatch: {source_sys_id}:{source_port_id} "
                f"has dim {source_port.dim}, {target_sys_id}:{target_port_id} "
                f"has dim {target_port.dim}"
            )

    def require_open_input(self, target_sys_id, target_port_id):
        """Refuse to rewire a subsystem input that already reads a source."""
        if target_sys_id == "output":
            return
        source = self.connections.get(target_sys_id, {}).get(target_port_id)
        if source is not None:
            raise ValueError(
                f"{target_sys_id}:{target_port_id} is already connected to "
                f"{source[0]}:{source[1]}; disconnect('{target_sys_id}', "
                f"'{target_port_id}') first to rewire it"
            )

    def source_port_of(self, source_sys_id, source_port_id):
        """The port a connection reads: a boundary input, or a subsystem output."""
        if source_sys_id == "input":
            if source_port_id not in self.inputs:
                raise ValueError(
                    f"Unknown diagram input port '{source_port_id}'; "
                    f"available: {', '.join(self.inputs) or '(none)'}"
                )
            return self.inputs[source_port_id]

        if source_sys_id not in self.subsystems:
            raise ValueError(
                f"Unknown source subsystem '{source_sys_id}'; "
                f"available: {', '.join(self.subsystems) or '(none)'}"
            )
        source_outputs = self.subsystems[source_sys_id].outputs
        if source_port_id not in source_outputs:
            raise ValueError(
                f"Unknown output port '{source_sys_id}:{source_port_id}'; "
                f"available: {', '.join(source_outputs) or '(none)'}"
            )
        return source_outputs[source_port_id]

    def target_port_of(self, target_sys_id, target_port_id):
        """The port a connection feeds: a boundary output, or a subsystem input."""
        if target_sys_id == "output":
            if target_port_id not in self.outputs:
                raise ValueError(
                    f"Unknown diagram output port '{target_port_id}'; "
                    f"available: {', '.join(self.outputs) or '(none)'}"
                )
            return self.outputs[target_port_id]

        if target_sys_id not in self.subsystems:
            raise ValueError(
                f"Unknown target subsystem '{target_sys_id}'; "
                f"available: {', '.join(self.subsystems) or '(none)'}"
            )
        target_inputs = self.subsystems[target_sys_id].inputs
        if target_port_id not in target_inputs:
            raise ValueError(
                f"Unknown input port '{target_sys_id}:{target_port_id}'; "
                f"available: {', '.join(target_inputs) or '(none)'}"
            )
        return target_inputs[target_port_id]

    def expose_input(self, name, targets):
        """One edge input ``name`` feeding the open inputs ``targets``."""
        self.require_new_input(name)
        ports = [self.subsystems[sys_id].inputs[port_id] for sys_id, port_id in targets]
        dims = {port.dim for port in ports}
        require_one_size(name, dims)

        # The edge input takes the first open input's size and metadata
        first = ports[0]
        self.add_input_port(
            name,
            dim=first.dim,
            nominal_value=first.nominal_value,
            labels=first.labels,
            units=first.units,
            lower=first.lower,
            upper=first.upper,
        )

        # It feeds every open input of that name
        for sys_id, port_id in targets:
            self.connect("input", name, sys_id, port_id)

    def require_new_input(self, name):
        """Refuse an edge input name the diagram already carries."""
        if name in self.inputs:
            raise ValueError(
                f"{name!r} is already an input on the edge of {self.name!r}"
            )

    def require_exposable(self, name, outputs):
        """Refuse an output several blocks carry, and a name with nothing to expose."""
        if len(outputs) > 1:
            raise ValueError(
                f"{name!r} is an output of several blocks ({', '.join(outputs)}); "
                "expose one of them with connect_new_output_port"
            )
        if not outputs and name != "x":
            raise ValueError(
                f"{name!r} is neither an open input nor an output of a block in "
                f"{self.name!r}; subsystems: {', '.join(self.subsystems) or '(none)'}"
            )

    def get_subsystem_input_port(self, x, u, t, sys_id, port_id, params=None):
        """Value of one subsystem input port: connected source or nominal fallback."""
        source = self.connections[sys_id][port_id]

        if source is None:
            return self.subsystems[sys_id].inputs[port_id].nominal_value

        source_sys_id, source_port_id = source

        if source_sys_id == "input":
            return self.ports(u)[source_port_id]
        return self.compute_subsystem_output_port(
            x, u, t, source_sys_id, source_port_id, params=params
        )


class DiagramOutputPort(OutputPort):
    """
    A diagram boundary output: one subsystem output port exposed on the diagram.

    Its direct feedthrough is derived from the current wiring
    (``feedthrough_inputs``) unless declared explicitly, so a nested
    diagram reports exactly the dependencies a leaf would, and wiring done
    after the port was exposed is still accounted for.
    """

    def __init__(
        self,
        diagram,
        source_sys_id,
        source_port_id,
        id,
        *,
        dim=None,
        dependencies=None,
        nominal_value=None,
        labels=None,
        units=None,
        lower=None,
        upper=None,
    ):
        # The diagram and the subsystem port it exposes; set before
        # OutputPort.__init__, whose dependencies go through the property below
        self.diagram = diagram
        self.source = (source_sys_id, source_port_id)
        self.declared_dependencies = None

        # The port, evaluated through the diagram
        OutputPort.__init__(
            self,
            id,
            dim=dim,
            function=self.source_output,
            dependencies=dependencies,
            nominal_value=nominal_value,
            labels=labels,
            units=units,
            lower=lower,
            upper=upper,
        )

    @property
    def dependencies(self):
        """Declared dependencies, else the boundary inputs the source feeds through from."""
        if self.declared_dependencies is not None:
            return self.declared_dependencies
        return feedthrough_inputs(self.diagram, *self.source)

    @dependencies.setter
    def dependencies(self, value):
        self.declared_dependencies = value

    def source_output(self, x, u, t=0, params=None):
        """The exposed subsystem port, evaluated through the diagram."""
        source_sys_id, source_port_id = self.source
        return self.diagram.compute_subsystem_output_port(
            x, u, t, source_sys_id, source_port_id, params=params
        )


def check_diagram_params(params, subsystem_ids):
    """Check the nested diagram params contract.

    ``params`` must be ``None`` or a mapping that names every subsystem id.
    A missing id is an error; unknown ids raise so sys-id typos fail loudly.

    Called once at public entry points (``DiagramSystem.f``, ``tf``,
    ``get_dynamic_geometry``, the evaluators given ``params``, the ``params``
    setter), not inside the recursion.

    Parameters
    ----------
    params : None or Mapping
        Candidate diagram-level params, e.g. ``{"plant": {…}, "controller": {…}}``.
    subsystem_ids : container of str
        Valid subsystem ids (e.g. ``diagram.subsystems``).
    """
    if params is None:
        return

    require_params_mapping(params)

    unknown = [key for key in params if key not in subsystem_ids]
    if unknown:
        names = ", ".join(repr(key) for key in unknown)
        available = ", ".join(repr(key) for key in subsystem_ids)
        raise ValueError(
            f"Unknown subsystem ids in diagram params: {names}; available: {available}"
        )

    missing = [key for key in subsystem_ids if key not in params]
    if missing:
        names = ", ".join(repr(key) for key in missing)
        raise ValueError(f"Diagram params must name every subsystem; missing: {names}")


def iter_subsystems(diagram, prefix=()):
    """Yield ``(id_path, subsystem)`` for every block of a diagram, nested diagrams included."""
    for sys_id, subsystem in diagram.subsystems.items():
        path = (*prefix, sys_id)
        yield path, subsystem
        if hasattr(subsystem, "subsystems"):
            yield from iter_subsystems(subsystem, path)


###############################################################################
# Internal machinery
###############################################################################


def bubble_solver_info(info, subsystems) -> None:
    """Write the solver hints a diagram derives from its blocks into ``info``.

    The diagram is discontinuous when any subsystem is. Its smallest time
    constant is the smallest one its subsystems state, ``∞`` when none states
    one: a block that says nothing, and one whose spectrum is all zero (an
    integrator), bound nothing. Its
    sample period is the base period of the sampled subsystems' (their greatest
    common divisor), and it has none when no subsystem is sampled. Read at each
    access, so a hint changed on a block after composition reaches the
    diagram; one set by hand on the diagram is replaced at the next read.
    """
    # Discontinuous when any subsystem is
    info["discontinuous_behavior"] = any(
        subsystem.solver_info.get("discontinuous_behavior", False)
        for subsystem in subsystems.values()
    )

    # τ_min = min over the subsystems, ∞ when none states a time constant
    info["smallest_time_constant"] = min(
        (
            subsystem.solver_info.get("smallest_time_constant", np.inf)
            for subsystem in subsystems.values()
        ),
        default=np.inf,
    )

    # The base period of the held signals, when any subsystem is sampled: every
    # hold period a whole number of it
    periods = {
        subsystem.solver_info["sample_period"]
        for subsystem in subsystems.values()
        if "sample_period" in subsystem.solver_info
    }
    if len(periods) == 1:
        info["sample_period"] = periods.pop()
    elif periods:
        # A real cycle: the sampled diagram imports the wiring
        from minilink.core.discrete.sampled_diagram import base_period_of

        info["sample_period"] = base_period_of(sorted(periods))
    else:
        info.pop("sample_period", None)


def stacked_x0(subsystems):
    """The blocks' ``x0`` stacked in insertion order, a fresh float array."""
    if not subsystems:
        return np.zeros(0)

    return np.concatenate(
        [np.asarray(sub.x0, dtype=float).reshape(-1) for sub in subsystems.values()]
    )


def write_through_x0(diagram, value, n) -> None:
    """Write each block's slice of ``value`` (the diagram's stacked state, size ``n``) to the block."""
    value = np.array(value, dtype=float).reshape(-1)
    require_x0_size(diagram, value, n)
    for sys_id, sub in diagram.subsystems.items():
        start, end = diagram.state_index[sys_id]
        if end > start:
            sub.x0 = value[start:end]


def require_x0_size(diagram, value, n) -> None:
    """Refuse an ``x0`` whose size is not the diagram's state size."""
    if value.size != n:
        raise ValueError(
            f"{diagram.name}: x0 has size {value.size}, the diagram's state has {n}"
        )


def state_layout(subsystems):
    """
    The stacked state layout of a diagram's blocks: ``(n, state_index, state)``.

    The stacked state vector is ``x = [x_1; x_2; ...]`` in subsystem insertion
    order; ``state_index`` maps each subsystem id to its ``(start, end)``
    indices in the stacked vector. State labels are prefixed with the
    subsystem id whenever the same label appears in several subsystems. The
    stacked ``x0`` is not part of it: it is a view of the blocks
    (:func:`stacked_x0`).
    """
    # x = [x_1; x_2; ...]: each subsystem's (start, end) in the stack
    state_index = {}
    idx = 0
    for sys_id, subsystem in subsystems.items():
        state_index[sys_id] = (idx, idx + subsystem.n)
        idx += subsystem.n

    # A label several subsystems share takes its subsystem id as a prefix
    owned_labels = [
        (sys_id, label)
        for sys_id, subsystem in subsystems.items()
        for label in subsystem.state.labels
    ]
    label_counts = {}
    for _, label in owned_labels:
        label_counts[label] = label_counts.get(label, 0) + 1
    labels = [
        f"{sys_id}:{label}" if label_counts[label] > 1 else label
        for sys_id, label in owned_labels
    ]

    # The stacked state signal
    n = idx
    state = VectorSignal("x", dim=n)

    # The subsystems' metadata, stacked in insertion order
    if subsystems:
        substates = [sub.state for sub in subsystems.values()]
        state.labels = labels
        state.units = [unit for s in substates for unit in s.units]
        state.upper = np.concatenate([s.upper for s in substates])
        state.lower = np.concatenate([s.lower for s in substates])
        state.nominal_value = np.concatenate([s.nominal_value for s in substates])

    return n, state_index, state


def require_params_mapping(params):
    """Refuse diagram params that are not a mapping keyed by subsystem id."""
    if not isinstance(params, Mapping):
        raise TypeError(
            "Diagram params must be a mapping keyed by subsystem id "
            f"(e.g. {{'plant': {{...}}}}), got {type(params).__name__}"
        )


def require_one_size(name, dims):
    """Refuse open inputs of one name that differ in size."""
    if len(dims) != 1:
        raise ValueError(
            f"the open inputs named {name!r} have different sizes ({sorted(dims)}); "
            "wire them with connect"
        )


def require_plain_id(sys_id):
    """Refuse a block id holding a path separator: ``.`` and ``/`` join parameter paths, ``:`` a port."""
    separators = [c for c in ".:/" if c in str(sys_id)]
    if separators:
        raise ValueError(
            f"block id {sys_id!r} holds {''.join(separators)!r}: '.' and '/' join "
            "parameter paths ('controller.Kp') and ':' names a port ('plant:y'); "
            "use letters, digits and '_' (motor_v2)"
        )


def require_new_subsystem(sys, sys_id, subsystems):
    """Refuse a block the diagram already holds: its numbers would have two paths in the diagram's tree."""
    held = [existing_id for existing_id, block in subsystems.items() if block is sys]
    if held:
        raise ValueError(
            f"this block is already in the diagram as {held[0]!r}; a block is added "
            f"once (its params have one home): add a copy under {sys_id!r}, "
            "copy.deepcopy(block)"
        )


def diagram_in(block, sys_id):
    """The diagram a block holds; refuse a leaf, which holds no block."""
    inner = diagram_inside(block)
    if inner is None:
        raise ValueError(f"{sys_id!r} is a block, not a diagram: it holds no block")

    return inner


def diagram_inside(block):
    """The diagram a block holds, itself or the one it puts on a clock; ``None`` for a leaf."""
    inner = block if hasattr(block, "subsystems") else getattr(block, "source", None)

    return inner if hasattr(inner, "subsystems") else None


def paths_named(diagram, sys_id, prefix=()):
    """The ``(path, block)`` of every block inside ``diagram`` whose id is ``sys_id``, through nested diagrams and diagrams on a clock."""
    found = []
    for child_id, child in diagram.subsystems.items():
        path = (*prefix, child_id)
        if child_id == sys_id:
            found.append(("/".join(path), child))
        inner = diagram_inside(child)
        if inner is not None:
            found.extend(paths_named(inner, sys_id, path))

    return found


def block_named(diagram, sys_id):
    """The one block inside ``diagram`` whose id is ``sys_id``; refuse an id no block carries, or several do."""
    found = paths_named(diagram, sys_id)
    if not found:
        require_known_id(sys_id, diagram.subsystems)
    if len(found) > 1:
        paths = [path for path, _ in found]
        raise ValueError(
            f"{len(found)} blocks are named {sys_id!r} in this diagram: {paths}; "
            "name one by its path"
        )

    return found[0][1]


def require_known_id(sys_id, subsystems):
    """Refuse an id no block of the diagram carries, naming the known ones."""
    if sys_id not in subsystems:
        raise ValueError(
            f"no block {sys_id!r} in this diagram; its blocks are {list(subsystems)}"
        )


def require_added_once(matches, subsystem_ids):
    """Refuse a block the diagram does not hold, or holds under several ids."""
    if not matches:
        raise ValueError(
            "Subsystem is not part of this diagram. "
            f"Available ids: {', '.join(subsystem_ids) or '(none)'}"
        )
    if len(matches) > 1:
        rendered = ", ".join(matches)
        raise ValueError(
            "Subsystem appears more than once in this diagram "
            f"({rendered}); use an explicit 'sys_id:port' name instead."
        )


def require_output_port(outputs, sys_id, port_id):
    """Refuse a port id the subsystem does not carry as an output."""
    if port_id not in outputs:
        raise ValueError(
            f"Unknown output port {port_id!r} on subsystem {sys_id!r}; "
            f"available: {', '.join(outputs) or '(none)'}"
        )


def require_subsystem_target(target_sys_id):
    """Refuse to disconnect a diagram output: its source is set where it is exposed."""
    if target_sys_id == "output":
        raise ValueError(
            "disconnect opens a subsystem input; a diagram output is set where it is "
            "exposed (connect_new_output_port or expose)"
        )


def unique_id(base, existing) -> str:
    """``base``, else the first of ``base2``, ``base3``, … not in ``existing``."""
    if base not in existing:
        return base

    i = 2
    while f"{base}{i}" in existing:
        i += 1

    return f"{base}{i}"
