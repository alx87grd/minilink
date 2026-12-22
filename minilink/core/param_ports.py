"""A block whose numbers arrive on ports: leaves of its ``params`` read from input ports."""

from __future__ import annotations

import math

import numpy as np

from minilink.core.backends import array_module
from minilink.core.discrete.step_system import StepSystem
from minilink.core.params import DelegatedParams, lookup, with_leaves
from minilink.core.signals import InputPort, OutputPort
from minilink.core.system import DynamicSystem, System

###############################################################################
# Public API
###############################################################################


def param_ports_of(source, bindings):
    """The view of ``source`` that reads the leaves of ``bindings`` (leaf path → port name) from input ports: ``block.param_ports({...})``."""
    require_new_ports(source, bindings)

    # The library tells a block with a flow by its type
    if isinstance(source, DynamicSystem):
        return DynamicParamPorts(source, bindings)

    return ParamPorts(source, bindings)


class ParamPorts(System):
    """
    A view of ``source`` that reads some of its numbers from input ports.

    The source's equations are ``dx = f(x, u, t; p)`` and ``y = h(x, u, t; p)``.
    The view stacks the bound leaves after the source's input, ``u = (u_s, w)``,
    and evaluates the source on its own input ``u_s`` and on its tree with those
    leaves replaced, ``p[w]``.

    It carries the source's state, ports, labels and drawing, and one more input
    port per bound leaf, sized as the leaf; a port left unwired reads the leaf's
    value in the source's ``params``. Every output feeds the bound ports through.
    The source itself is unchanged, and its ``params`` are the view's. Built by
    :meth:`~minilink.core.system.System.param_ports`.

    Three limits. A number the source reads when it is built (a table, a size,
    a solver hint) does not follow its port. The equations are evaluated at the
    port's value and carry no term in its rate of change. And the bound ports
    are inputs: a planner given the view as its model would optimize them, so a
    plan's model takes its varying numbers from the MPC's ``inputs``.

    A static source gives this view; a source with a flow gives a
    :class:`DynamicParamPorts`, which adds ``f``.

    Parameters
    ----------
    source : System
        A continuous or static block.
    bindings : dict
        Leaf path → input port name: ``{"u_max": "u_max", "path.waypoints": "waypoints"}``.
    """

    def __init__(self, source, bindings):
        # The source, and the leaves read from ports
        self.source = source
        self.bindings = dict(bindings)
        self.shapes = {
            path: np.shape(lookup(source.params, path)) for path in self.bindings
        }

        # The System shell: its zero start would write through to the source,
        # whose own start is put back
        x0 = np.array(source.x0, dtype=float)
        System.__init__(self, source.n)
        source.x0 = x0
        self.name = source.name
        self.id = source.id
        self.built = True

        # State: the source's (its x0 a view), labels, units, bounds and nominal value
        self.state = source.state

        # Inputs: the source's, then one per bound leaf
        self.inputs = dict(source.inputs)
        for path, port in self.bindings.items():
            self.inputs[port] = ParamPort(port, source, path)

        # Outputs: the source's, each evaluated on the bound tree and reading the bound ports
        self.outputs = {
            port_id: bound_output(self, port)
            for port_id, port in source.outputs.items()
        }

        # Graphics: the source's camera hints (its geometry and poses are read through it)
        self.camera_target = source.camera_target
        self.camera_plot_axes = source.camera_plot_axes
        self.camera_scale = source.camera_scale
        self.camera_follow_frame = source.camera_follow_frame
        self.camera_priority = source.camera_priority

    # The source's numbers, start and solver hints: one home, the source

    def source_params(self):
        return self.source.params

    def write_source_params(self, value):
        if self.__dict__.get("built"):
            self.source.params = value

    params = DelegatedParams(
        source_params,
        write_source_params,
        "The source's ``params``, its one home: an edit through the view is the source's.",
        "source",
    )

    @property
    def x0(self):
        """The source's ``x0``, read live; setting it writes through to the source."""
        return np.asarray(self.source.x0, dtype=float)

    @x0.setter
    def x0(self, value):
        self.source.x0 = np.array(value, dtype=float)

    @property
    def solver_info(self) -> dict:
        """The source's solver hints, read live."""
        return self.source.solver_info

    @solver_info.setter
    def solver_info(self, value: dict):
        return

    @property
    def is_random(self):
        return self.source.is_random

    def realize(self, key):
        return self.source.realize(key)

    # The equations: the source's, on its own input and its tree with the bound leaves

    def split(self, u, params):
        """``(u_s, p[w])``: the source's input, and its tree with each bound leaf read from its port."""
        params = self.params if params is None else params
        xp = array_module(u)

        u_s = u[: self.source.m]

        # Each bound leaf takes the next size(leaf) entries of u, in the leaf's shape
        leaves = {}
        i = self.source.m
        for path, shape in self.shapes.items():
            size = math.prod(shape)
            leaves[path] = xp.reshape(u[i : i + size], shape)
            i += size

        return u_s, with_leaves(params, leaves)

    def h(self, x, u, t=0, params=None):
        u_s, params = self.split(u, params)

        return self.source.h(x, u_s, t, params)

    # Display: the source's drawing, on the bound tree

    def get_kinematic_geometry(self):
        return self.source.get_kinematic_geometry()

    def tf(self, x, u, t=0, params=None):
        u_s, params = self.split(u, params)

        return self.source.tf(x, u_s, t, params)

    def get_dynamic_geometry(self, x, u, t=0, params=None):
        u_s, params = self.split(u, params)

        return self.source.get_dynamic_geometry(x, u_s, t, params)


class DynamicParamPorts(ParamPorts, DynamicSystem):
    """A :class:`ParamPorts` of a source with a flow: ``dx = f(x, u_s, t; p[w])``."""

    def f(self, x, u, t=0, params=None):
        u_s, params = self.split(u, params)

        return self.source.f(x, u_s, t, params)


###############################################################################
# Internal machinery
###############################################################################


class ParamPort(InputPort):
    """An input port that carries a leaf of ``source.params``: its nominal value is the leaf, read live."""

    def __init__(self, id, source, path):
        self.source = source
        self.path = path
        value = np.asarray(lookup(source.params, path), dtype=float)
        InputPort.__init__(self, id, dim=value.size)

    @property
    def nominal_value(self):
        """The leaf's value in the source's ``params``, flat: what the port reads when it is not wired."""
        value = lookup(self.source.params, self.path)

        return np.asarray(value, dtype=float).reshape(-1)

    @nominal_value.setter
    def nominal_value(self, value):
        # The leaf is the value's one home: the signal's zero default is not kept
        return


class BoundCompute:
    """The compute function of one output of a :class:`ParamPorts`: the source's, on the bound tree."""

    def __init__(self, view, port_id):
        self.view = view
        self.port_id = port_id

    def __call__(self, x, u, t=0, params=None):
        u_s, params = self.view.split(u, params)

        return self.view.source.outputs[self.port_id].compute(x, u_s, t, params)


def bound_output(view, port):
    """``port`` of the source as an output of ``view``: the same signal, reading the bound ports too."""
    bound = tuple(view.bindings.values())
    if port.dependencies == "all":
        dependencies = "all"
    else:
        dependencies = tuple(port.dependencies) + bound

    return OutputPort(
        port.id,
        dim=port.dim,
        function=BoundCompute(view, port.id),
        dependencies=dependencies,
        nominal_value=port.nominal_value,
        labels=port.labels,
        units=port.units,
        lower=port.lower,
        upper=port.upper,
    )


def require_new_ports(source, bindings):
    """Refuse a block on a clock, a diagram, a port name the source carries, and one name for two leaves."""
    if hasattr(source, "subsystems"):
        raise TypeError(
            f"{source.name!r} is a diagram: bind the numbers of its blocks, each "
            "before it is placed"
        )
    if isinstance(source, StepSystem):
        raise TypeError(
            f"{source.name!r} is on a clock: bind its numbers first, "
            "block.param_ports({...}) % dt"
        )
    ports = list(bindings.values())
    taken = [port for port in ports if port in source.inputs]
    if taken:
        raise ValueError(f"{taken} already name inputs of {source.name!r}")
    if len(set(ports)) < len(ports):
        raise ValueError(f"one port per leaf: {ports} names a port twice")
