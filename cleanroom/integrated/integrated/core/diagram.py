"""The diagram: subsystems and connections, a System whose ``f`` and ``h`` are its compile's.

The wiring table and its verbs (``add_subsystem``, ``connect``, ``connect_new_output_port``,
``expose``, ``autowire``) are today's, borrowed (BORROWED.md): round 2 keeps every one of them
(``autowire`` and ``expose`` at the middle, the boundary outputs of a nested box). What
changes is underneath: the interpreted reference evaluation is gone (round 2, core 2 (a));
a diagram's ``f``, ``h``, an exposed output and a block's local input are read off the one
compile, which walks nested diagrams by path. The step and sampled names are the same class
(core A's "one class; the step and sampled names as thin subclasses").
"""

import numpy as np

from integrated.core.system import DynamicSystem, StepSystem, System
from minilink.core.wiring import WiredDiagramMixin, check_diagram_params

###############################################################################
# Public API
###############################################################################


class Wired(WiredDiagramMixin):
    """What every diagram is, whatever its blocks' kind: the wiring, read off one compile."""

    def __init__(self):
        self.subsystems = {}
        self.connections = {}
        self.compiled_cache = None
        System.__init__(self, 0)
        self.init_wiring()

    # Parameters: the blocks' own dicts, by id; an assignment writes each block's

    @property
    def params(self):
        return {sys_id: sub.params for sys_id, sub in self.subsystems.items()}

    @params.setter
    def params(self, value):
        check_diagram_params(value, self.subsystems)
        if not value:
            return
        for sys_id, sub_params in value.items():
            self.subsystems[sys_id].params = sub_params

    @property
    def sample_period(self):
        """The base period of the clocked blocks inside, or ``None``."""
        return self.solver_info.get("sample_period")

    # Equations: the compile's

    def f(self, x, u=None, t=0, params=None):
        return self.compiled().f(x, u, t, self.live(params))

    def h(self, x, u=None, t=0, params=None):
        if "y" not in self.outputs:
            return np.zeros(0)
        return self.compiled().output("y", x, u, t, self.live(params))

    def step(self, x, u=None, k=0, params=None):
        return self.compiled().step(x, u, k, self.live(params))

    def compute_subsystem_output_port(self, x, u, t, sys_id, port_id, params=None):
        """One block's output, evaluated through the diagram (an exposed output reads this)."""
        return self.compiled().signal(f"{sys_id}:{port_id}", x, u, t, self.live(params))

    def get_local_input(self, x, u, t, sys_id, dependencies="all", params=None):
        """One block's stacked input at ``(x, u, t)``."""
        return self.compiled().input_of(sys_id, x, u, t, self.live(params))

    def source_port_of(self, source_sys_id, source_port_id):
        """The port a wire reads; a block's state is always readable as ``x``."""
        sub = self.subsystems.get(source_sys_id)
        if source_port_id == "x" and sub is not None and "x" not in sub.outputs and sub.n:
            return sub.state
        return WiredDiagramMixin.source_port_of(self, source_sys_id, source_port_id)

    def check_algebraic_loops(self):
        """A loop of feedthrough outputs is refused by the compile's ordering."""
        self.compiled()

    def port_samples(self, traj, name, params=None):
        """One signal at every sample of ``traj``, ``(dim, N)``."""
        compiled = self.compiled()
        values = [compiled.signal(name, traj.x[:, i], traj.u[:, i], t, self.live(params))
                  for i, t in enumerate(traj.t)]
        return np.stack([np.asarray(v, dtype=float).reshape(-1) for v in values], axis=1)

    def reconstruct_internal_signals(self, traj, ports=None, params=None):
        """The named signals (every block output by default) at every sample of ``traj``: one evaluation a sample."""
        compiled = self.compiled()
        names = list(ports) if ports is not None else compiled.signal_names()
        columns = {name: [] for name in names}
        for i, t in enumerate(traj.t):
            x, u, t, P = compiled.boundary(traj.x[:, i], traj.u[:, i], t, self.live(params))
            values = compiled.evaluate(x, u, t, P)
            for name in names:
                columns[name].append(np.asarray(compiled.named(name, values, x, u), dtype=float).reshape(-1))
        return traj.with_signals({name: np.stack(column, axis=1) for name, column in columns.items()})

    def compiled(self):
        """The compile of the diagram as it is wired now (kept until the wiring changes)."""
        key = structure_key(self)
        if self.compiled_cache is None or self.compiled_cache[0] != key:
            # A real cycle: the compile reads diagrams
            from integrated.core.compile import compile_system

            self.compiled_cache = (key, compile_system(self))
        return self.compiled_cache[1]

    def live(self, params):
        return self.params if params is None else params

    def compile(self, *, backend="numpy", verbose=False):
        from integrated.core.compile import compile_system

        return compile_system(self, backend=backend)


class DiagramSystem(Wired, DynamicSystem):
    """Subsystems and connections: ``x = [x_1; x_2; …]``, ``ẋ_i = f_i(x_i, u_i, t; p_i)``, ``u_i`` read through the wiring."""


class StepDiagramSystem(Wired, StepSystem):
    """A diagram of tick laws: ``x⁺ = [step_1(x_1, u_1, k); …]``."""


class SampledDiagramSystem(StepDiagramSystem):
    """A diagram holding blocks on clocks: the plant integrated inside each tick, by its own solver."""


def subsystem_layouts(diagram, recorded=(), offset=0, prefix=""):
    """Every block's state slice and recorded input, by path: what ``traj.of(path)`` reads."""
    layouts = {}
    for sys_id, sub in diagram.subsystems.items():
        start, end = diagram.state_index[sys_id]
        path = f"{prefix}{sys_id}"
        layouts[path] = {"x": (offset + start, offset + end),
                         "u": f"{path}:u" if f"{path}:u" in recorded else None}
        inner = sub.sys if hasattr(sub, "sys") and hasattr(sub.sys, "subsystems") else sub
        if hasattr(inner, "subsystems"):
            layouts.update(subsystem_layouts(inner, recorded, offset + start, f"{path}/"))
    return layouts


def subsystem_run(diagram, path, traj, params=None):
    """The run of one block as it saw it: its state slice and its input, recomputed from the run."""
    from minilink.core.trajectory import Trajectory

    layout = subsystem_layouts(diagram)[path]
    x = traj.x[slice(*layout["x"])]
    u = diagram.port_samples(traj, f"{path}:u", params)
    return Trajectory(t=traj.t, x=x, u=u)


###############################################################################
# Internal machinery
###############################################################################


def structure_key(diagram):
    """What a compile depends on besides the numbers: the blocks, the wiring, the exposed ports."""
    parts = []
    for sys_id, sub in diagram.subsystems.items():
        inner = structure_key(sub) if hasattr(sub, "subsystems") else ()
        parts.append((sys_id, id(sub), sub.n, tuple(sub.inputs), tuple(sub.outputs), inner))
    wiring = tuple((target, tuple(sorted((p, s) for p, s in ports.items() if s is not None)))
                   for target, ports in diagram.connections.items())
    return (tuple(parts), wiring, tuple(diagram.inputs), tuple(diagram.outputs))
