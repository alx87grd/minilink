"""Step diagrams: discrete-time systems built by connecting step and static blocks."""

import numpy as np

from minilink.core.backends import array_module
from minilink.core.discrete.step_system import StepSystem
from minilink.core.facades.animation import LiveAnimation
from minilink.core.system import DynamicSystem, System
from minilink.core.wiring import WiredDiagramMixin, check_diagram_params

###############################################################################
# Public API
###############################################################################


class StepDiagramSystem(WiredDiagramMixin, LiveAnimation, StepSystem):
    """
    A discrete-time diagram composed of :class:`StepSystem` and static blocks.

    The diagram state stacks subsystem states in insertion order,

        x_{k+1} = step(x_k, u_k, k),

    where each local input is gathered from connected output ports, boundary
    inputs, or port nominal values. The third gather slot is step index ``k``
    (``int``), not simulation time.

    :meth:`compile` produces a :class:`~minilink.core.compile.evaluators.discrete.StepEvaluator`
    for fast :meth:`~minilink.core.facades.simulation.StepSimulation.compute_rollout`.
    """

    def __init__(self):
        # The registry first: the params setter reads it while System.__init__ runs
        self.subsystems = {}
        self.connections = {}

        # The held outputs of a block slower than the base tick, (path, port) →
        # their slice of the stacked state: none on a tick diagram
        self.hold_index = {}
        self.hold_dim = 0
        self.hold_x0 = np.zeros(0)

        # The System shell alone: a step diagram may hold no state yet (StepSystem
        # requires n ≥ 1), and its ports are the ones it exposes
        System.__init__(self, 0)

        # Wiring tables and the stacked-state layout
        self.init_wiring()

    def add_subsystem(self, sys, sys_id=None):
        """Add a step or static subsystem under a unique id, and return the id.

        ``sys_id=None`` takes the operators' default, as on a flow diagram. A
        :class:`DynamicSystem` with states has no ``step`` to stack, so it is
        refused here rather than left frozen by :meth:`step`.
        """
        sys_id = self.new_subsystem_id(sys, sys_id)
        self.require_subsystem(sys, sys_id)

        return super().add_subsystem(sys, sys_id)

    def step(self, x, u, k=0, params=None):
        """
        Stacked discrete update ``x_{k+1} = [step_1(...); step_2(...); ...]``.

        Interpreted reference; :meth:`compile` produces the fast equivalent.
        """
        check_diagram_params(params, self.subsystems)

        xp = array_module(x, u)

        n = self.n

        x_k = xp.asarray(x, dtype=float).reshape(n)

        x_next_pieces = []
        for sys_id, subsystem in self.subsystems.items():
            # A static block has no step to stack, and no slot in x
            if not isinstance(subsystem, StepSystem):
                continue

            # x_i, u_i and p_i of block i, gathered through the wiring
            local_x = self.get_local_state(x_k, sys_id)
            local_u = self.get_local_input(x, u, k, sys_id, params=params)
            local_params = self.subsystem_params(params, sys_id)

            # x_{i,k+1} = step_i(x_i, u_i, k; p_i), on block i's slots
            start, end = self.state_index[sys_id]
            x_next_i = subsystem.step(local_x, local_u, k, local_params)
            x_next_pieces.append(xp.asarray(x_next_i, dtype=float).reshape(end - start))

        # x_{k+1} = [step_1(x_1, u_1, k); step_2(x_2, u_2, k); …], one block per step subsystem
        if not x_next_pieces:
            x_next = xp.zeros(0)
        else:
            x_next = xp.concatenate(x_next_pieces)

        return x_next

    def compile(self, *, backend="numpy", verbose=False):
        """
        Compile the step diagram into a stateless step evaluator.

        Parameters
        ----------
        backend : str
            ``'numpy'`` (default) or ``'jax'``.
        verbose : bool
            If ``True``, print timed compilation steps.

        Returns
        -------
        StepEvaluator
        """
        # Lazy import: a cycle, the compiler reads StepDiagramSystem from here
        from minilink.core.compile.compiler import compile

        return compile(self, backend=backend, verbose=verbose)

    def __mod__(self, dt: float):
        """
        This diagram on a clock of period ``dt``: each block clocked with its own face, the wiring kept.

        A sampled diagram of the same blocks and wiring, each block ``% dt``: a
        static block reads seconds, a tick law its own count, a box inside is
        clocked block by block. The blocks are the same (a clocked block is a
        view of its source), so their numbers and starts are shared.
        """
        # Lazy import: a cycle, the sampled diagram builds on this module
        from minilink.core.discrete.sampled_diagram import diagram_on_clock

        return diagram_on_clock(self, dt)

    ###########################################################################
    # Internal machinery
    ###########################################################################

    def require_subsystem(self, sys, sys_id):
        """Refuse a continuous block with states, and a block on a clock (a tick diagram has none)."""
        require_step_subsystem(sys, sys_id)
        require_no_clock(sys, sys_id)


###############################################################################
# Internal machinery
###############################################################################


def require_no_clock(sys, sys_id):
    """Refuse a block on a clock: its loop is a :class:`SampledDiagramSystem`."""
    if isinstance(sys, StepSystem) and sys.sample_period is not None:
        raise TypeError(
            f"{sys.name} {sys_id!r} is on a clock of {sys.sample_period:g} s: a diagram "
            "with a clocked block is a SampledDiagramSystem (compose it with >>, + "
            "or @, or build a SampledDiagramSystem)"
        )


def require_step_subsystem(sys, sys_id):
    """Refuse a :class:`DynamicSystem` with states: it has no ``step`` to stack."""
    if isinstance(sys, DynamicSystem) and sys.n > 0:
        raise TypeError(
            f"{type(sys).__name__} {sys_id!r} has continuous states and cannot "
            "join a StepDiagramSystem: keep it in a DiagramSystem and close the "
            "sampled loop with block % dt @ plant, or step it with "
            "discretize(plant, dt)"
        )
