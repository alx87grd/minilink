"""The compiler: a system turned into its evaluator, a diagram through its execution plan."""

from __future__ import annotations

import time
import warnings

import numpy as np

from minilink.core.backends import (
    BACKEND_AUTO,
    BACKEND_JAX,
    BACKEND_NUMPY,
    jax_installed,
    normalize_backend,
    require_jax_numpy,
)
from minilink.core.compile.evaluators.base import NotTraceableError
from minilink.core.compile.evaluators.discrete import (
    StepDiagramEvaluator,
    StepEvaluator,
)
from minilink.core.compile.evaluators.flow import (
    DiagramEvaluator,
    DynamicEvaluator,
    StaticEvaluator,
)
from minilink.core.compile.plan import (
    build_step_execution_plan,
    execution_plan_from_order,
)
from minilink.core.diagram import DiagramSystem
from minilink.core.discrete.sampled_diagram import SampledDiagramSystem
from minilink.core.discrete.sampled_system import NativeSampledSystem
from minilink.core.discrete.step_diagram import StepDiagramSystem
from minilink.core.discrete.step_system import StepSystem
from minilink.core.system import DynamicSystem
from minilink.core.topology import evaluation_order_of
from minilink.core.wiring import iter_subsystems

# How far the compile probe moves an input an output does not declare
DEPENDENCY_PROBE = 0.5


###############################################################################
# Public API
###############################################################################


def compile(
    system, *, backend=BACKEND_NUMPY, verbose=False, substeps=None, solver=None
):
    """Compile a system into its evaluator.

    Returns one class per kind of system. A continuous one gives a
    :class:`FlowEvaluator`: a :class:`DynamicEvaluator` for a
    :class:`DynamicSystem`, a :class:`DiagramEvaluator` for a flow diagram, a
    :class:`StaticEvaluator` for a static ``System`` (``n=0``, its outputs
    alone). A discrete one gives a :class:`StepEvaluator`: itself for a
    :class:`StepSystem`, a :class:`StepDiagramEvaluator` for a tick diagram or
    a sampled diagram, whose nested boxes the plan inlines into one flat
    schedule on the base clock.

    Parameters
    ----------
    system : System or DiagramSystem
        The system to compile.
    backend : str
        ``'numpy'`` or ``'jax'``.
    verbose : bool
        If ``True``, print timed compilation steps.
    substeps, solver : int and str, optional
        A sampled diagram's plant integration inside each base period:
        ``substeps`` steps of ``solver`` (``None``: the automatic step).

    Examples
    --------
    >>> from minilink.core.compile.compiler import compile
    >>> evaluator = compile(diagram)
    >>> dx = evaluator.f(x, u, t)

    Notes
    -----
    A diagram's plan carries a deep copy of every block's ``params``, taken
    here, so ``params=None`` reads the parameters as compiled on both backends;
    an edit after compile needs a recompile or an explicit ``params``. Only the
    ``params`` dicts are copied: it does **not** make user ``f`` / port
    ``compute`` implementations pure if they still read or mutate other
    instance state; see :class:`minilink.core.system.System`.
    """
    t_total = time.perf_counter()

    # The plant knobs belong to a sampled diagram's plan alone
    sampled = isinstance(system, SampledDiagramSystem)
    if not sampled and (substeps is not None or solver is not None):
        raise TypeError(
            f"substeps= and solver= set a sampled diagram's plant integration; "
            f"{type(system).__name__} takes neither"
        )

    # A diagram's plan, its blocks checked; a leaf's own hooks
    key = normalize_backend(backend)
    if isinstance(system, (DiagramSystem, StepDiagramSystem)):
        plan = plan_of(system, verbose, substeps=substeps, solver=solver)
    else:
        plan = None
        validate_equation_shapes(system)
    if key != BACKEND_NUMPY:
        require_jax_numpy()

    # One evaluator class per kind of system, on either backend (its JAX trace check inside)
    if isinstance(system, StepDiagramSystem):
        evaluator = StepDiagramEvaluator(system, plan, backend=key, verbose=verbose)
    elif isinstance(system, StepSystem):
        evaluator = StepEvaluator(system, backend=key, verbose=verbose)
    elif isinstance(system, DiagramSystem):
        evaluator = DiagramEvaluator(system, plan, backend=key, verbose=verbose)
    elif isinstance(system, DynamicSystem):
        evaluator = DynamicEvaluator(system, backend=key, verbose=verbose)
    elif system.n == 0:
        evaluator = StaticEvaluator(system, backend=key, verbose=verbose)
    else:
        raise TypeError(
            f"Cannot compile {type(system).__name__} with n={system.n}; "
            "subclass DynamicSystem and implement f(), or StepSystem for discrete evolution."
        )

    if verbose:
        print(f"[compile] Done.  ({time.perf_counter() - t_total:.3f}s total)")

    return evaluator


def compile_auto(system, verbose=False):
    """Compile with JAX when it is installed and ``system`` traces, else with NumPy.

    Returns ``(backend, evaluator)``; the policy is :func:`build_on_auto`'s.
    """
    return build_on_auto(
        lambda backend: compile(system, backend=backend, verbose=verbose)
    )


def build_on_auto(build, backend=BACKEND_AUTO):
    """``(backend, build(backend))``: a named backend as requested; ``"auto"`` JAX when it imports and the build traces, else NumPy.

    Only two verdicts fall back to NumPy: JAX cannot be imported, or a block is
    not JAX-traceable (:class:`NotTraceableError`); any other error from the
    JAX build surfaces. Every automatic backend (``compile_auto``, the
    simulators' ``backend="auto"``) reads this one rule.
    """
    # A named backend compiles as requested
    if backend != BACKEND_AUTO:
        return backend, build(backend)

    # JAX first; NumPy when JAX is on disk but does not import (blocked, a broken
    # install) or a block does not trace
    if jax_installed():
        try:
            return BACKEND_JAX, build(BACKEND_JAX)
        except (ImportError, NotTraceableError):
            pass

    return BACKEND_NUMPY, build(BACKEND_NUMPY)


def plan_of(diagram, verbose=False, *, substeps=None, solver=None):
    """
    The execution plan of a diagram, its blocks checked: a flow diagram's, a tick diagram's, a sampled diagram's.

    Each block's hooks are probed for their shapes (:func:`validate_equation_shapes`)
    and the ports ordered, an algebraic loop refused; a sampled diagram's
    nested boxes are inlined into one flat schedule on its base clock, its
    plant integrated in ``substeps`` steps of ``solver`` per period.
    """
    if isinstance(diagram, SampledDiagramSystem):
        for path, subsystem in iter_subsystems(diagram):
            validate_equation_shapes(
                subsystem, label=f"{subsystem.name} ({'/'.join(path)})"
            )
        warn_wide_holds(diagram)
        return build_step_execution_plan(diagram, substeps=substeps, solver=solver)

    # A flow diagram holds no step block, a tick diagram no continuous one
    flow = isinstance(diagram, DiagramSystem)
    for sys_id, subsystem in diagram.subsystems.items():
        if flow and isinstance(subsystem, StepSystem):
            raise TypeError(
                f"StepSystem leaf '{sys_id}' cannot be compiled inside a flow "
                "DiagramSystem; use StepDiagramSystem."
            )
        if not flow and isinstance(subsystem, DynamicSystem):
            raise TypeError(
                f"DynamicSystem leaf '{sys_id}' cannot be compiled inside a step "
                "diagram; use DiagramSystem for continuous subsystems."
            )
        validate_equation_shapes(subsystem, label=f"{subsystem.name} ({sys_id})")
    if flow:
        warn_shared_seeds(diagram)

    # Algebraic loop detection
    if verbose:
        t0 = time.perf_counter()
        print("[compile] Checking for algebraic loops...", end="", flush=True)

    port_execution_order = evaluation_order_of(diagram)

    if verbose:
        print(f"  ({time.perf_counter() - t0:.3f}s)")

    # The execution plan
    if verbose:
        t0 = time.perf_counter()
        n_ports = len(port_execution_order)
        stateful = DynamicSystem if flow else StepSystem
        n_states = sum(
            1 for s in diagram.subsystems.values() if isinstance(s, stateful)
        )
        what = "execution plan" if flow else "step execution plan"
        states = "states" if flow else "step states"
        print(
            f"[compile] Building {what} ({n_ports} ports, {n_states} {states})...",
            end="",
            flush=True,
        )

    if flow:
        plan = execution_plan_from_order(diagram, port_execution_order)
    else:
        plan = build_step_execution_plan(diagram, port_execution_order)

    if verbose:
        print(f"  ({time.perf_counter() - t0:.3f}s)")

    return plan


def validate_equation_shapes(system, label=None):
    """Probe the textbook hooks once and check their declared shapes.

    ``f`` (continuous leaves), ``step`` (discrete leaves), and the standard
    output ports created by the constructor (``y`` -> ``h``, ``x`` -> state)
    are evaluated at ``(x0, u_nominal, t=0)``; a wrong-length result raises
    ``ValueError`` naming the block, the hook, and both shapes. Every output
    port's function, the custom ones included, is probed for an input it
    reads but does not declare (:func:`require_declared_inputs`): only a port
    with an undeclared input is evaluated, once and once per such input (an
    MPC's solve declares every input it reads, so it is never run here). A
    native sampled law's update is not probed.
    """

    if isinstance(system, (DiagramSystem, StepDiagramSystem)):
        return
    name = label or getattr(system, "name", type(system).__name__)
    n = int(system.n)
    x0 = np.asarray(system.x0, dtype=float).reshape(-1)
    if x0.shape != (n,):
        raise ValueError(
            f"x0 of '{name}' has shape {x0.shape}; expected ({n},) for n={n}"
        )
    u0 = np.asarray(system.u_nominal, dtype=float).reshape(-1)

    if isinstance(system, DynamicSystem) and n > 0:
        require_shape(system.f(x0, u0, 0.0), (n,), f"f() of '{name}'", f"for n={n}")
    elif isinstance(system, StepSystem) and not isinstance(system, NativeSampledSystem):
        require_shape(system.step(x0, u0, 0), (n,), f"step() of '{name}'", f"for n={n}")

    for port_id, port in system.outputs.items():
        function = port.compute
        own = getattr(function, "__self__", None) is system
        hook = getattr(function, "__name__", "") if own else ""

        # The standard hooks: their shape, then their dependencies
        if hook in ("h", "compute_state"):
            y0 = function(x0, u0, 0.0)
            require_shape(
                y0,
                (port.dim,),
                f"{hook}() of '{name}'",
                f"for output port '{port_id}'",
            )
            if hook == "h":
                require_declared_inputs(system, name, port_id, x0, u0, y0)
            continue

        # Any other port: its dependencies, evaluated only with an undeclared input
        if not undeclared_inputs(system, port):
            continue
        try:
            y0 = function(x0, u0, 0.0)
        except Exception:
            continue
        require_declared_inputs(system, name, port_id, x0, u0, y0)


###############################################################################
# Internal machinery
###############################################################################


def require_shape(value, expected, what, context):
    """Refuse a hook's result whose shape is not the declared one (a bare scalar passes for ``(1,)``)."""
    shape = np.shape(value)
    if shape == expected or (shape == () and expected == (1,)):
        return
    raise ValueError(f"{what} returned shape {shape}; expected {expected} {context}")


def require_declared_inputs(system, name, port_id, x0, u0, y0):
    """Refuse an output ``y = h(x, u, t)`` that moves with an input its dependencies do not declare.

    The undeclared input is a hidden feedthrough: the diagram orders the blocks
    without it, so the output would read the input's previous value or none.
    Each undeclared input is moved by :data:`DEPENDENCY_PROBE` at ``(x0, u0, 0)``
    and ``h`` evaluated once more; a hook that raises there is not judged.
    """
    port = system.outputs[port_id]
    if port.dependencies == "all":
        return
    y0 = np.asarray(y0, dtype=float)

    for input_id, rows in input_rows(system).items():
        if input_id in port.dependencies:
            continue
        u_moved = u0.copy()
        u_moved[rows] += DEPENDENCY_PROBE
        try:
            y_moved = np.asarray(port.compute(x0, u_moved, 0.0), dtype=float)
        except Exception:
            continue
        if not np.allclose(y_moved, y0, rtol=1e-12, atol=1e-12, equal_nan=True):
            raise ValueError(
                f"output '{port_id}' of '{name}' moves with input '{input_id}', "
                f"which its dependencies {tuple(port.dependencies)} do not declare; "
                f"add '{input_id}' to them (y_dependencies= in the constructor, or "
                'dependencies= in add_output_port), or declare "all"'
            )


def undeclared_inputs(system, port) -> list:
    """The input ports ``port`` does not declare among its dependencies (none for ``"all"``)."""
    if port.dependencies == "all":
        return []

    return [input_id for input_id in system.inputs if input_id not in port.dependencies]


def input_rows(system):
    """Each input port's rows in the stacked input vector ``u``, in port order."""
    rows = {}
    start = 0
    for input_id, port in system.inputs.items():
        rows[input_id] = slice(start, start + int(port.dim))
        start += int(port.dim)

    return rows


# A held output wider than this is announced: it is a state of the loop, carried and
# recorded at every sample
WIDE_HOLD = 1000


def warn_wide_holds(diagram):
    """Warn when a sampled loop holds an output of more than ``WIDE_HOLD`` numbers: a block on a clock slower than the loop's base tick keeps each output as state."""
    boxes = [((), diagram), *iter_subsystems(diagram)]
    for box_path, box in boxes:
        if not isinstance(box, SampledDiagramSystem):
            continue
        for (path, port_id), (start, stop) in box.hold_index.items():
            if stop - start > WIDE_HOLD:
                block = "/".join((*box_path, *path))
                warnings.warn(
                    f"the loop holds the output {port_id!r} of {block!r} "
                    f"({stop - start} numbers) as state, the block's clock being "
                    "slower than the loop's base tick: a simulation carries and records it "
                    "at every sample. A static block needs no clock of its own (it "
                    "is read at its reader's ticks); otherwise record fewer signals "
                    "(record=[...])",
                    stacklevel=2,
                )


def warn_shared_seeds(diagram):
    """Warn when two random blocks hold one seed: they would draw the same signal."""
    subsystems_by_seed = {}
    for path, subsystem in iter_subsystems(diagram):
        seed = subsystem.params.get("seed") if subsystem.is_random else None
        if seed is not None:
            subsystems_by_seed.setdefault(int(seed), []).append(".".join(path))
    for seed, ids in subsystems_by_seed.items():
        if len(ids) > 1:
            warnings.warn(
                f"random blocks {', '.join(ids)} share seed {seed} and draw the same "
                "signal; give each its own seed, or realize the diagram under one key",
                stacklevel=2,
            )
