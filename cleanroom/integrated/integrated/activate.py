"""Bind minilink's spine modules to the integrated prototype, so a script runs on it unchanged.

``install()`` puts a finder first on ``sys.meta_path``: an import of a module named in
``ALIASES`` returns the integrated module instead. Every other minilink module (the catalog
plants, the laws, the blocks, the math objects, graphics, the planners) is today's,
borrowed, and is built on the integrated base classes because the names it imports resolve
here. ``PATCHES`` replaces a few functions inside borrowed modules where a round-2 pick
changes what they do. BORROWED.md lists both, with the agent stage that is to replace them.

Use it before the first minilink import:

    import integrated.activate
    integrated.activate.install()
    import minilink  # the spine is the prototype's
"""

import importlib
import importlib.abc
import importlib.util
import sys

import numpy as np

# (today's module, name) -> (integrated module, name): a public name replaced inside a module that
# stays borrowed, wherever a loaded minilink module binds it
NAMES = {
    ("minilink.planning.dynamic_programming.dp", "DynamicProgrammingPlanner"):
        ("integrated.planning.value_iteration", "DynamicProgrammingPlanner"),
    ("minilink.planning.dynamic_programming.discretizer", "StateSpaceGrid"):
        ("integrated.planning.value_iteration", "StateSpaceGrid"),
    ("minilink.planning.dynamic_programming.lqr", "LQRPlanner"):
        ("integrated.planning.lqr_planner", "LQRPlanner"),
    ("minilink.planning.search.rrt", "RRTPlanner"): ("integrated.planning.rrt", "RRTPlanner"),
    ("minilink.planning.search.extenders", "KinodynamicExtender"):
        ("integrated.planning.rrt", "KinodynamicExtender"),
    ("minilink.planning.trajectory_optimization.path_integral", "MPPIPlanner"):
        ("integrated.planning.path_integral", "MPPIPlanner"),
    ("minilink.planning.trajectory_optimization.planner", "TrajectoryOptimizationPlanner"):
        ("integrated.planning.trajopt", "TrajectoryOptimizationPlanner"),
    ("minilink.optimization.optimizer", "Optimizer"): ("integrated.optimization.program", "Optimizer"),
    ("minilink.optimization.mathematical_program", "MathematicalProgram"):
        ("integrated.optimization.program", "MathematicalProgram"),
    ("minilink.optimization.mathematical_program", "OptimizationResult"):
        ("integrated.optimization.program", "OptimizationResult"),
    ("minilink.control.siso", "PI"): ("integrated.control.laws", "PI"),
    ("minilink.control.siso", "PD"): ("integrated.control.laws", "PD"),
    ("minilink.control.siso", "PID"): ("integrated.control.laws", "PID"),
    ("minilink.control.state", "TrajectoryFeedback"): ("integrated.control.feedback", "TrajectoryFeedback"),
    ("minilink.control.state", "TimeVaryingFeedback"): ("integrated.control.feedback", "TrajectoryFeedback"),
    ("minilink.control.design", "lqr_finite_horizon"): ("integrated.control.feedback", "lqr_finite_horizon"),
    ("minilink.control.design", "lqr_trajectory"): ("integrated.control.feedback", "lqr_trajectory"),
}

# Today's module -> the integrated module that replaces it
ALIASES = {
    "minilink.core.system": "integrated.core.system",
    "minilink.core.diagram": "integrated.core.diagram",
    "minilink.core.discrete.step_system": "integrated.core.system",
    "minilink.core.discrete.step_diagram": "integrated.core.diagram",
    "minilink.core.discrete.sampled_system": "integrated.core.discrete",
    "minilink.core.discrete.sampled_diagram": "integrated.core.discrete",
    "minilink.core.compile.compiler": "integrated.core.compiler",
    "minilink.dynamics.abstraction.state_space": "integrated.core.linear",
    "minilink.analysis.discretization": "integrated.core.discrete",
    "minilink.simulation.simulator": "integrated.simulation.simulator",
    "minilink.simulation.realtime.simulator": "integrated.simulation.realtime",
    "minilink.planning.evaluator": "integrated.judge",
    # Stage C2: the planners, trajectory optimization and control
    "minilink.planning.trajectory_optimization.mpc.viz": "integrated.planning.mpc_viz",
}

###############################################################################
# Public API
###############################################################################


def install():
    """The finder first on the import path, then the patches in the borrowed modules."""
    if any(isinstance(finder, AliasFinder) for finder in sys.meta_path):
        return
    loaded = [name for name in ALIASES if name in sys.modules]
    if loaded:
        raise RuntimeError(f"install() must run before minilink is imported; already loaded: {loaded}")
    sys.meta_path.insert(0, AliasFinder())
    for module, name, replacement in PATCHES:
        owner = importlib.import_module(module)
        *path, name = name.split(".")
        for part in path:
            owner = getattr(owner, part)
        setattr(owner, name, replacement())
    for (module, name), (integrated_module, integrated_name) in NAMES.items():
        swap(getattr(importlib.import_module(module), name),
             getattr(importlib.import_module(integrated_module), integrated_name))
    install_graphics()


def swap(today, replacement):
    """Every loaded minilink module's binding of ``today`` (by identity) now names ``replacement``."""
    for module_name, module in list(sys.modules.items()):
        if module is None or not module_name.startswith("minilink"):
            continue
        for attribute, value in list(vars(module).items()):
            if value is today:
                setattr(module, attribute, replacement)


# Stage C3: (today's owner module, class or None, name) -> the integrated verb in graphics/verbs.py
GRAPHICS = {
    ("minilink.core.facades.plotting", "SystemPlotting", "plot_trajectory"): "plot_trajectory",
    ("minilink.core.facades.plotting", "SystemPlotting", "plot_diagram"): "plot_diagram",
    ("minilink.core.facades.plotting", "DynamicPlotting", "plot_phase_plane"): "plot_phase_plane",
    ("minilink.core.facades.plotting", "LinearPlotting", "plot_bode"): "plot_bode",
    ("minilink.core.facades.plotting", "LinearPlotting", "plot_pzmap"): "plot_pzmap",
    ("minilink.core.facades.plotting", "LinearPlotting", "plot_root_locus"): "plot_root_locus",
    ("minilink.core.facades.plotting", "LinearPlotting", "plot_step_response"): "plot_step_response",
    ("minilink.core.facades.animation", "SystemAnimation", "animate"): "animate",
    ("minilink.core.facades.animation", "SystemAnimation", "render"): "render",
    ("minilink.core.facades.animation", "DynamicAnimation", "animate_modal"): "animate_modal",
    ("minilink.planning.dynamic_programming.plotting", None, "plot_cost_to_go"): "plot_grid_cost_to_go",
    ("minilink.planning.dynamic_programming.plotting", None, "plot_control_law"): "plot_grid_control_law",
}


def install_graphics():
    """The drawing verbs of the integrated graphics put where today's are; today's kept for the borrowed renderers."""
    from integrated.graphics import verbs

    for (module_name, owner_name, name), verb in GRAPHICS.items():
        owner = importlib.import_module(module_name)
        if owner_name is not None:
            owner = getattr(owner, owner_name)
        verbs.TODAY[verb] = getattr(owner, name)
        method = getattr(verbs, verb)
        setattr(owner, name, method)
        if owner_name is None:
            swap(verbs.TODAY[verb], method)


class AliasFinder(importlib.abc.MetaPathFinder, importlib.abc.Loader):
    """An import of a name in ``ALIASES`` returns the integrated module."""

    def find_spec(self, fullname, path, target=None):
        if fullname in ALIASES:
            return importlib.util.spec_from_loader(fullname, self)
        return None

    def create_module(self, spec):
        return importlib.import_module(ALIASES[spec.name])

    def exec_module(self, module):
        pass


###############################################################################
# Internal machinery: the patches
###############################################################################


def plant_on_no_clock():
    """A continuous plant in a sampled loop is left as it is: the compile integrates it inside each tick."""

    def on_the_loop_clock(blocks, plant):
        return plant

    return on_the_loop_clock


def jacobian_on_the_compile():
    """Every derivative of the analysis verbs from the one compile's ``jacobian``."""
    from integrated.core.compile import compile_system
    from minilink.analysis.derivatives import operating_point

    def jacobian(sys, of, wrt, x_bar=None, u_bar=None, t=0.0, params=None, *, method="auto", eps=None):
        x_bar, u_bar, params = operating_point(sys, x_bar, u_bar, params)
        if eps is not None and method == "auto":
            method = "fd"
        eps = 1e-6 if eps is None else eps
        backend = "numpy" if method == "fd" else "jax"
        try:
            compiled = compile_system(sys, backend=backend)
            return compiled.jacobian(of, wrt, x_bar, u_bar, t, params, eps=eps)
        except Exception:
            if method != "auto":
                raise
            return compile_system(sys, backend="numpy").jacobian(of, wrt, x_bar, u_bar, t, params, eps=eps)

    return jacobian


def linearize_with_given_eps():
    """``linearize``: a given ``eps`` means central differences of that step (round 2, the ``eps`` defect, pick (b))."""
    from minilink.analysis import linearization

    today = linearization.linearize

    def linearize(sys, x_bar=None, u_bar=None, t=0.0, params=None, *, of=None, wrt=None, method="auto",
                  eps=None):
        if eps is not None and method == "auto":
            method = "fd"
        return today(sys, x_bar, u_bar, t, params, of=of, wrt=wrt, method=method, eps=eps)

    for module_name in EPS_DEFAULTS:
        module = importlib.import_module(module_name)
        for value in vars(module).values():
            defaults = getattr(value, "__kwdefaults__", None)
            if getattr(value, "__module__", None) == module_name and defaults and defaults.get("eps") == 1e-6:
                defaults["eps"] = None
    return linearize


# The borrowed analysis and design verbs whose eps default becomes None: a given eps means
# finite differences, an omitted one the exact derivative where JAX traces
EPS_DEFAULTS = (
    "minilink.analysis.linearization",
    "minilink.analysis.modal",
    "minilink.analysis.structural",
    "minilink.control.design",
    "minilink.estimation.design",
    "minilink.planning.dynamic_programming.lqr",
)


def measurement_from_the_state():
    """A controller that reads ``x`` closes on the plant's state, whatever its output ports."""

    def check_measurement(controller, plant, measurement, controller_id, plant_id):
        dim = controller.inputs[measurement].dim
        if measurement == "x" and "x" not in plant.outputs:
            served = plant.n
        elif measurement in plant.outputs:
            served = plant.outputs[measurement].dim
        else:
            raise ValueError(f"Cannot wire closed-loop feedback: plant {plant.name!r} ({plant_id}) has no "
                             f"{measurement!r} output port; declare it, or wire the loop with DiagramSystem.connect")
        if served != dim:
            raise ValueError(f"Cannot wire closed-loop feedback: {controller_id} declares measurement "
                             f"{measurement!r} dim {dim}, but {plant_id} serves {served}")

    return check_measurement


def feedthrough_through_states():
    """The boundary inputs that reach an output by feedthrough; a state (``x``) breaks the path."""

    def feedthrough_inputs(diagram, sys_id, port_id):
        reached, visited, stack = set(), set(), [(sys_id, port_id)]
        while stack:
            node = stack.pop()
            if node in visited:
                continue
            visited.add(node)
            source_id, source_port = node
            sub = diagram.subsystems[source_id]
            if source_port not in sub.outputs:
                continue
            deps = sub.outputs[source_port].dependencies
            for in_port in sub.inputs if deps == "all" else deps:
                source = diagram.connections[source_id].get(in_port)
                if source is None:
                    continue
                if source[0] == "input":
                    reached.add(source[1])
                else:
                    stack.append(source)
        return tuple(input_id for input_id in diagram.inputs if input_id in reached)

    return feedthrough_inputs


def loop_algebra():
    """The diagram class operands compose into: a clocked operand makes the sampled loop, the plant integrated in its ticks."""
    from integrated.core.diagram import (
        DiagramSystem,
        SampledDiagramSystem,
        StepDiagramSystem,
    )
    from minilink.core.assembly import kind_of

    def algebra_of(*operands):
        kinds = {kind_of(op) for op in operands}
        if "clocked" in kinds:
            return SampledDiagramSystem
        if "tick" in kinds and "continuous" in kinds:
            raise TypeError("a continuous system with states and a tick law do not compose: put the law on a "
                            "clock, (law % dt) @ plant")
        if "tick" in kinds:
            return StepDiagramSystem
        return DiagramSystem

    return algebra_of


def edge_rollout_by_keywords():
    """The search extender's edge: one fixed-time rollout on the one compile's keyword ``rollout``."""
    from minilink.planning.search.edge import Edge

    def rollout(self, evaluator, from_state, u, params=None):
        inputs = np.tile(u, (self.n_steps, 1))
        states, _, _ = evaluator.rollout(from_state, inputs, n_steps=self.n_steps, dt=self.dt, params=params)
        times = np.arange(self.n_steps + 1) * self.dt
        return Edge(states=np.asarray(states, dtype=float), inputs=inputs, times=times, cost=self.horizon)

    return rollout


# (borrowed module, function or Class.method, the integrated replacement's factory)
PATCHES = [
    ("minilink.core.closed_loop", "on_the_loop_clock", plant_on_no_clock),
    ("minilink.core.closed_loop", "check_measurement", measurement_from_the_state),
    ("minilink.core.wiring", "feedthrough_inputs", feedthrough_through_states),
    ("minilink.core.assembly", "algebra_of", loop_algebra),
    ("minilink.core.closed_loop", "algebra_of", loop_algebra),
    ("minilink.core.operators", "algebra_of", loop_algebra),
    ("minilink.analysis.derivatives", "jacobian", jacobian_on_the_compile),
    ("minilink.analysis.linearization", "jacobian", jacobian_on_the_compile),
    ("minilink.analysis.linearization", "linearize", linearize_with_given_eps),
    ("minilink.planning.search.extenders", "KinodynamicExtender.rollout", edge_rollout_by_keywords),
]
