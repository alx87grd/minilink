"""The spelling of the public surface (RULES 2.7): the arguments passed by position, the keywords and the named values."""

import importlib
import inspect

import pytest


def owner_of(path):
    """The module or class a dotted path's last name would sit on: the longest importable module, then attributes."""
    parts = path.split(".")[:-1]
    for split in range(len(parts), 0, -1):
        try:
            owner = importlib.import_module(".".join(parts[:split]))
        except ImportError:
            continue
        for name in parts[split:]:
            owner = getattr(owner, name)
        return owner
    raise ImportError(path)


# The model's order, (x, u, t; p) or the subset read (CONSTITUTION, one signature): a method's
# leading parameters, at its full path
ONE_SIGNATURE = {
    "minilink.planning.environment.RolloutEnvironment.step": ("x", "u", "t", "key"),
    "minilink.planning.dynamic_programming.lookup_policy.LookupPolicy.action": (
        "x",
        "t",
        "params",
    ),
    "minilink.control.neural.NeuralPolicy.action": ("x", "t", "params"),
}


@pytest.mark.parametrize("path", sorted(ONE_SIGNATURE))
def test_a_method_takes_the_model_order(path):
    method = getattr(owner_of(path), path.rsplit(".", 1)[-1])
    leading = tuple(inspect.signature(method).parameters)[
        1 : 1 + len(ONE_SIGNATURE[path])
    ]
    assert leading == ONE_SIGNATURE[path], f"{path} takes {leading}"


# The leading parameters a caller may pass by position, at the function's full path: every
# other one is keyword-only
LEADING_POSITIONALS = {
    "minilink.planning.problems.PlanningProblem.__init__": ("sys",),
    "minilink.core.facades.simulation.SystemSimulation.compile": (),
    "minilink.core.diagram.DiagramSystem.compile": (),
    "minilink.core.discrete.step_diagram.StepDiagramSystem.compile": (),
    "minilink.core.discrete.sampled_diagram.SampledDiagramSystem.compile": (),
    "minilink.core.compile.compiler.compile": ("system",),
    "minilink.core.facades.animation.SystemAnimation.animate": ("traj",),
    "minilink.core.facades.animation.SystemAnimation.render": ("x", "u", "t"),
    "minilink.blocks.neural.MLP.__init__": ("input_dim", "output_dim"),
    "minilink.interfaces.gymnasium.Sys2Gym.__init__": ("sys", "cost"),
    "minilink.core.discrete.sampled_system.NativeSampledSystem.__init__": (
        "state_dim",
    ),
    "minilink.planning.problems.PlanningProblem.evaluate": ("controller", "dt"),
    "minilink.planning.problems.PlanningProblem.compile": ("controller", "dt"),
    # The impedance laws take the PID family's signature: the gains first, dim a keyword
    "minilink.control.impedance.Impedance.__init__": ("Kp", "Kd"),
    "minilink.control.impedance.IntegralImpedance.__init__": ("Kp", "Ki", "Kd"),
    "minilink.control.siso.PID.__init__": ("Kp", "Ki", "Kd", "tau"),
    # The observer runs a linear model, StateObserver(LTISystem(A, B, C, D), L) the matrix form
    "minilink.estimation.observer.StateObserver.__init__": ("model", "L"),
    # The step reads its final level first: Step() is the unit step at t = 1 s
    "minilink.blocks.sources.Step.__init__": (
        "final_value",
        "initial_value",
        "step_time",
    ),
}


@pytest.mark.parametrize("path", sorted(LEADING_POSITIONALS))
def test_only_the_leading_parameters_are_positional(path):
    if ".interfaces.gymnasium." in path:
        pytest.importorskip("gymnasium")
    function = getattr(owner_of(path), path.rsplit(".", 1)[-1])
    positional = tuple(
        name
        for name, parameter in inspect.signature(function).parameters.items()
        if name != "self"
        and parameter.kind
        in (parameter.POSITIONAL_ONLY, parameter.POSITIONAL_OR_KEYWORD)
    )
    assert positional == LEADING_POSITIONALS[path], f"{path} takes {positional}"


def test_the_running_cost_signals_are_dJ_and_J():
    """A trajectory's cost signals are dJ (the rate) and J (the running J), never cost_rate / cost."""
    import numpy as np

    from minilink import Pendulum, QuadraticCost
    from minilink.core.trajectory import Trajectory
    from minilink.graphical.signals.time_signals import _COST_SIGNAL_LABELS
    from minilink.planning import PlanningProblem

    plant = Pendulum()
    cost = QuadraticCost.from_system(plant)
    t = np.linspace(0.0, 1.0, 3)
    traj = Trajectory(t=t, x=np.zeros((2, 3)), u=np.zeros((1, 3))).with_cost(cost)
    step = PlanningProblem(plant, cost=cost, horizon=0.2).discretize(0.1)
    walk = step.rollout(lambda x, t: np.zeros(1))
    for signals in (traj.signals, walk.signals):
        assert "J" in signals and "cost" not in signals and "cost_rate" not in signals
    assert "dJ" in traj.signals
    assert _COST_SIGNAL_LABELS == {"dJ": "dJ/dt", "J": "J"}


def test_a_solve_status_reports_its_scalar_as_J():
    """A solve's scalar is J, never cost (the cost is the object)."""
    from minilink.planning.trajectory_optimization.mpc.predictive import (
        STANDARD_STATUS,
    )

    assert "J" in STANDARD_STATUS and "cost" not in STANDARD_STATUS


# One hold vocabulary on the three tools that read samples between their times: the
# step model's rollout, the noise sources and the replay of a trajectory say "zoh" / "linear"
OTHER_HOLDS = {"foh": "linear", "previous": "zoh"}


@pytest.mark.parametrize("word", sorted(OTHER_HOLDS))
def test_a_hold_is_zoh_or_linear(word):
    from minilink import Pendulum
    from minilink.blocks import TrajectorySource

    evaluator = Pendulum().compile(backend="numpy")
    for refused in (
        lambda: evaluator.rollout([0.0, 0.0], [[0.0], [0.0]], 0.0, 0.1, hold=word),
        lambda: TrajectorySource([0.0, 1.0], [0.0, 1.0], hold=word),
    ):
        with pytest.raises(ValueError, match=OTHER_HOLDS[word]):
            refused()


# The optimizer's native numbers are keywords: options= is the
# external solver's dict, refused on gd and adam; the native method's statistics say method
@pytest.mark.parametrize("word", ["maxiter", "gtol"])
def test_a_native_method_refuses_options(word):
    from minilink.optimization import MathematicalProgram, Optimizer

    program = MathematicalProgram(n_z=1, J=lambda z: z @ z, grad_J=lambda z: 2 * z)
    with pytest.raises(ValueError, match="max_iterations="):
        Optimizer(program, z0=[1.0], method="gd", options={word: 5})
    result = Optimizer(program, z0=[1.0], method="gd", max_iterations=3).solve()
    assert result.n_iterations == result.stats["nit"] == 3
    assert result.stats["method"] == "gd" and "algorithm" not in result.stats


# The simulator's solver names are the
# step model's words on every tool
OTHER_SOLVERS = {"rk4_fixedsteps": "rk4", "euler_fixedsteps": "euler"}


@pytest.mark.parametrize("word", sorted(OTHER_SOLVERS))
def test_a_solver_is_named_by_its_scheme(word):
    from minilink import Pendulum
    from minilink.simulation.simulator import Simulator

    with pytest.raises(ValueError, match=f"Unknown solver.*'{OTHER_SOLVERS[word]}'"):
        Simulator(Pendulum(), tf=0.1, n_samples=3, solver=word)


# The optimizer's method names the algorithm: SciPy's spellings,
# the library left to backend= and the method table
OTHER_METHODS = {"scipy_slsqp": "slsqp", "scipy_trust_constr": "trust-constr"}


@pytest.mark.parametrize("word", sorted(OTHER_METHODS))
def test_an_optimizer_method_is_named_by_its_algorithm(word):
    from minilink.optimization import MathematicalProgram, Optimizer
    from minilink.optimization.optimizer import METHODS

    program = MathematicalProgram(n_z=1, J=lambda z: z @ z, grad_J=lambda z: 2 * z)
    with pytest.raises(
        ValueError, match=f"Unknown optimizer method.*{OTHER_METHODS[word]}"
    ):
        Optimizer(program, z0=[1.0], method=word)
    assert set(METHODS) >= set(OTHER_METHODS.values())
    assert word not in METHODS


def test_an_unknown_backend_is_refused():
    from minilink.optimization import MathematicalProgram, Optimizer

    program = MathematicalProgram(n_z=1, J=lambda z: z @ z, grad_J=lambda z: 2 * z)
    with pytest.raises(ValueError, match="Unknown compile backend"):
        Optimizer(program, z0=[1.0], method="slsqp", backend="torch")


def test_a_port_and_the_state_carry_lower_and_upper():
    from minilink import Pendulum

    plant = Pendulum()
    plant.add_input_port("w", lower=[-1.0], upper=[2.0])
    for signal in (
        plant.state,
        plant.inputs["u"],
        plant.inputs["w"],
        plant.outputs["y"],
    ):
        assert signal.box.lower.tolist() == signal.lower.tolist()
        assert signal.box.upper.tolist() == signal.upper.tolist()
    assert plant.inputs["w"].lower.tolist() == [-1.0]


# A drawing shortcut writes its keywords out (DESIGN section 4: every
# editor shows them), the same keywords as the function it hands them to
SHORTCUTS = {
    "minilink.core.facades.plotting.SystemPlotting.plot_input_output_map": (
        "minilink.graphical.port_map.plot_input_output_map"
    ),
    "minilink.core.facades.plotting.SystemPlotting.plot_control_law": (
        "minilink.graphical.port_map.plot_control_law"
    ),
    "minilink.core.facades.plotting.DynamicPlotting.plot_phase_plane": (
        "minilink.graphical.phase_plane.phase_plane.plot_phase_plane"
    ),
    "minilink.core.discrete.sampled_diagram.SampledDiagramSystem.animate": (
        "minilink.core.facades.animation.SystemAnimation.animate"
    ),
}


@pytest.mark.parametrize("path", sorted(SHORTCUTS))
def test_a_drawing_shortcut_writes_its_keywords_out(path):
    def keywords(dotted):
        function = getattr(owner_of(dotted), dotted.rsplit(".", 1)[-1])
        parameters = inspect.signature(function).parameters.values()
        assert all(p.kind is not p.VAR_KEYWORD for p in parameters), dotted
        return {p.name: p.default for p in parameters if p.kind is p.KEYWORD_ONLY}

    assert keywords(path) == keywords(SHORTCUTS[path])


# The workflow a planner's verb takes (DESIGN §6, the four kinds of argument): what is shown,
# never what is computed, a keyword of solve and never of the constructor
WORKFLOW = {
    "verbose",
    "callback",
    "live_plot",
    "record_history",
    "history_stride",
}
SEARCH_DISPLAY = {"callback"}
VERB_WORKFLOW = {
    "DynamicProgrammingPlanner": {"verbose", "record_history"},
    "TrajectoryOptimizationPlanner": {
        "verbose",
        "callback",
        "live_plot",
        "record_history",
    },
    "RRTPlanner": SEARCH_DISPLAY,
    "RRTStarPlanner": SEARCH_DISPLAY | {"record_history", "history_stride"},
    "ReinforcementLearningPlanner": {"verbose"},
}


def planner_classes():
    """Every planner class of the library: the subclasses of Planner, at any depth."""
    import minilink.learning
    import minilink.planning
    from minilink.planning.planner import Planner

    # The facades load lazily: every exported name read once, so each planner registers
    for facade in (minilink.planning, minilink.learning):
        for name in facade.__all__:
            getattr(facade, name)

    found = []
    pending = list(Planner.__subclasses__())
    while pending:
        cls = pending.pop()
        if cls.__module__.startswith("minilink.") and cls not in found:
            found.append(cls)
        pending += cls.__subclasses__()
    return found


# The drawing library of a planning view is its renderer; backend= is the array module
PLANNING_VIEWS = ("plot_trajectory", "plot_cost")


def test_a_planning_view_takes_the_renderer_not_the_backend():
    from minilink.planning.results import PlanningSolution
    from minilink.planning.trajectory_optimization.live_plot import (
        LiveTrajectoryPlotCallback,
    )

    views = [getattr(PlanningSolution, name) for name in PLANNING_VIEWS]
    for view in [*views, LiveTrajectoryPlotCallback.__init__]:
        words = set(inspect.signature(view).parameters)
        assert "renderer" in words and "backend" not in words, view.__qualname__


def test_the_workflow_is_on_the_verb_never_on_the_constructor():
    classes = {cls.__name__: cls for cls in planner_classes()}
    assert set(VERB_WORKFLOW) <= set(classes)

    for name, cls in classes.items():
        constructor = set(inspect.signature(cls.__init__).parameters)
        assert not constructor & WORKFLOW, (
            f"{name}.__init__ takes {constructor & WORKFLOW}"
        )

    for name, words in VERB_WORKFLOW.items():
        cls = classes[name]
        verbs = [cls.solve] + ([cls.solve_steps] if hasattr(cls, "solve_steps") else [])
        for verb in verbs:
            missing = words - set(inspect.signature(verb).parameters)
            assert not missing, f"{name}.{verb.__name__} lacks {missing}"
