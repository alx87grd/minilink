"""A from-scratch core: the model page, the wiring, the compile, the step algebra."""
# ruff: noqa: F401

from .blocks import Demux, Gain, Saturation, WhiteNoise
from .compile import Compiled, compile_system, jacobian
from .diagram import (
    DiagramSystem,
    Error,
    closed_loop,
    feedback_loop,
    series,
    side_by_side,
)
from .hosted import Hosted, HostedClock
from .linear import StateSpace, linearize
from .simulate import simulate, simulate_sampled
from .step import (
    SampledDiagramSystem,
    SampledSystem,
    discretize,
    sampled_rollout,
    step_map,
)
from .system import DynamicSystem, Port, StepSystem, System
from .trajectory import Trajectory
