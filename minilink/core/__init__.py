"""Core: the systems and the mathematical objects every band builds on."""

from __future__ import annotations

from minilink.core.exports import lazy_facade

# The band facade for short teaching imports, e.g.
# ``from minilink.core import DynamicSystem, DiagramSystem, Trajectory``; the defining
# modules stay importable (``minilink.core.system``, ...). Each exported name maps to
# its (module path, attribute).
_EXPORTS: dict[str, tuple[str, str]] = {
    # Systems
    "System": ("minilink.core.system", "System"),
    "DynamicSystem": ("minilink.core.system", "DynamicSystem"),
    "StepSystem": ("minilink.core.discrete.step_system", "StepSystem"),
    "DiagramSystem": ("minilink.core.diagram", "DiagramSystem"),
    "StepDiagramSystem": ("minilink.core.discrete.step_diagram", "StepDiagramSystem"),
    "SampledSystem": ("minilink.core.discrete.sampled_system", "SampledSystem"),
    "DigitalSystem": ("minilink.core.discrete.sampled_system", "DigitalSystem"),
    "DiscretizedSystem": ("minilink.core.discrete.sampled_system", "DiscretizedSystem"),
    "SampledDiagramSystem": (
        "minilink.core.discrete.sampled_diagram",
        "SampledDiagramSystem",
    ),
    # Data
    "Trajectory": ("minilink.core.trajectory", "Trajectory"),
    # Costs
    "CostFunction": ("minilink.core.costs", "CostFunction"),
    "QuadraticCost": ("minilink.core.costs", "QuadraticCost"),
    "StepCost": ("minilink.core.costs", "StepCost"),
    "SampledCost": ("minilink.core.costs", "SampledCost"),
    "TimeCost": ("minilink.core.costs", "TimeCost"),
    "SumCost": ("minilink.core.costs", "SumCost"),
    "ScaledCost": ("minilink.core.costs", "ScaledCost"),
    # Fields
    "Field": ("minilink.core.fields", "Field"),
    "QuadraticField": ("minilink.core.fields", "QuadraticField"),
    "EllipsoidSet": ("minilink.core.fields", "EllipsoidSet"),
    "MarginField": ("minilink.core.fields", "MarginField"),
    "OutputField": ("minilink.core.fields", "OutputField"),
    "GridField": ("minilink.core.fields", "GridField"),
    # Sets
    "Set": ("minilink.core.sets", "Set"),
    "InputSet": ("minilink.core.sets", "InputSet"),
    "BoxSet": ("minilink.core.sets", "BoxSet"),
    "BoxInputSet": ("minilink.core.sets", "BoxInputSet"),
    "BallSet": ("minilink.core.sets", "BallSet"),
    "SingletonSet": ("minilink.core.sets", "SingletonSet"),
    "CallableSet": ("minilink.core.sets", "CallableSet"),
    "IntersectionSet": ("minilink.core.sets", "IntersectionSet"),
    "IntersectionInputSet": ("minilink.core.sets", "IntersectionInputSet"),
    # Distributions
    "Distribution": ("minilink.core.distributions", "Distribution"),
    "Gaussian": ("minilink.core.distributions", "Gaussian"),
    "Uniform": ("minilink.core.distributions", "Uniform"),
    "Particles": ("minilink.core.distributions", "Particles"),
    # Shaping: the penalty of a field value, for field.as_cost(shaping=...)
    "quadratic_hinge": ("minilink.core.shaping", "quadratic_hinge"),
    "quadratic_excess": ("minilink.core.shaping", "quadratic_excess"),
    "inverse_barrier": ("minilink.core.shaping", "inverse_barrier"),
    "occupancy": ("minilink.core.shaping", "occupancy"),
    "array_module": ("minilink.core.backends", "array_module"),
}

__all__, __getattr__, __dir__ = lazy_facade(globals(), _EXPORTS)
