"""Learning: policies learned from interaction, reinforcement learning on a planning problem."""

from __future__ import annotations

from minilink.core.exports import lazy_facade

# The band facade for short teaching imports, e.g.
#
#     from minilink.learning import ReinforcementLearningPlanner
#
# The defining modules stay importable (``minilink.learning.reinforcement_learning``).
# Each exported name maps to its (module path, attribute).
_EXPORTS: dict[str, tuple[str, str]] = {
    # Reinforcement learning
    "ReinforcementLearningPlanner": (
        "minilink.learning.reinforcement_learning.planner",
        "ReinforcementLearningPlanner",
    ),
}

__all__, __getattr__, __dir__ = lazy_facade(globals(), _EXPORTS)
