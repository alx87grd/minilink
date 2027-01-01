"""Learning: policies learned on a planning problem, from interaction or from demonstrations."""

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
    # Imitation learning
    "ImitationLearningPlanner": (
        "minilink.learning.imitation.planner",
        "ImitationLearningPlanner",
    ),
    "collect_demonstrations": (
        "minilink.learning.imitation.demonstrations",
        "collect_demonstrations",
    ),
    "EpisodeKeyboard": (
        "minilink.learning.imitation.demonstrations",
        "EpisodeKeyboard",
    ),
    "plot_policy_draws": (
        "minilink.learning.imitation.plotting",
        "plot_policy_draws",
    ),
    "plot_sequence_draws": (
        "minilink.learning.imitation.plotting",
        "plot_sequence_draws",
    ),
    "plot_denoising_field": (
        "minilink.learning.imitation.plotting",
        "plot_denoising_field",
    ),
    "animate_denoising": (
        "minilink.learning.imitation.plotting",
        "animate_denoising",
    ),
}

__all__, __getattr__, __dir__ = lazy_facade(globals(), _EXPORTS)
