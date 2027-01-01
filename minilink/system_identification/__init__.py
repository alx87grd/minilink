"""System identification: the parameters of a model fitted to recorded trajectories."""

from __future__ import annotations

from minilink.core.exports import lazy_facade

# The band facade for short teaching imports, e.g.
# ``from minilink.system_identification import identify``. Offline, on logged data: a
# system and its trajectories in, the fitted system out. Each exported name maps to its
# (module path, attribute).
_EXPORTS: dict[str, tuple[str, str]] = {
    "identify": ("minilink.system_identification.fitting", "identify"),
}

__all__, __getattr__, __dir__ = lazy_facade(globals(), _EXPORTS)
