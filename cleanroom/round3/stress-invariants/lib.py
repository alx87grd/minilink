"""One switch for every test of this stage: today's minilink (dev-alex) or the integrated prototype.

Each test script imports this module first, then minilink:

    import lib; SIDE = lib.setup()          # --integrated on the command line selects the prototype

``setup()`` puts the worktree on the path, activates the integrated prototype when asked, seeds
NumPy, and enables JAX's float64 (when JAX is importable). ``record()`` keeps each check's numbers;
``save()`` writes them to ``<script>.<side>.json`` beside the script.
"""

import json
import os
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
RESULTS = {}
SIDE = "today"


def setup():
    """Activate the side asked on the command line; return its name."""
    global SIDE
    os.environ.setdefault("MINILINK_HEADLESS", "1")
    os.environ.setdefault("MPLBACKEND", "Agg")
    os.environ.setdefault("SDL_VIDEODRIVER", "dummy")
    sys.path.insert(0, str(ROOT))
    if "--integrated" in sys.argv:
        sys.path.insert(0, str(ROOT / "cleanroom" / "integrated"))
        import integrated.activate

        integrated.activate.install()
        SIDE = "integrated"
    np.random.seed(0)
    if jax_importable():
        import jax

        jax.config.update("jax_enable_x64", True)
    return SIDE


def jax_importable():
    try:
        import jax  # noqa: F401

        return True
    except ImportError:
        return False


def record(name, passed, **numbers):
    """Keep one check: PASS/FAIL (or None for a measurement with no verdict) and its numbers."""
    RESULTS[name] = {"pass": None if passed is None else bool(passed), **{k: plain(v) for k, v in numbers.items()}}
    mark = "INFO" if passed is None else ("PASS" if passed else "FAIL")
    shown = {k: v for k, v in RESULTS[name].items() if k != "pass"}
    text = json.dumps(shown, default=str)
    print(f"{mark}  {name}: {text[:400]}", flush=True)


def plain(value):
    if isinstance(value, dict):
        return {str(k): plain(v) for k, v in value.items()}
    if isinstance(value, (list, tuple)):
        return [plain(v) for v in value]
    if isinstance(value, (str, bool, type(None))):
        return value
    try:
        array = np.asarray(value)
        if array.dtype.kind in "fiub":
            return array.item() if array.ndim == 0 else array.tolist()
    except Exception:  # noqa: BLE001 - anything else is shown as text
        pass
    return str(value)


def save(script):
    path = Path(script).with_suffix(f".{SIDE}.json")
    path.write_text(json.dumps(RESULTS, indent=1, default=str))
    print(f"saved {path.name}: {sum(1 for r in RESULTS.values() if r['pass'])} pass, "
          f"{sum(1 for r in RESULTS.values() if r['pass'] is False)} fail, "
          f"{sum(1 for r in RESULTS.values() if r['pass'] is None)} info")


def catalog_plants():
    """Every plant the catalog exports, built with its defaults: ``[(name, plant or the error text)]``."""
    import minilink.catalog as catalog

    plants = []
    for name in sorted(dir(catalog)):
        cls = getattr(catalog, name)
        if not isinstance(cls, type) or name.startswith("_"):
            continue
        try:
            plants.append((name, cls()))
        except Exception as exc:  # noqa: BLE001 - a plant that does not build is a result
            plants.append((name, f"{type(exc).__name__}: {exc}"))
    return plants


def sample_point(sys, rng, scale=0.3):
    """A seeded point near the nominal one: ``x0 + scale·N(0,1)``, ``u_nominal + scale·N(0,1)``."""
    x = np.asarray(sys.x0, float).reshape(-1) + scale * rng.standard_normal(sys.n)
    u = np.asarray(sys.u_nominal, float).reshape(-1) + scale * rng.standard_normal(sys.m)
    return x, u
