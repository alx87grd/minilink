"""The names a user imports: each resolves, is documented, and works on the Basic install."""

import importlib
import os
import re
import subprocess
import sys
import types
from pathlib import Path

import pytest

import minilink

REPO = Path(__file__).resolve().parents[2]
FACADES = [
    "minilink",
    "minilink.analysis",
    "minilink.blocks",
    "minilink.catalog",
    "minilink.control",
    "minilink.core",
    "minilink.dynamics",
    "minilink.estimation",
    "minilink.graphical.catalog",
    "minilink.learning",
    "minilink.optimization",
    "minilink.planning",
    "minilink.simulation",
    "minilink.system_identification",
]


@pytest.mark.parametrize("facade", FACADES)
def test_an_exported_name_is_documented(facade):
    """Each name has a docstring, a page of ``docs/api``, and one object under its name."""
    pages = "\n".join(
        p.read_text(encoding="utf-8") for p in (REPO / "docs/api").glob("*.rst")
    )
    documented = set(re.findall(r"^\.\. automodule:: (\S+)", pages, re.M))
    module = importlib.import_module(facade)

    assert len(set(module.__all__)) == len(module.__all__)
    for name in module.__all__:
        value = getattr(module, name)
        if isinstance(value, types.ModuleType):
            continue
        assert (value.__doc__ or "").strip(), name
        assert value.__module__ in documented, name
        assert not value.__module__.startswith("minilink.experimental"), name
        assert getattr(minilink, name, value) is value, name


BASIC = """
import builtins
OPTIONAL = ("graphviz", "jax", "jaxlib", "meshcat", "plotly", "pygame", "gymnasium", "cyipopt")
load = builtins.__import__

def basic_import(name, *args, **kwargs):
    if name.split(".")[0] in OPTIONAL:
        raise ImportError(name)
    return load(name, *args, **kwargs)

builtins.__import__ = basic_import

import numpy as np
from minilink import *
from minilink.planning import StateSpaceGrid

plant = Pendulum()
plant.x0[0] = 1.0
loop = Impedance() @ plant
loop.compute_trajectory(tf=2.0)
loop.plot_trajectory(show=False)
loop.plot_phase_plane(show=False)
loop.animate(show=False)
loop.plot_diagram(show=False)
lqr(linearize(plant, x_bar=[0.0, 0.0]), np.eye(2), np.eye(1))
cost = QuadraticCost.from_system(plant, Q=np.eye(2), R=np.eye(1), x_bar=[np.pi, 0.0])
problem = PlanningProblem(plant, U=plant.input_box, cost=cost)
grid = StateSpaceGrid(problem, x_grid=(21, 21), u_grid=(3,), dt=0.05)
DynamicProgrammingPlanner(problem, grid=grid, max_iterations=20).solve()
"""


def test_the_basic_install_runs_the_first_lessons():
    """Simulation, plots, animation, LQR and value iteration without an optional library."""
    env = {**os.environ, "PYTHONPATH": str(REPO), "MPLBACKEND": "Agg"}

    result = subprocess.run(
        [sys.executable, "-W", "ignore", "-c", BASIC],
        env=env,
        capture_output=True,
        text=True,
    )

    assert result.returncode == 0, result.stderr[-3000:]
