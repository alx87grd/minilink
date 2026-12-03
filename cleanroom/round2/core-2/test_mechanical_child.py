"""Item 10: can ``GeneralizedMechanicalSystem`` become a short child of ``MechanicalSystem``?

Run from the worktree root, headless:
    MINILINK_HEADLESS=1 MPLBACKEND=Agg PYTHONPATH=$PWD:/home/user/jaxnet \
        python cleanroom/round2/core-2/test_mechanical_child.py

Round 1 said the class serves two catalog plants and no other user. jaxnet (the research
repository) builds every rigid body on it: ``RigidBody`` (6 dof, ZYX Euler angles, ``N(q)`` =
blockdiag(R, E)), and through it ``Door``, ``Gate``, ``Aquarius``; and its own ``Boat``.

The candidate shapes:

(a) an ``N(q)`` hook inside ``MechanicalSystem`` (reviewer A): every plant's ``f`` reads
    ``q̇ = N(q) v`` with ``N = I`` by default;
(c) a child of ``MechanicalSystem`` (the open TODO row): ``MechanicalSystem`` keeps ``q̇ = v``;
    the child adds ``N(q)`` and writes ``q̇ = N(q) v``; ``H`` is the one mass-matrix name.

Checks:

1. (c) carries today's generalized plants: the child, given each plant's hooks (``M`` read as
   ``H``), gives the same ``f`` to the bit on random states, for the catalog's ``Boat2D`` and
   ``Plane3D`` and for jaxnet's ``Boat``, ``Door`` and ``Gate``.
2. (a) keeps a pendulum byte-identical: ``f`` with ``q̇ = I v`` against today's ``q̇ = v``.
3. The size of the child: its code lines, printed from its source.
"""

import inspect

import numpy as np

from minilink.core.backends import array_module
from minilink.dynamics.abstraction.mechanical import MechanicalSystem
from minilink.dynamics.catalog.aerial.plane import Plane3D
from minilink.dynamics.catalog.marine.boat import Boat2D
from minilink.dynamics.catalog.pendulum.pendulum import Pendulum


class BodyFrameMechanicalSystem(MechanicalSystem):
    """``H(q) v̇ + C(q, v) v + d + g(q) = τ``, ``q̇ = N(q) v``: the velocities in the body frame."""

    def N(self, q, params=None):
        """Kinematic map from the body-frame velocities to the configuration rates."""
        xp = array_module(q)

        # N = I: velocity i is the rate of position i
        N = xp.eye(self.dof)

        return N

    def f(self, x, u, t=0.0, params=None):
        params = self.params if params is None else params

        q, v = self.x2q(x)
        N = self.N(q, params)
        vdot = self.forward_dynamics(q, v, u, t, params)

        # q̇ = N(q) v
        qdot = N @ v

        # dx = [q̇; v̇]
        dx = self.q2x(qdot, vdot)

        return dx


def on_the_child(plant):
    """The child class carrying ``plant``'s own hooks, its mass matrix read as ``H``."""
    child = BodyFrameMechanicalSystem(dof=plant.dof, actuators=plant.m)
    child.params = plant.params
    child.H = plant.M
    for name in ("C", "N", "B", "g", "d", "generalized_force"):
        setattr(child, name, getattr(plant, name))
    return child


def check_child(name, plant, rng, n_draws=50):
    child = on_the_child(plant)
    worst = 0.0
    identical = True
    for _ in range(n_draws):
        x = rng.normal(size=plant.n) * 0.3
        u = rng.normal(size=plant.m)
        a = np.asarray(plant.f(x, u, 0.0))
        b = np.asarray(child.f(x, u, 0.0))
        identical = identical and np.array_equal(a, b)
        worst = max(worst, float(np.max(np.abs(a - b))))
    print(f"1. {name:<8} child f equal to today's, {n_draws} draws: byte-identical {identical}, worst {worst:.1e}")


def check_hook_on_pendulum(rng, n_draws=50):
    plant = Pendulum()
    identical = True
    for _ in range(n_draws):
        x = rng.normal(size=plant.n)
        u = rng.normal(size=plant.m)
        q, v = plant.x2q(x)
        vdot = plant.forward_dynamics(q, v, u, 0.0, plant.params)
        hooked = plant.q2x(np.eye(plant.dof) @ v, vdot)
        identical = identical and np.array_equal(hooked, plant.f(x, u, 0.0))
    print(f"2. Pendulum with q̇ = I v: byte-identical to today's f on {n_draws} draws: {identical}")


def main():
    rng = np.random.default_rng(0)
    plants = [("Boat2D", Boat2D()), ("Plane3D", Plane3D())]
    try:
        from jaxnet.boat import Boat
        from jaxnet.door import Door
        from jaxnet.gate import Gate

        plants += [("jx.Boat", Boat()), ("jx.Door", Door()), ("jx.Gate", Gate())]
    except Exception as error:  # jaxnet absent or out of step with this tree
        print(f"jaxnet not importable here: {error!r}")
    for name, plant in plants:
        check_child(name, plant, rng)
    check_hook_on_pendulum(rng)

    source = inspect.getsource(BodyFrameMechanicalSystem)
    code = [line for line in source.splitlines() if line.strip() and not line.strip().startswith(("#", '"'))]
    print(f"3. the child class: {len(code)} code lines (today's GeneralizedMechanicalSystem: 231 physical)")


if __name__ == "__main__":
    main()
