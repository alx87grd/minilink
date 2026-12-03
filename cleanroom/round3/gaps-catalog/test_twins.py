"""Which catalog subclasses are their parent at a parameter value, an input value or a port.

    MINILINK_HEADLESS=1 PYTHONPATH=$PWD \
        python cleanroom/round3/gaps-catalog/test_twins.py > cleanroom/round3/gaps-catalog/test_twins.out

The catalog clean-up's rule (TODO, K8): "no two supported plants differ by parameters
alone". Each case below compares a subclass with its parent on 200 seeded random points
of ``(x, u)`` (around ``x0`` and the nominal input, spread 1.0), on NumPy, and prints the
largest difference of ``f`` and ``h``:

- parameter twins: the child is the parent with one number changed;
- input twins: the child's ``f`` equals the parent's with one input channel held at zero
  (a port's width is a structural switch, so these are judged, not merged by rule);
- port twins: the child adds noise ports; at zero noise it is the parent;
- the zero-current boat: the boat with a current is the plain boat at zero current.
"""

import json
from pathlib import Path

import numpy as np

import minilink.catalog as catalog

HERE = Path(__file__).parent
POINTS = 200


def points(plant, seed=0, spread=1.0):
    rng = np.random.default_rng(seed)
    x0 = np.asarray(plant.x0, float)
    u0 = np.asarray(plant.u_nominal, float)
    for _ in range(POINTS):
        yield x0 + spread * rng.standard_normal(x0.shape), u0 + spread * rng.standard_normal(u0.shape)


def gap(child, parent, to_parent_u=lambda u: u, out=True):
    """Largest ``|f_child − f_parent|`` (and ``h``) on the seeded points of the child."""
    df = dh = 0.0
    for x, u in points(child):
        up = to_parent_u(u)
        df = max(df, float(np.max(np.abs(child.f(x, u, 0.0) - parent.f(x, up, 0.0)))))
        if out:
            dh = max(dh, float(np.max(np.abs(child.h(x, u, 0.0) - parent.h(x, up, 0.0)))))
    return df, dh


def cases():
    # Parameter twins: the floating chains are the grounded chains with k1 = 0
    single = catalog.SingleMass(k=0.0)
    yield "parameter", "FloatingSingleMass = SingleMass(k=0)", catalog.FloatingSingleMass(), single, None
    two = catalog.TwoMass(k=1.0, b=0.0)
    two.params["k1"] = 0.0
    yield "parameter", "FloatingTwoMass = TwoMass(k=1, b=0) with k1 = 0", catalog.FloatingTwoMass(), two, None
    three = catalog.ThreeMass(k=1.0, b=0.0, output_mass=3)
    three.params["k1"] = 0.0
    yield "parameter", "FloatingThreeMass = ThreeMass(k=1, b=0, output_mass=3) with k1 = 0", catalog.FloatingThreeMass(), three, None

    # The kinematic racecar is the kinematic bicycle on the racecar's numbers (ruled exception)
    racecar = catalog.UdeSRacecar()
    bicycle = catalog.KinematicBicycle()
    bicycle.params.update(racecar.params)
    yield "parameter", "UdeSRacecar = KinematicBicycle on its numbers", racecar, bicycle, None

    # The boat with a current, at zero current, is the boat
    boat = catalog.Boat2DWithCurrent()
    boat.params["current_velocity"] = np.zeros(2)
    yield "parameter", "Boat2DWithCurrent at zero current = Boat2D", boat, catalog.Boat2D(), None

    # Input twins: the child's input is the parent's with a channel at zero
    yield (
        "input",
        "Acrobot(u) = DoublePendulum([0, u])",
        catalog.Acrobot(),
        catalog.DoublePendulum(),
        lambda u: np.array([0.0, u[0]]),
    )
    yield (
        "input",
        "UnderactuatedRotatingCartPole(u) = RotatingCartPole([u, 0])",
        catalog.UnderactuatedRotatingCartPole(),
        catalog.RotatingCartPole(),
        lambda u: np.array([u[0], 0.0]),
    )

    # The side thruster at zero is the drone (the parent has two inputs, the child three)
    side = catalog.Drone2DWithSideThruster()
    yield "input", "Drone2DWithSideThruster(u, 0) = Drone2D(u)", side, catalog.Drone2D(), "side"

    # Port twins: at zero noise, the noisy plants are the plants
    yield "port", "NoisyPendulum at d = n = 0 = Pendulum", catalog.NoisyPendulum(), catalog.Pendulum(), "noise"
    yield "port", "NoisyCartPole at d = n = 0 = CartPole", catalog.NoisyCartPole(), catalog.CartPole(), "noise"


def main():
    rows = []
    for kind, label, child, parent, mapping in cases():
        if mapping == "side":
            # Points on the parent's inputs, the side thruster held at zero
            df = 0.0
            for x, u in points(parent):
                uc = np.concatenate([u, [0.0]])
                df = max(df, float(np.max(np.abs(child.f(x, uc, 0.0) - parent.f(x, u, 0.0)))))
            dh = 0.0
        elif mapping == "noise":
            # Points on the parent's inputs, the noise ports at zero
            df = dh = 0.0
            m = np.asarray(parent.u_nominal).size
            extra = np.asarray(child.u_nominal).size - m
            for x, u in points(parent):
                uc = np.concatenate([u, np.zeros(extra)])
                df = max(df, float(np.max(np.abs(child.f(x, uc, 0.0) - parent.f(x, u, 0.0)))))
                dh = max(dh, float(np.max(np.abs(child.h(x, uc, 0.0) - parent.h(x, u, 0.0)))))
        elif mapping is None:
            df, dh = gap(child, parent)
        else:
            df, dh = gap(child, parent, mapping)
        rows.append({"kind": kind, "case": label, "max_df": df, "max_dh": dh})
        print(f"{kind:9s} {label:62s} max|Δf| = {df:.3g}   max|Δh| = {dh:.3g}")
    (HERE / "test_twins.json").write_text(json.dumps(rows, indent=1) + "\n")


if __name__ == "__main__":
    main()
