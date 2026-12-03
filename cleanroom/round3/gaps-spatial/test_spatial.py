"""The spatial prototype against today's ``planning.spatial``, on the cases the history names.

    MINILINK_HEADLESS=1 PYTHONPATH=$PWD python cleanroom/round3/gaps-spatial/test_spatial.py

Cases:

1. values: the four fields (clearance, corridor, distance, terrain) on four bodies (a point,
   a disc, the car's eight-probe outline, two frames of an arm), 200 seeded states each, on
   NumPy: byte-identical is the bar;
2. JAX: the same fields jitted, and their gradient in ``x`` (``jax.grad``), on 50 states;
3. the parameter tree: a problem ``X = box & clearance.as_set()``, ``cost = q + corridor +
   clearance`` has the same tree keys, and DESIGN's path to an obstacle's centre;
4. the shared plant (497ebc10c): the field holds the plant's own dict at ``"system"``; an edit
   of the racecar's front length ``a`` (outline on the front axle's frame) moves the outline's clearance the same on both, and the
   gradient of the clearance in ``a`` through the tree agrees;
5. the hard example: ``racecar_kinematic_mppi``'s problem, one seeded MPPI solve with each
   cost: the plan's bytes;
6. the course's ``racecar_lqr_to_mpc`` (GRO501 C5.5) cost with ``distance_field``: one SLSQP
   MPC solve on JAX with each cost.
"""

import json
import sys
import time
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

import jax  # noqa: E402
import jax.numpy as jnp  # noqa: E402

jax.config.update("jax_enable_x64", True)

from prototype import spatial as proto  # noqa: E402

import minilink as ml  # noqa: E402
import minilink.planning.spatial as today  # noqa: E402
from minilink.core.geometry import (  # noqa: E402
    Sphere,
    circuit_waypoints,
    from_waypoints,
)
from minilink.planning.spatial.workspace_fields import GaussianField  # noqa: E402

RESULTS = {}


def record(name, value):
    RESULTS[name] = value
    print(f"{name}: {value}")


def worlds(lib):
    """The track and the scene of the racecar examples, built by ``lib``."""
    path = circuit_waypoints(length=6.0, width=4.0, radius=1.0)
    track = lib.ReferenceTrack(from_waypoints(path), half_width=0.6)
    scene = lib.Scene(
        obstacles=[Sphere((0.0, 2.0), 0.15), Sphere((-2.2, 2.3), 0.30)],
        workspace_fields=(GaussianField((2.0, 1.5), 2.0, 1.0),),
    )
    return path, track, scene


def bodies(lib, car, arm):
    return {
        "point": lib.mount(lib.point_probe(), on=car),
        "disc": lib.mount(lib.disc(0.25), on=car),
        "outline": lib.mount(lib.car_outline(0.34, 0.20, margin=0.02), on=car),
        "arm": lib.mount([("link0", lib.disc(0.1)), ("link1", [lib.disc(0.15), Sphere([0.3, 0.0], 0.05)])], on=arm),
    }


def fields(track, scene, body):
    return {
        "clearance": scene.clearance_field(body),
        "corridor": track.corridor_field(body),
        "distance": track.distance_field(body),
        "terrain": scene.cost_field(body),
    }


def states(sys, n, seed):
    rng = np.random.default_rng(seed)
    lo = np.full(sys.n, -3.0)
    hi = np.full(sys.n, 3.0)
    return rng.uniform(lo, hi, size=(n, sys.n))


def case_values():
    car, arm = ml.UdeSRacecar(), ml.TwoLinkManipulator()
    _, tr_t, sc_t = worlds(today)
    _, tr_p, sc_p = worlds(proto)
    bt, bp = bodies(today, car, arm), bodies(proto, car, arm)
    worst = {}
    for bname in bt:
        sys = arm if bname == "arm" else car
        X = states(sys, 200, 1)
        ft, fp = fields(tr_t, sc_t, bt[bname]), fields(tr_p, sc_p, bp[bname])
        for fname in ft:
            a = np.array([float(ft[fname].value(x)) for x in X])
            b = np.array([float(fp[fname].value(x)) for x in X])
            worst[f"{bname}/{fname}"] = {"identical": bool(np.array_equal(a, b)), "max_abs": float(np.max(np.abs(a - b)))}
    record("1 values (NumPy, 200 states)", worst)


def case_jax():
    car, arm = ml.UdeSRacecar(), ml.TwoLinkManipulator()
    _, tr_t, sc_t = worlds(today)
    _, tr_p, sc_p = worlds(proto)
    bt, bp = bodies(today, car, arm), bodies(proto, car, arm)
    out = {}
    for bname in ("point", "outline", "arm"):
        sys = arm if bname == "arm" else car
        X = jnp.asarray(states(sys, 50, 2))
        ft, fp = fields(tr_t, sc_t, bt[bname]), fields(tr_p, sc_p, bp[bname])
        for fname in ft:
            vt = jax.jit(jax.vmap(lambda x, f=ft[fname]: f.value(x)))(X)
            vp = jax.jit(jax.vmap(lambda x, f=fp[fname]: f.value(x)))(X)
            gt = jax.jit(jax.vmap(jax.grad(lambda x, f=ft[fname]: f.value(x))))(X)
            gp = jax.jit(jax.vmap(jax.grad(lambda x, f=fp[fname]: f.value(x))))(X)
            out[f"{bname}/{fname}"] = {
                "value_identical": bool(np.array_equal(np.asarray(vt), np.asarray(vp))),
                "grad_identical": bool(np.array_equal(np.asarray(gt), np.asarray(gp))),
                "grad_max_abs": float(np.max(np.abs(np.asarray(gt) - np.asarray(gp)))),
            }
    record("2 JAX (jit, vmap, grad; 50 states)", out)


def keys_of(tree):
    if isinstance(tree, dict):
        return {k: keys_of(v) for k, v in tree.items()}
    return type(tree).__name__


def case_tree():
    out = {}
    trees = {}
    for name, lib in (("today", today), ("proto", proto)):
        car = ml.UdeSRacecar()
        _, track, scene = worlds(lib)
        body = lib.mount(lib.car_outline(0.34, 0.20, margin=0.02), on=car)
        X = car.state.box & scene.clearance_field(body).as_set()
        cost = ml.QuadraticCost.from_system(car) + track.corridor_field(body).as_cost(weight=20.0, shaping=ml.planning.quadratic_hinge())
        problem = ml.PlanningProblem(car, x0=np.zeros(3), cost=cost, X=X, horizon=1.0)
        trees[name] = keys_of(problem.params)
        out[f"{name} DESIGN path"] = np.asarray(
            problem.params["X"]["FieldSet"]["field"]["scene"]["obstacles"]["Sphere"]["center"]
        ).tolist()
        out[f"{name} system is plant.params"] = problem.params["X"]["FieldSet"]["field"]["system"] is car.params
    out["tree keys identical"] = trees["today"] == trees["proto"]
    record("3 parameter tree", out)


def case_shared():
    out = {}
    for name, lib in (("today", today), ("proto", proto)):
        car = ml.UdeSRacecar()
        _, _, scene = worlds(lib)
        # The front axle's frame sits at the length a ahead of the centre of mass
        body = lib.mount(lib.car_outline(0.34, 0.20, margin=0.02), on=car, frame="axle_front")
        field = scene.clearance_field(body)
        x = np.array([0.1, 1.7, 0.4])
        before = float(field.value(x))
        key = "a"
        car.params[key] = car.params[key] * 1.5
        after = float(field.value(x))
        car.params[key] = car.params[key] / 1.5

        # ∂c/∂(the plant's number), through the field's own tree
        def c_of(value, field=field, key=key, x=x):
            tree = dict(field.params)
            tree["system"] = {**field.params["system"], key: value}
            return field.value(jnp.asarray(x), params=tree)

        grad = float(jax.grad(c_of)(jnp.asarray(float(car.params[key]))))
        out[name] = {"key": key, "before": before, "after_edit": after, "d_clearance_d_key": grad}
    out["identical"] = out["today"] == out["proto"]
    record("4 shared plant numbers (497ebc10c)", out)


def mppi_problem(lib):
    """racecar_kinematic_mppi's problem, with ``lib``'s fields."""
    path, track, _ = worlds(lib)
    scene = lib.Scene(obstacles=[Sphere((0.0, 2.0), 0.15)])
    model = ml.UdeSRacecar()
    model.inputs["u"].lower = np.array([0.0, -0.52])
    model.inputs["u"].upper = np.array([5.0, 0.52])
    model.inputs["u"].nominal_value = np.array([3.0, 0.0])
    centre = lib.mount(lib.point_probe(), on=model)
    cost = (
        ml.QuadraticCost.from_system(model, Q=np.zeros((3, 3)), R=np.diag([2.0, 1.0]), u_bar=np.array([3.0, 0.0]))
        + track.corridor_field(centre).as_cost(weight=20.0, shaping=ml.planning.quadratic_hinge())
        + scene.clearance_field(centre).as_cost(weight=40.0, shaping=ml.planning.quadratic_hinge(threshold=0.2))
        + track.distance_field(centre).as_cost(weight=1.0, shaping=ml.planning.quadratic_excess())
    )
    heading = np.arctan2(path[1, 1] - path[0, 1], path[1, 0] - path[0, 0])
    x0 = np.array([path[0, 0] - 0.1 * np.sin(heading), path[0, 1] + 0.1 * np.cos(heading), heading])
    return ml.PlanningProblem(model, x0=x0, cost=cost, U=model.input_box, horizon=1.0)


def case_mppi():
    out = {}
    plans = {}
    for name, lib in (("today", today), ("proto", proto)):
        planner = ml.planning.MPPIPlanner(
            mppi_problem(lib), dt=0.1, n_rollouts=2048, temperature=0.05,
            noise=np.square([0.3, 0.15]), control_cost=1.0,
        )
        t0 = time.perf_counter()
        sol = planner.solve()
        out[f"{name} seconds (one run, cold)"] = round(time.perf_counter() - t0, 2)
        plans[name] = (np.asarray(sol.trajectory.x), np.asarray(sol.trajectory.u))
    out["plan identical"] = all(np.array_equal(a, b) for a, b in zip(plans["today"], plans["proto"]))
    out["max_abs x"] = float(np.max(np.abs(plans["today"][0] - plans["proto"][0])))
    record("5 racecar_kinematic_mppi: one MPPI solve", out)


def case_slsqp():
    out = {}
    plans = {}
    for name, lib in (("today", today), ("proto", proto)):
        planner = ml.TrajectoryOptimizationPlanner(
            mppi_problem(lib), n_steps=10, backend="jax", method="slsqp", options={"maxiter": 40, "ftol": 0.01}
        )
        t0 = time.perf_counter()
        sol = planner.solve()
        out[f"{name} seconds (one run, cold)"] = round(time.perf_counter() - t0, 2)
        plans[name] = np.asarray(sol.trajectory.x)
        out[f"{name} cost"] = float(sol.cost) if hasattr(sol, "cost") else None
    out["plan identical"] = bool(np.array_equal(plans["today"], plans["proto"]))
    out["max_abs x"] = float(np.max(np.abs(plans["today"] - plans["proto"])))
    record("6 racecar_lqr_to_mpc cost: one SLSQP solve on JAX", out)


if __name__ == "__main__":
    case_values()
    case_jax()
    case_tree()
    case_shared()
    if "--quick" in sys.argv:
        raise SystemExit
    case_mppi()
    case_slsqp()
    (HERE / "test_spatial.json").write_text(json.dumps(RESULTS, indent=1, default=str))
