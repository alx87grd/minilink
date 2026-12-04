"""The five contract invariants of CONSTITUTION §2, as checks on today's minilink or the integrated prototype.

Run from the worktree root, headless, once per side:

    MINILINK_HEADLESS=1 MPLBACKEND=Agg PYTHONPATH=$PWD \
        python cleanroom/round3/stress-invariants/test_invariants.py [--integrated] [--numpy-only]

``--numpy-only`` skips every JAX check (the run with JAX blocked passes it too). Each check prints
PASS, FAIL or INFO with its numbers; ``test_invariants.<side>[.nojax].json`` keeps them.

1. Every object a System (and the step algebra closed beside it).
2. Purity on the equation paths: the same call gives the same bits, no input or attribute moves,
   and a cached compile never changes an answer.
3. Compositional closure: each operator's composite ``f`` equals the hand-written equation, nested
   and sampled (and multi-rate) included, on NumPy and JAX.
4. The continuous contract primary: ``f`` is a rate, a clock never changes it.
5. (JAX blocked: ``run_blocked.sh`` runs this file with ``jax`` blocked.)
"""

import copy
import inspect
import sys
import warnings
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import lib  # noqa: E402

SIDE = lib.setup()
NUMPY_ONLY = "--numpy-only" in sys.argv or not lib.jax_importable()
if "--numpy-only" in sys.argv:
    SIDE = lib.SIDE = SIDE + ".nojax"
warnings.filterwarnings("ignore")

import numpy as np  # noqa: E402

import minilink  # noqa: E402
from minilink import (  # noqa: E402
    PID,
    DiagramSystem,
    DynamicSystem,
    Gain,
    LTISystem,
    Pendulum,
    Saturation,
    Sine,
    StepSystem,
    System,
    closed_loop,
    feedback,
)

RNG = np.random.default_rng(20261204)
N_POINTS = 50
TOL = 1e-12


###############################################################################
# Helpers
###############################################################################


def lti(n, m, p, *, D=False, seed=0):
    rng = np.random.default_rng(seed)
    A = rng.standard_normal((n, n)) - 2.0 * np.eye(n)
    return LTISystem(A, rng.standard_normal((n, m)), rng.standard_normal((p, n)),
                     rng.standard_normal((p, m)) if D else np.zeros((p, m)))


def mats(sys):
    p = sys.params
    return p["A"], p["B"], p["C"], p["D"]


def compiled_f(sys, backend):
    ev = sys.compile(backend=backend)
    return lambda x, u, t: np.asarray(ev.f(x, u, t, None), dtype=float)


def slices(diagram):
    return {sid: slice(*diagram.state_index[sid]) for sid in diagram.subsystems}


def gap_over_points(F, hand, n, m, *, points=N_POINTS, t_scale=2.0):
    """``max |F − hand|`` over seeded points ``(x, u, t)``."""
    worst = 0.0
    for _ in range(points):
        x = RNG.standard_normal(n)
        u = RNG.standard_normal(m)
        t = t_scale * RNG.random()
        worst = max(worst, float(np.max(np.abs(F(x, u, t) - hand(x, u, t)), initial=0.0)))
    return worst


def backends():
    return ("numpy",) if NUMPY_ONLY else ("numpy", "jax")


def digest(obj, depth=0, seen=None):
    """A comparable picture of an object's numbers and structure (arrays, numbers, dicts), callables skipped."""
    seen = set() if seen is None else seen
    if id(obj) in seen or depth > 6:
        return "<seen>"
    if isinstance(obj, np.ndarray):
        return ("array", obj.shape, obj.dtype.str, obj.tobytes())
    if isinstance(obj, (int, float, complex, str, bool, type(None), np.generic)):
        return obj
    if isinstance(obj, dict):
        seen = seen | {id(obj)}
        return tuple((str(k), digest(v, depth + 1, seen)) for k, v in obj.items())
    if isinstance(obj, (list, tuple)):
        seen = seen | {id(obj)}
        return tuple(digest(v, depth + 1, seen) for v in obj)
    if callable(obj) or inspect.ismodule(obj):
        return "<callable>"
    if hasattr(obj, "__dict__"):
        seen = seen | {id(obj)}
        return (type(obj).__name__, tuple((k, digest(v, depth + 1, seen)) for k, v in sorted(vars(obj).items())
                                           if k not in IGNORED_ATTRIBUTES))
    return repr(type(obj))


# Attributes a run sets by design (the last trajectory) or machinery reports separately (the compile cache)
# own_solver_info: a plant fills its time-constant hint on first read (both sides), a memo, not an equation path
IGNORED_ATTRIBUTES = {"traj", "compiled_cache", "_compiled", "_compiled_cache", "own_solver_info"}


###############################################################################
# 1. Every object a System
###############################################################################


def objects_of_the_requirements():
    """Every kind of object the examples and course notebooks build, by name."""
    from minilink import (
        Demux,
        Error,
        Integrator,
        Mux,
        StateFeedback,
        Step,
        Sum,
        TransferFunction,
        WhiteNoise,
    )
    from minilink.blocks.step import UnitDelay

    objects = {f"plant {name}": plant for name, plant in lib.catalog_plants()}

    plant = Pendulum()
    objects.update({
        "block Gain": Gain(2.0),
        "block Saturation": Saturation(-1.0, 1.0),
        "block Sum": Sum(),
        "block Error": Error(),
        "block Mux": Mux(),
        "block Demux": Demux(),
        "block Step": Step(),
        "block Sine": Sine(),
        "block WhiteNoise": WhiteNoise(),
        "block Integrator": Integrator(),
        "block TransferFunction": TransferFunction([1.0], [1.0, 2.0, 1.0]),
        "block UnitDelay": UnitDelay(),
        "law PID": PID(Kp=5.0, Ki=1.0, Kd=1.0),
        "law StateFeedback": StateFeedback(np.array([[1.0, 2.0]])),
        "law lqr(Pendulum)": minilink.lqr(plant, np.eye(2), np.eye(1)),
        "diagram pid @ plant": PID(Kp=5.0) @ Pendulum(),
        "diagram a >> b": lti(2, 1, 1) >> lti(3, 1, 1),
        "diagram a + b": lti(2, 1, 1) + lti(3, 1, 1),
        "diagram feedback(a)": feedback(lti(2, 1, 1)),
        "view pid % 0.01": PID(Kp=5.0) % 0.01,
        "loop (pid % 0.01) @ plant": (PID(Kp=5.0) % 0.01) @ Pendulum(),
        "view discretize(plant)": minilink.discretize(Pendulum(), 0.1),
        "step diagram delay >> delay": UnitDelay() >> UnitDelay(),
        "linearized model": Pendulum().linearize(),
    })
    try:
        from minilink import lqg

        cart = minilink.catalog.CartPole()
        objects["law lqg(CartPole)"] = lqg(cart, np.eye(4), np.eye(1), np.eye(4), np.eye(4))
    except Exception as exc:  # noqa: BLE001 - its construction is a result too
        objects["law lqg(CartPole)"] = f"{type(exc).__name__}: {exc}"
    try:
        from minilink import MLP

        objects["block MLP"] = MLP(2, 1)
    except Exception as exc:  # noqa: BLE001
        objects["block MLP"] = f"{type(exc).__name__}: {exc}"
    return objects


def every_object_a_system():
    objects = objects_of_the_requirements()
    built = {k: v for k, v in objects.items() if v is not None and not isinstance(v, str)}
    not_built = {k: v for k, v in objects.items() if isinstance(v, str)}
    not_system = [k for k, v in built.items() if not isinstance(v, System)]
    lib.record("1a every object of the requirements is a System", not not_system,
               objects=len(built), not_system=not_system, not_built=not_built)

    # On the prototype, the System every plant inherits is the integrated one (one class, not two)
    bases = sorted({cls.__module__ for v in built.values() for cls in type(v).__mro__ if cls.__name__ == "System"})
    lib.record("1b one System class under every object", len(bases) == 1, modules=bases)

    # The step algebra: a clock from outside makes a step system; step operands compose to step diagrams
    from minilink.blocks.step import UnitDelay

    loop = (PID(Kp=5.0) % 0.01) @ Pendulum()
    chain = UnitDelay() >> UnitDelay()
    clocked_chain = (Gain(2.0) % 0.1) >> (Gain(3.0) % 0.1)
    closed = {
        "pid % dt is a StepSystem": isinstance(PID(Kp=5.0) % 0.01, StepSystem),
        "(pid % dt) @ plant is a StepSystem": isinstance(loop, StepSystem),
        "delay >> delay is a StepSystem": isinstance(chain, StepSystem),
        "(g % dt) >> (g % dt) is a StepSystem": isinstance(clocked_chain, StepSystem),
        "pid @ plant is a DynamicSystem": isinstance(PID(Kp=5.0) @ Pendulum(), DynamicSystem),
        "pid @ plant is not a StepSystem": not isinstance(PID(Kp=5.0) @ Pendulum(), StepSystem),
    }
    try:
        UnitDelay() @ Pendulum()
        closed["tick law @ continuous plant refused"] = False
    except (TypeError, ValueError):
        closed["tick law @ continuous plant refused"] = True
    lib.record("1c the step algebra closed beside the continuous one", all(closed.values()), **closed)

    # A flow diagram built by hand refuses a tick law: the two algebras meet only through a clock
    from minilink import Integrator

    diagram = DiagramSystem()
    diagram.add_subsystem(Integrator(), "plant")
    try:
        diagram.add_subsystem(UnitDelay(), "delay")
        refused = False
        try:
            x = np.ones(diagram.n)
            rate = np.asarray(diagram.f(x, np.zeros(diagram.m), 0.0)).tolist()
        except Exception as exc:  # noqa: BLE001
            rate = f"{type(exc).__name__}: {exc}"[:120]
    except (TypeError, ValueError):
        refused, rate = True, "refused at add_subsystem"
    lib.record("1d a hand-built flow diagram refuses a tick law", refused, f_of_the_mixed_diagram=rate)


###############################################################################
# 2. Purity on the equation paths
###############################################################################


def pure_call(fn, args_a, args_b):
    """``fn(a)``, ``fn(a)``, ``fn(b)``, ``fn(a)``: the same bits every time, no argument moved."""
    copies = [copy.deepcopy(a) for a in args_a]
    first = np.asarray(fn(*args_a), dtype=float)
    second = np.asarray(fn(*args_a), dtype=float)
    fn(*args_b)
    third = np.asarray(fn(*args_a), dtype=float)
    same = first.tobytes() == second.tobytes() == third.tobytes()
    untouched = all(digest(a) == digest(c) for a, c in zip(args_a, copies))
    return same and untouched


def purity_of_the_plants():
    impure, moved, errors = [], [], {}
    for name, plant in lib.catalog_plants():
        if isinstance(plant, str):
            continue
        try:
            before = digest(plant)
            xa, ua = lib.sample_point(plant, RNG)
            xb, ub = lib.sample_point(plant, RNG)
            ok = pure_call(plant.f, (xa, ua, 0.3), (xb, ub, 1.7))
            for port in plant.outputs.values():
                ok &= pure_call(lambda x, u, t, port=port: port.compute(x, u, t, None), (xa, ua, 0.3), (xb, ub, 1.7))
            if not ok:
                impure.append(name)
            if digest(plant) != before:
                moved.append(name)
        except Exception as exc:  # noqa: BLE001
            errors[name] = f"{type(exc).__name__}: {exc}"[:120]
    lib.record("2a every plant's f and outputs: same bits, no argument or attribute moved",
               not impure and not moved, impure=impure, attributes_moved=moved, errors=errors)


def purity_of_blocks_and_objects():
    from minilink import Sum, TransferFunction, WhiteNoise

    cases = {
        "Saturation.h": (Saturation(-0.5, 0.5), "h"),
        "Gain.h": (Gain(np.array([[1.0, 2.0]]), dim=2), "h"),
        "Sum.h": (Sum(), "h"),
        "PID.f": (PID(Kp=5.0, Ki=1.0, Kd=1.0), "f"),
        "PID.h": (PID(Kp=5.0, Ki=1.0, Kd=1.0), "h"),
        "TransferFunction.f": (TransferFunction([1.0], [1.0, 2.0, 1.0]), "f"),
        "WhiteNoise.h": (WhiteNoise(), "h"),
        "Sine.h": (Sine(omega=3.0), "h"),
    }
    results = {}
    for name, (block, method) in cases.items():
        before = digest(block)
        xa, ua = lib.sample_point(block, RNG)
        xb, ub = lib.sample_point(block, RNG)
        try:
            ok = pure_call(getattr(block, method), (xa, ua, 0.3), (xb, ub, 1.7)) and digest(block) == before
        except Exception as exc:  # noqa: BLE001
            ok = f"{type(exc).__name__}: {exc}"[:100]
        results[name] = ok

    # The mathematical objects' equation methods
    from minilink.core.costs import QuadraticCost
    from minilink.core.sets import BoxSet

    box = BoxSet(-np.ones(2), np.ones(2))
    cost = QuadraticCost(np.eye(2), np.eye(1))
    x_a, x_b, u_a = np.array([0.3, -2.0]), np.array([0.1, 0.2]), np.array([0.4])
    results["BoxSet.margin"] = pure_call(box.margin, (x_a, 0.0), (x_b, 0.0))
    results["QuadraticCost.g"] = pure_call(cost.g, (x_a, u_a, 0.0), (x_b, u_a, 0.0))
    results["QuadraticCost.h"] = pure_call(cost.h, (x_a, 0.0), (x_b, 0.0))
    if not NUMPY_ONLY:
        import jax

        from minilink.core.distributions import Gaussian

        law = Gaussian(np.zeros(2), np.ones(2))
        key = jax.random.PRNGKey(3)
        results["Gaussian.sample(key)"] = pure_call(law.sample, (key,), (jax.random.PRNGKey(4),))
    lib.record("2b blocks and math objects: same bits, no argument or attribute moved",
               all(v is True for v in results.values()), **results)


def purity_under_jit():
    """A hidden state shows under ``jit``: the traced value is frozen at the first call. Each plant jitted against NumPy."""
    if NUMPY_ONLY:
        return
    worst, name_of_worst, errors = 0.0, "", {}
    for name, plant in lib.catalog_plants():
        if isinstance(plant, str) or plant.n > 100:
            continue
        try:
            jitted = compiled_f(plant, "jax")
            plain = compiled_f(plant, "numpy")
            for _ in range(5):
                x, u = lib.sample_point(plant, RNG)
                t = float(RNG.random())
                gap = float(np.max(np.abs(jitted(x, u, t) - plain(x, u, t)) / (1.0 + np.abs(plain(x, u, t)))))
                if gap > worst:
                    worst, name_of_worst = gap, name
        except Exception as exc:  # noqa: BLE001
            errors[name] = f"{type(exc).__name__}: {exc}"[:120]
    lib.record("2c every plant's jitted f against NumPy at 5 points (relative)", worst < 1e-9 and not errors,
               worst=worst, at=name_of_worst, errors=errors)


class SpringCart(DynamicSystem):
    """``ẍ = u − k x``."""

    def __init__(self, spring):
        super().__init__(2, input_dim=1, output_dim=2)
        self.params = {"spring": spring}
        self.x0 = np.array([1.0, 0.0])

    def f(self, x, u, t=0.0, params=None):
        params = self.params if params is None else params
        xp = minilink.core.backends.array_module(x, u)

        k = params["spring"]["k"]

        dx = xp.stack([x[1], u[0] - k * x[0]])

        return dx


class SpringLaw(System):
    """``u = −k y₀``, a law holding the cart's spring."""

    def __init__(self, spring):
        super().__init__()
        self.params = {"spring": spring}
        self.add_input_port("y", dim=2)
        self.add_output_port("u", dim=1, function=self.law, dependencies=("y",))

    def law(self, x, u, t=0.0, params=None):
        params = self.params if params is None else params
        xp = minilink.core.backends.array_module(x, u)

        k = params["spring"]["k"]

        u_cmd = xp.stack([-k * u[0]])

        return u_cmd


def cached_compile_never_changes_an_answer():
    """A diagram's ``f`` after its blocks' ``params`` are rebound equals a fresh diagram's.

    Under the round-2 pick (an assignment rebinds) the law keeps ``k = 1`` and the cart reads
    ``k = 3``: ``ẍ = −1·x − 3·x = −4``. Today's ruling (an assignment writes in place) gives
    ``k = 3`` at both: ``ẍ = −6``. Either way a cached compile must give what a fresh one gives.
    """
    x = np.array([1.0, 0.0])
    spring = {"k": 1.0}
    cart, law = SpringCart(spring), SpringLaw(spring)
    loop = law @ cart
    first = float(loop.f(x, np.zeros(loop.m))[1])  # the compile is cached here
    cart.params = {"spring": {"k": 3.0}}
    try:
        after = float(loop.f(x, np.zeros(loop.m))[1])
    except Exception as exc:  # noqa: BLE001
        after = f"{type(exc).__name__}: {exc}"[:160]
    fresh_loop = law @ cart
    fresh = float(fresh_loop.f(x, np.zeros(fresh_loop.m))[1])
    lib.record("2d a cached compile gives a fresh compile's answer after a params rebind", after == fresh,
               before_rebind=first, cached=after, fresh=fresh)

    # The reverse: two blocks built apart, then made to share by assignment
    cart2, law2 = SpringCart({"k": 1.0}), SpringLaw({"k": 1.0})
    loop2 = law2 @ cart2
    loop2.f(x, np.zeros(loop2.m))
    cart2.params = law2.params
    law2.params["spring"]["k"] = 2.0
    try:
        after2 = float(loop2.f(x, np.zeros(loop2.m))[1])
    except Exception as exc:  # noqa: BLE001
        after2 = f"{type(exc).__name__}: {exc}"[:160]
    fresh2 = float((law2 @ cart2).f(x, np.zeros(loop2.m))[1])
    lib.record("2e a cached compile gives a fresh compile's answer after two blocks are made to share",
               after2 == fresh2, cached=after2, fresh=fresh2)


###############################################################################
# 3. Compositional closure
###############################################################################


def closure_linear(backend):
    a, b = lti(2, 1, 1, seed=1), lti(3, 1, 1, seed=2, D=True)
    A1, B1, C1, D1 = mats(a)
    A2, B2, C2, D2 = mats(b)
    gaps = {}

    # a >> b: ẋ₁ = A₁x₁ + B₁u, ẋ₂ = A₂x₂ + B₂(C₁x₁ + D₁u)
    d = a >> b
    s = slices(d)
    ia, ib = list(d.subsystems)

    def series_hand(x, u, t):
        x1, x2 = x[s[ia]], x[s[ib]]
        y1 = C1 @ x1 + D1 @ u
        return np.concatenate([A1 @ x1 + B1 @ u, A2 @ x2 + B2 @ y1])

    gaps["a >> b"] = gap_over_points(compiled_f(d, backend), series_hand, d.n, d.m)

    # a + b: side by side, the inputs left open read their nominal value (0)
    d = a + b
    s = slices(d)
    ia, ib = list(d.subsystems)

    def plus_hand(x, u, t):
        return np.concatenate([A1 @ x[s[ia]], A2 @ x[s[ib]]])

    gaps["a + b"] = gap_over_points(compiled_f(d, backend), plus_hand, d.n, d.m)

    # feedback(a): ẋ = A x + B (r − C x)
    d = feedback(a)
    s = slices(d)

    def feedback_hand(x, u, t):
        x1 = x[s["plant"]]
        return A1 @ x1 + B1 @ (u - C1 @ x1)

    gaps["feedback(a)"] = gap_over_points(compiled_f(d, backend), feedback_hand, d.n, d.m)

    # a @ b, a an error-driven compensator: ż = A₁z + B₁(r − y), u = C₁z, ẋ = A₂x + B₂u, y = C₂x + D₂u
    d = a @ b
    s = slices(d)

    def loop_hand(x, r, t):
        z, xp = x[s["controller"]], x[s["plant"]]
        u = C1 @ z  # D₁ = 0: no algebraic loop through D₂
        y = C2 @ xp + D2 @ u
        return np.concatenate([A1 @ z + B1 @ (r - y), A2 @ xp + B2 @ u])

    gaps["a @ b"] = gap_over_points(compiled_f(d, backend), loop_hand, d.n, d.m)
    return gaps


class SwingLaw(System):
    """``u = −k₁ sin(θ) − k₂ θ̇``, read off the pendulum's ``y = [θ, θ̇]``."""

    def __init__(self):
        super().__init__()
        self.params = {"k1": 3.0, "k2": 0.7}
        self.add_input_port("y", dim=2)
        self.add_output_port("u", dim=1, function=self.law, dependencies=("y",))

    def law(self, x, u, t=0.0, params=None):
        params = self.params if params is None else params
        xp = minilink.core.backends.array_module(x, u)

        k1 = params["k1"]
        k2 = params["k2"]

        u_cmd = xp.stack([-k1 * xp.sin(u[0]) - k2 * u[1]])

        return u_cmd


def closure_nonlinear(backend):
    gaps = {}
    plant = Pendulum()
    law = SwingLaw()
    sat = Saturation(-0.8, 0.8)

    def law_hand(y):
        return np.array([-3.0 * np.sin(y[0]) - 0.7 * y[1]])

    # law @ plant: ẋ = f(x, κ(x))
    d = law @ plant
    s = slices(d)
    gaps["law @ Pendulum"] = gap_over_points(
        compiled_f(d, backend), lambda x, u, t: plant.f(x[s["plant"]], law_hand(x[s["plant"]]), t), d.n, d.m)

    # law @ (sat >> plant): the plant box nested under "plant"; ẋ = f(x, clip(κ(x)))
    d = law @ (sat >> plant)
    s = slices(d)
    gaps["law @ (sat >> Pendulum), plant box nested"] = gap_over_points(
        compiled_f(d, backend),
        lambda x, u, t: plant.f(x[s["plant"]], np.clip(law_hand(x[s["plant"]]), -0.8, 0.8), t), d.n, d.m)

    # closed_loop(law, plant, reference=False, disturbance=True): u_p = κ(x) + d
    d = closed_loop(law, plant, reference=False, disturbance=True)
    s = slices(d)
    gaps["closed_loop(disturbance=True), the Sum insertion"] = gap_over_points(
        compiled_f(d, backend), lambda x, u, t: plant.f(x[s["plant"]], law_hand(x[s["plant"]]) + u, t), d.n, d.m)

    # Sine >> (law @ (sat >> plant)) is refused (the loop reads no r); a nested diagram by hand instead:
    # outer = [source r(t) = 0.3 sin 2t; box = PID-like error loop]; two levels of boxes
    inner = Gain(np.array([[2.0]])) @ (sat >> plant.__class__())
    outer = DiagramSystem()
    outer.add_subsystem(Sine(amplitude=0.3, omega=2.0, port="r"), "source")
    outer.add_subsystem(inner, "loop")
    outer.connect("source", "r", "loop", "r")
    outer.add_subsystem(Gain(np.array([[1.0, 0.0]]), dim=2), "probe")
    outer.connect("loop", "y", "probe", "u")
    s = slices(outer)
    inner_slices = {sid: slice(*inner.state_index[sid]) for sid in inner.subsystems}
    p2 = inner.subsystems["plant"]
    plant_in_box = p2.subsystems[next(i for i, b in p2.subsystems.items() if b.n)] if hasattr(p2, "subsystems") else p2

    def nested_hand(x, u, t):
        xl = x[s["loop"]][inner_slices["plant"]]
        r = 0.3 * np.sin(2.0 * t)
        e = r - xl[0]
        return plant_in_box.f(xl, np.clip(np.array([2.0 * e]), -0.8, 0.8), t)

    try:
        gaps["source >> (gain @ (sat >> plant)) inside an outer diagram, two levels"] = gap_over_points(
            compiled_f(outer, backend), nested_hand, outer.n, outer.m)
    except Exception as exc:  # noqa: BLE001
        gaps["source >> (gain @ (sat >> plant)) inside an outer diagram, two levels"] = \
            f"{type(exc).__name__}: {exc}"[:200]
    return gaps


def closure_sampled(backend):
    """``(law % Δ) @ plant`` against the hand loop: κ read and held at t_k, the plant by S RK4 substeps."""
    from minilink.core.discrete.sampled_system import sampled_substeps

    plant, law = Pendulum(), SwingLaw()
    dt = 0.1
    loop = (law % dt) @ plant
    S = sampled_substeps(plant, dt)
    ev = loop.compile(backend=backend)
    s = slices(loop)
    x = np.asarray(ev.x0 if hasattr(ev, "x0") else loop.x0, float).copy()
    x[s["plant"]] = [1.0, 0.0]
    xp_ = x[s["plant"]].copy()
    worst = 0.0
    for k in range(100):
        if SIDE.startswith("integrated"):
            x = np.asarray(ev.step(x, None, k, None, substeps=S))
        else:
            x = np.asarray(ev.step(x, np.zeros(loop.m), k, None))
        u = np.array([-3.0 * np.sin(xp_[0]) - 0.7 * xp_[1]])
        h = dt / S
        for j in range(S):
            tau = k * dt + j * h
            k1 = plant.f(xp_, u, tau)
            k2 = plant.f(xp_ + 0.5 * h * k1, u, tau + 0.5 * h)
            k3 = plant.f(xp_ + 0.5 * h * k2, u, tau + 0.5 * h)
            k4 = plant.f(xp_ + h * k3, u, tau + h)
            xp_ = xp_ + h / 6 * (k1 + 2 * k2 + 2 * k3 + k4)
        worst = max(worst, float(np.max(np.abs(x[s["plant"]] - xp_))))
    return {f"(law % {dt}) @ plant, 100 ticks, S={S}": worst}


def closure_multi_rate():
    """A slow source on its own clock feeding a fast sampled loop, against the hand loop.

    ``r_j = 0.5 sin(3 t_j)`` read and held every 0.06 s; ``u_k = 4 (r − θ)`` read and held every
    0.02 s; the pendulum by RK4 substeps inside each 0.02 s period. A block reads, at an instant,
    the values its sources take at that instant.
    """
    from minilink.core.discrete.sampled_system import sampled_substeps

    plant, law = Pendulum(), Gain(np.array([[4.0]]))
    name = "multi-rate (0.06 s source, 0.02 s law), 60 ticks"
    try:
        loop = (law % 0.02) @ plant
        diagram = loop.__class__()
        diagram.add_subsystem(Sine(amplitude=0.5, omega=3.0, port="r") % 0.06, "source")
        diagram.add_subsystem(loop, "loop")
        diagram.connect("source", "r", "loop", "r")
        ev = diagram.compile(backend="numpy")
    except Exception as exc:  # noqa: BLE001
        return {name: f"{type(exc).__name__}: {exc}"[:200]}
    S = sampled_substeps(plant, 0.02)
    s = slices(diagram)
    x = np.asarray(diagram.x0, float).copy()
    xp_ = np.array(plant.x0, float)
    r, worst = 0.0, 0.0
    for k in range(60):
        x = np.asarray(ev.step(x, np.zeros(diagram.m), k, None))
        t_k = 0.02 * k
        if k % 3 == 0:
            r = 0.5 * np.sin(3.0 * t_k)
        u = np.array([4.0 * (r - xp_[0])])
        h = 0.02 / S
        for j in range(S):
            tau = t_k + j * h
            k1 = plant.f(xp_, u, tau)
            k2 = plant.f(xp_ + 0.5 * h * k1, u, tau + 0.5 * h)
            k3 = plant.f(xp_ + 0.5 * h * k2, u, tau + 0.5 * h)
            k4 = plant.f(xp_ + h * k3, u, tau + h)
            xp_ = xp_ + h / 6 * (k1 + 2 * k2 + 2 * k3 + k4)
        inner = slice(*diagram.subsystems["loop"].state_index["plant"])
        worst = max(worst, float(np.max(np.abs(x[s["loop"]][inner] - xp_))))
    return {name: worst}


def compositional_closure():
    for backend in backends():
        gaps = {**closure_linear(backend), **closure_nonlinear(backend)}
        numeric = [v for v in gaps.values() if isinstance(v, float)]
        lib.record(f"3a continuous operators, composite f against the hand equation ({backend}, {N_POINTS} points)",
                   len(numeric) == len(gaps) and max(numeric) < 1e-12, **gaps)
        try:
            sampled = closure_sampled(backend)
            lib.record(f"3b sampled loop against the hand loop ({backend})", max(sampled.values()) < 1e-12, **sampled)
        except Exception as exc:  # noqa: BLE001
            lib.record(f"3b sampled loop against the hand loop ({backend})", False,
                       error=f"{type(exc).__name__}: {exc}"[:200])
    multi = closure_multi_rate()
    lib.record("3c multi-rate loop against the hand loop", all(isinstance(v, float) and v < 1e-12
                                                                for v in multi.values()), **multi)


###############################################################################
# 4. The continuous contract primary
###############################################################################


def continuous_contract():
    # f's signature is a rate's: (x, u, t, params), no step size, no tick
    with_step = []
    for name, plant in lib.catalog_plants():
        if isinstance(plant, str):
            continue
        names = list(inspect.signature(plant.f).parameters)
        if names[:2] != ["x", "u"] or any(p in names for p in ("dt", "k", "h", "dt_s")):
            with_step.append((name, names))
    lib.record("4a every plant's f is a rate: f(x, u, t, params), no step or tick", not with_step,
               offenders=with_step)

    # A clock applied from outside leaves the block untouched: the same class, the same f
    law, plant = SwingLaw(), Pendulum()
    before_law, before_plant = digest(law), digest(plant)
    x, u = np.array([0.4, -0.2]), np.array([0.3])
    f_before = plant.f(x, u, 0.1)
    loop = (law % 0.01) @ plant
    loop.compute_trajectory(0.2)
    view = minilink.discretize(plant, 0.05)
    view.step(x, u, 0)
    untouched = {
        "law unchanged": digest(law) == before_law,
        "plant unchanged": digest(plant) == before_plant,
        "plant.f bits unchanged": plant.f(x, u, 0.1).tobytes() == f_before.tobytes(),
        "plant class unchanged": type(plant) is Pendulum,
        "the loop is a StepSystem, the plant is not": isinstance(loop, StepSystem) and not isinstance(plant,
                                                                                                         StepSystem),
    }
    lib.record("4b a clock from outside leaves the block's f untouched", all(untouched.values()), **untouched)

    # f is the instantaneous rate: (φ_h(x) − x)/h → F(x) at order h (RK4 over one step h of the composite)
    d = SwingLaw() @ (Saturation(-0.8, 0.8) >> Pendulum())
    ev = d.compile(backend="numpy")
    x = np.zeros(d.n)
    x[slices(d)["plant"]] = [0.9, -0.4]
    F = np.asarray(ev.f(x, np.zeros(d.m), 0.0, None))
    errors, rk, tuples = {}, {}, []
    for solver, hs, out in (("euler", (1e-2, 1e-3, 1e-4), errors), ("rk4", (1e-2, 1e-3, 1e-4), rk)):
        for h in hs:
            if SIDE.startswith("integrated"):
                x_next = ev.step(x, np.zeros(d.m), 0, None, dt=h, solver=solver)
            else:
                x_next = ev.step(x, np.zeros(d.m), 0.0, None, dt=h, solver=solver)
            if isinstance(x_next, tuple):  # the prototype's continuous step returns (x⁺, Δc)
                tuples.append(solver)
                x_next = x_next[0]
            out[f"h={h:g}"] = float(np.max(np.abs((np.asarray(x_next) - x) / h - F)))
    # Euler's quotient is F itself (rounding only); RK4's departs from F at order h (ratio 10 per decade)
    order = rk["h=0.01"] / rk["h=0.001"]
    lib.record("4c the composite's f is the rate its step integrates: (φ_h − x)/h − F",
               errors["h=0.0001"] < 1e-9 and 8.0 < order < 12.0, euler=errors, rk4=rk, rk4_ratio_per_decade=order)
    lib.record("4c' Compiled.step on a continuous system returns the state x⁺", not tuples,
               returned_a_tuple_for=sorted(set(tuples)))

    # The run is the ODE's, not the solver's: scipy against RK4 at a fine step, the same closed loop
    loop = SwingLaw() @ Pendulum()
    loop.x0 = np.concatenate([np.zeros(loop.n - 2), [1.0, 0.0]]) if loop.n > 2 else np.array([1.0, 0.0])
    traj_scipy = loop.compute_trajectory(3.0, solver="scipy")
    traj_rk4 = loop.compute_trajectory(3.0, solver="rk4", dt=1e-3)
    gap = float(np.max(np.abs(traj_scipy.x[:, -1] - traj_rk4.x[:, -1])))
    lib.record("4d the closed loop's run is the ODE's: scipy (its default tolerances) against RK4 at 1 ms, final state",
               gap < 1e-3, gap=gap)

    # A continuous composite stays continuous: its class and (prototype) its compile's kind
    d = SwingLaw() @ Pendulum()
    kind = getattr(d.compile(backend="numpy"), "kind", "n/a (today: no kind)")
    lib.record("4e a composite of continuous blocks is a continuous System",
               isinstance(d, DynamicSystem) and not isinstance(d, StepSystem) and kind in ("continuous",
                                                                                           "n/a (today: no kind)"),
               cls=type(d).__name__, kind=kind)


if __name__ == "__main__":
    for test in (every_object_a_system, purity_of_the_plants, purity_of_blocks_and_objects, purity_under_jit,
                 cached_compile_never_changes_an_answer, compositional_closure, continuous_contract):
        try:
            test()
        except Exception as exc:  # noqa: BLE001 - a check that errors is a failed check
            import traceback

            lib.record(test.__name__, False, error=f"{type(exc).__name__}: {exc}"[:300])
            traceback.print_exc()
    lib.save(__file__)
