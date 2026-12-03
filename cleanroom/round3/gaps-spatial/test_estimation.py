"""The estimation prototype against today's ``minilink.estimation``, and the discrete filter's slot.

    MINILINK_HEADLESS=1 PYTHONPATH=$PWD python cleanroom/round3/gaps-spatial/test_estimation.py

1. ``examples/cartpole_lqg.py``: the Kalman observer (``L``, poles, labels, print) and the
   noisy closed loop with each observer: the run's bytes;
2. the same example's LQG Monte Carlo (200 trials, JAX) with ``lqg`` building each observer;
3. GRO501 ``numpy_linear_systems`` (C5.1): ``kalman_gain`` and ``kalman`` on ``SingleMass``,
   the printed observer;
4. the drift (bafb61503): a measured pendulum linearized off its equilibrium, ``L = 0``, the
   observer's ``dx̂`` equals the model's at its own point;
5. the duality: ``kalman_gain(A, C, Q_n, R_n) = lqr_gain(Aᵀ, Cᵀ, Q_n, R_n)ᵀ``;
6. the discrete filter (GRO860 notes): its gain is the fixed point of the notes' recursion;
   its step and output equal the notes' prediction and correction run by hand on a seeded
   noisy double integrator; its step traces under ``jax.jit``; and it closes a sampled loop
   in minilink with a gain.
"""

import json
import sys
import time
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

from prototype import estimation as proto  # noqa: E402

import minilink as ml  # noqa: E402
import minilink.estimation.design as today_design  # noqa: E402
from minilink import estimation as today  # noqa: E402

RESULTS = {}


def record(name, value):
    RESULTS[name] = value
    print(f"{name}: {value}")


X_UP = np.array([0.0, np.pi, 0.0, 0.0])


def lqg_setup():
    plant = ml.NoisyCartPole()
    plant.x0 = np.array([-0.5, np.pi + 0.2, 0.0, 0.0])
    w, v = 1e-2, 1e-4
    B_w = plant.jacobian("f", "d", X_UP)
    Q_n = w * B_w @ B_w.T + 1e-9 * np.eye(4)
    R_n = v * np.eye(4)
    return plant, w, v, Q_n, R_n


def case_lqg_loop():
    out, runs = {}, {}
    for name, lib in (("today", today), ("proto", proto)):
        plant, w, v, Q_n, R_n = lqg_setup()
        gain = ml.lqr(plant, np.diag([1.0, 10.0, 1.0, 1.0]), np.array([[0.1]]), x_bar=X_UP)
        observer = lib.kalman(plant, Q_n, R_n, x_bar=X_UP)
        loop = ml.closed_loop(
            gain, plant, observer=observer,
            disturbance=ml.WhiteNoise(1, psd=w, seed=1), noise=ml.WhiteNoise(4, psd=v, seed=2),
        )
        traj = loop.compute_trajectory(tf=8.0)
        runs[name] = (np.asarray(traj.x), observer.params["L"], np.sort_complex(observer.poles), list(observer.state.labels), str(observer))
    a, b = runs["today"], runs["proto"]
    out["run identical"] = bool(np.array_equal(a[0], b[0]))
    out["L identical"] = bool(np.array_equal(a[1], b[1]))
    out["poles identical"] = bool(np.array_equal(a[2], b[2]))
    out["labels identical"] = a[3] == b[3]
    out["print identical"] = a[4] == b[4]
    record("1 cartpole_lqg: observer and noisy loop", out)


def case_lqg_monte_carlo():
    out = {}
    original = today_design.kalman
    for name, kalman in (("today", original), ("proto", proto.kalman)):
        today_design.kalman = kalman  # lqg imports kalman from this module at call time
        plant, w, v, Q_n, R_n = lqg_setup()
        Q, R = np.diag([1.0, 10.0, 1.0, 1.0]), np.array([[0.1]])
        cost = ml.QuadraticCost.from_system(plant, Q=Q, R=np.diag([0.1, 0.0, 0.0, 0.0, 0.0, 0.0]), x_bar=X_UP)
        problem = ml.PlanningProblem(
            plant, x0=plant.x0, cost=cost, horizon=8.0,
            disturbances={
                "d": ml.WhiteNoise(1, psd=w, sample_period=0.01, seed=1),
                "n": ml.WhiteNoise(4, psd=v, sample_period=0.01, seed=2),
            },
        )
        compensator = ml.control.lqg(plant, Q, R, Q_n, R_n, x_bar=X_UP)
        t0 = time.perf_counter()
        runs = problem.evaluate(compensator, dt=0.01, backend="jax", n_trials=200, key=1)
        out[f"{name} seconds (one run, cold)"] = round(time.perf_counter() - t0, 1)
        out[f"{name} mean cost"] = float(runs.mean) if hasattr(runs, "mean") else str(runs)
    today_design.kalman = original
    out["identical"] = out["today mean cost"] == out["proto mean cost"]
    record("2 cartpole_lqg: LQG Monte Carlo, 200 trials, JAX", out)


def case_gro501():
    out = {}
    plant = ml.SingleMass(mass=1.0, k=4.0, b=1.0)
    A, C = plant.A(), plant.C()
    Qn, Rn = np.diag([0.1, 0.1]), np.array([[0.1]])
    out["kalman_gain identical"] = bool(np.array_equal(today.kalman_gain(A, C, Qn, Rn), proto.kalman_gain(A, C, Qn, Rn)))
    out["print identical"] = str(today.kalman(plant, Qn, Rn)) == str(proto.kalman(plant, Qn, Rn))
    poles = [-3.0, -4.0]
    out["luenberger identical"] = bool(np.array_equal(today.luenberger(plant, poles).params["L"], proto.luenberger(plant, poles).params["L"]))
    record("3 GRO501 numpy_linear_systems", out)


def case_drift():
    out = {}
    plant = ml.Pendulum()
    x_bar = np.array([np.pi / 2, 0.0])
    model = ml.linearize(plant, x_bar)
    for name, lib in (("today", today), ("proto", proto)):
        obs = lib.StateObserver(model, np.zeros((2, model.p)))
        u = np.concatenate([model.u_bar, model.y_bar])
        out[name] = np.asarray(obs.f(x_bar, u)).tolist()
    out["model f at its point"] = np.asarray(model.f(x_bar, model.u_bar)).tolist()
    out["identical"] = out["today"] == out["proto"] == out["model f at its point"]
    record("4 drift off an equilibrium (bafb61503)", out)


def case_duality():
    rng = np.random.default_rng(3)
    A = rng.normal(size=(4, 4))
    C = rng.normal(size=(2, 4))
    Q_n, R_n = np.eye(4), np.eye(2)
    L = proto.kalman_gain(A, C, Q_n, R_n)
    K = ml.lqr_gain(A.T, C.T, Q_n, R_n)
    record("5 duality", {"max_abs(L - Kᵀ)": float(np.max(np.abs(L - K.T)))})


def case_discrete():
    out = {}
    dt = 0.1
    A = np.array([[1.0, dt], [0.0, 1.0]])
    B = np.array([[0.5 * dt**2], [dt]])
    C = np.array([[1.0, 0.0]])
    Sigma_w = 1e-3 * B @ B.T + 1e-9 * np.eye(2)
    Sigma_v = np.array([[1e-2]])
    kf = proto.DiscreteKalmanFilter(A, B, C, Sigma_w, Sigma_v)
    L = kf.params["L"]

    # The notes' recursion, iterated from Σ⁻ = I
    S = np.eye(2)
    for _ in range(5000):
        Lk = S @ C.T @ np.linalg.inv(C @ S @ C.T + Sigma_v)
        S = A @ ((np.eye(2) - Lk @ C) @ S) @ A.T + Sigma_w
    out["gain vs the notes' recursion, max_abs"] = float(np.max(np.abs(L - Lk)))

    # A seeded noisy run: the notes' equations by hand, and the block
    rng = np.random.default_rng(4)
    x = np.array([1.0, 0.0])
    x_prior_hand = np.zeros(2)
    x_prior_block = np.zeros(2)
    worst = 0.0
    for k in range(200):
        u = np.array([-0.5 * x[0]])
        y = C @ x + rng.multivariate_normal(np.zeros(1), Sigma_v)
        # correction, then prediction
        x_post_hand = x_prior_hand + L @ (y - C @ x_prior_hand)
        x_prior_hand = A @ x_post_hand + B @ u
        uy = np.concatenate([u, y])
        x_post_block = kf.estimate(x_prior_block, uy, k)
        x_prior_block = kf.step(x_prior_block, uy, k)
        worst = max(worst, float(np.max(np.abs(x_post_hand - x_post_block))))
        x = A @ x + B @ u + rng.multivariate_normal(np.zeros(2), Sigma_w)
    out["block vs hand, 200 steps, max_abs"] = worst

    # Purity: the step traces
    import jax
    import jax.numpy as jnp

    step = jax.jit(lambda xp, uy: kf.step(xp, uy, 0, {k: jnp.asarray(v) for k, v in kf.params.items()}))
    out["jit step max_abs"] = float(np.max(np.abs(np.asarray(step(jnp.ones(2), jnp.array([0.1, 0.3]))) - kf.step(np.ones(2), np.array([0.1, 0.3])))))

    # In a minilink loop: the filter and a gain in a step box, on a clock, about the
    # continuous double integrator; against the same loop by hand
    from minilink.control import StateFeedback
    from minilink.core.discrete.step_diagram import StepDiagramSystem

    K = ml.place_gain(A, B, [0.8, 0.85])
    box = StepDiagramSystem()
    box.add_subsystem(kf, "observer")
    box.add_subsystem(StateFeedback(K), "controller")
    box.add_input_port("r", dim=2)
    box.add_input_port("y", dim=1)
    box.connect("input", "y", "observer", "y")
    box.connect("input", "r", "controller", "r")
    box.connect("observer", "x", "controller", "x")
    box.connect("controller", "u", "observer", "u")
    box.connect_new_output_port("controller", "u", "u")
    plant = ml.LTISystem(np.array([[0.0, 1.0], [0.0, 0.0]]), np.array([[0.0], [1.0]]), C, np.zeros((1, 1)))
    plant.x0 = np.array([1.0, 0.0])
    traj = ((box % dt) @ plant).compute_trajectory(tf=5.0)
    x_loop = np.asarray(traj.of("plant").x)[:, -1]
    x, x_prior = np.array([1.0, 0.0]), np.zeros(2)
    for _ in range(50):
        y = C @ x
        u = -K @ kf.estimate(x_prior, np.concatenate([[0.0], y]))
        x_prior = kf.step(x_prior, np.concatenate([u, y]))
        x = A @ x + B @ u
    out["sampled loop vs hand, final state max_abs"] = float(np.max(np.abs(x_loop - x)))
    record("6 discrete filter slot (GRO860 notes)", out)


if __name__ == "__main__":
    case_lqg_loop()
    case_gro501()
    case_drift()
    case_duality()
    case_discrete()
    if "--quick" not in sys.argv:
        case_lqg_monte_carlo()
    (HERE / "test_estimation.json").write_text(json.dumps(RESULTS, indent=1, default=str))
