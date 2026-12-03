"""Run the control and analysis requirement scripts through today's minilink and through the prototype, and compare.

Each requirement is the script's own sequence of calls into the area, with its own
numbers; everything outside the area (the plants, the operators, the simulator, the
problem and its evaluator, the trajectory optimizer) is today's minilink on both sides.
The numbers each side returns are printed side by side with the tolerance they are
held to. Run headless from the worktree's root:

    MINILINK_HEADLESS=1 MPLBACKEND=Agg PYTHONPATH=$PWD python cleanroom/control/run_requirements.py [name ...]
"""

import json
import sys
import time
import types
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

import prototype  # noqa: E402

import minilink  # noqa: E402
import minilink.analysis  # noqa: E402
import minilink.control  # noqa: E402
from minilink import (  # noqa: E402
    CartPole,
    DiagramSystem,
    InvertedPendulum,
    NoisyCartPole,
    Pendulum,
    PlanningProblem,
    QuadraticCost,
    Saturation,
    SingleMass,
    SingletonSet,
    TrajectoryOptimizationPlanner,
    TransferFunction,
    WhiteNoise,
    closed_loop,
)

# Tolerances: the relative error allowed, by what changes between the two sides
SAME_SCHEME = 1e-9  # the same equations and the same solver
DERIVATIVE = (
    1e-6  # central differences against forward-mode JAX, or two root refinements
)
INTEGRATED = 1e-4  # a law or a Riccati equation integrated by another scheme
SAMPLED = 0.10  # an estimate from samples drawn differently (the region of attraction)


###############################################################################
# The two sides
###############################################################################


def today():
    """Today's verbs, from the public facades."""
    names = {}
    for module in (minilink.analysis, minilink.control):
        names.update(
            {n: getattr(module, n) for n in dir(module) if not n.startswith("_")}
        )
    names["kalman"] = minilink.kalman
    names["kalman_gain"] = minilink.kalman_gain
    names["linearize"] = minilink.analysis.linearize
    return types.SimpleNamespace(name="today", **names)


def proto():
    """The prototype's verbs."""
    names = {n: getattr(prototype, n) for n in prototype.__all__}
    names["kalman_gain"] = minilink.kalman_gain  # estimation, outside the area
    return types.SimpleNamespace(name="prototype", **names)


###############################################################################
# The requirement scripts
###############################################################################


def pendulum_classical_control(M):
    """examples/pendulum_classical_control.py: equilibrium, transfer function, PID loop, margins, LQR, region."""
    out = {}
    plant = InvertedPendulum()
    plant.x0 = np.array([0.0, 0.0])
    x_down = np.array([np.pi, 0.0])

    x_eq = M.find_equilibrium(plant, x_guess=x_down)
    lin = M.linearize(plant, x_eq)
    out["x_eq"] = (x_eq, SAME_SCHEME)
    out["A"] = (lin.A(), DERIVATIVE)
    out["B"] = (lin.B(), DERIVATIVE)

    H = M.transfer_function(plant, x_bar=x_eq)
    out["H num"] = (H.numerator, DERIVATIVE)
    out["H den"] = (H.denominator, DERIVATIVE)
    M.plot_pzmap(H, show=False)
    M.plot_bode(H, show=False)
    M.plot_step_response(H, show=False)
    out["H step y(t), tf=10"] = (
        M.step_response(H, tf=10.0, n_samples=101)[1],
        SAME_SCHEME,
    )

    C = M.PID(Kp=10.0, Ki=10.0, Kd=20.0, tau=0.2)
    L = C >> H
    M.plot_root_locus(L, show=False)
    M.plot_bode(L, show=False)
    gm, pm, w_pc, w_gc = M.margins(L)
    out["margins pm, w_pc, w_gc"] = (np.array([pm, w_pc, w_gc]), DERIVATIVE)
    out["L bode at w"] = (
        np.concatenate(M.bode(L, w=[0.3, 1.0, 3.0, 10.0])[1:]),
        SAME_SCHEME,
    )
    out["L root locus at k"] = (
        roots_at(M.root_locus(L, gains=[0.1, 1.0, 10.0]), [0.1, 1.0, 10.0]),
        DERIVATIVE,
    )

    CL = C @ H
    zeros, poles, gain = M.pzmap(CL)
    out["CL poles"] = (np.sort_complex(poles), DERIVATIVE)
    out["CL zeros"] = (np.sort_complex(zeros), DERIVATIVE)
    out["CL gain"] = (np.array([gain]), DERIVATIVE)
    M.plot_pzmap(CL, show=False)
    M.plot_bode(CL, show=False)
    M.plot_step_response(CL, show=False)
    out["CL step y(t), tf=10"] = (
        M.step_response(CL, tf=10.0, n_samples=101)[1],
        SAME_SCHEME,
    )

    _, n_ctrb = M.controllability(plant, x_eq)
    _, n_obsv = M.observability(plant, x_eq)
    out["ranks"] = (np.array([n_ctrb, n_obsv]), 0.0)

    Q = np.diag([1.0, 0.01])
    R = np.diag([0.01])
    controller = M.lqr(plant, Q=Q, R=R, x_bar=x_eq)
    out["K"] = (controller.params["K"], DERIVATIVE)
    loop = controller @ plant
    plant.x0 = np.array([0.35, 0.2])
    traj = loop.compute_trajectory(tf=6.0)
    out["LQR loop x(6)"] = (traj.x[:, -1], INTEGRATED)

    plant.inputs["u"].lower = np.array([-10.0])
    plant.inputs["u"].upper = np.array([10.0])
    plant.state.lower = np.array([-4 * np.pi, -20.0])
    plant.state.upper = -plant.state.lower
    saturated = DiagramSystem()
    saturated.add_subsystem(M.lqr(plant, Q=Q, R=R, x_bar=x_eq), "controller")
    saturated.add_subsystem(Saturation(-10.0, 10.0), "limit")
    saturated.add_subsystem(plant, "plant")
    saturated.connect("plant", "y", "controller", "x")
    saturated.connect("controller", "u", "limit", "u")
    saturated.connect("limit", "y", "plant", "u")
    region = M.region_of_attraction(saturated, x_eq)
    out["region P"] = (np.asarray(region.params["P"]), DERIVATIVE)
    out["region level c"] = (np.array([float(region.params["level"])]), SAMPLED)
    M.plot_region_of_attraction(saturated, region, show=False)

    return out


def cartpole_lqg(M):
    """examples/cartpole_lqg.py: Jacobians, structure, LQR, Kalman, the noisy LQG loop, its Monte Carlo score."""
    out = {}
    x_up = np.array([0.0, np.pi, 0.0, 0.0])
    plant = NoisyCartPole()
    plant.x0 = np.array([-0.5, np.pi + 0.2, 0.0, 0.0])

    out["A (jacobian)"] = (M.jacobian(plant, of="f", wrt="x", x_bar=x_up), DERIVATIVE)
    out["B (jacobian)"] = (M.jacobian(plant, of="f", wrt="u", x_bar=x_up), DERIVATIVE)
    ss = M.linearize(plant, x_up)
    out["A (linearize)"] = (ss.A(), DERIVATIVE)
    ctrb, ctrb_rank = M.controllability(plant, x_up)
    obsv, obsv_rank = M.observability(plant, x_up)
    out["ctrb"] = (ctrb[:, :4], DERIVATIVE)
    out["obsv"] = (obsv, DERIVATIVE)
    out["ranks"] = (np.array([ctrb_rank, obsv_rank]), 0.0)

    w = 1e-2
    v = 1e-4
    B_w = M.jacobian(plant, "f", "d", x_up)
    out["B_w (port d)"] = (B_w, DERIVATIVE)
    Q_n = w * B_w @ B_w.T + 1e-9 * np.eye(4)
    R_n = v * np.eye(4)
    Q = np.diag([1.0, 10.0, 1.0, 1.0])
    R = np.array([[0.1]])

    gain = M.lqr(plant, Q, R, x_bar=x_up)
    observer = M.kalman(plant, Q_n, R_n, x_bar=x_up)
    out["K"] = (gain.params["K"], DERIVATIVE)
    out["L"] = (observer.params["L"], DERIVATIVE)

    loop = closed_loop(
        gain,
        plant,
        observer=observer,
        disturbance=WhiteNoise(1, psd=w, seed=1),
        noise=WhiteNoise(4, psd=v, seed=2),
    )
    traj = loop.compute_trajectory(tf=8.0)
    out["noisy loop x(8)"] = (traj.x[:, -1], INTEGRATED)

    cost = QuadraticCost.from_system(
        plant, Q=Q, R=np.diag([0.1, 0.0, 0.0, 0.0, 0.0, 0.0]), x_bar=x_up
    )
    problem = PlanningProblem(
        plant,
        x0=plant.x0,
        cost=cost,
        horizon=8.0,
        disturbances={
            "d": WhiteNoise(1, psd=w, sample_period=0.01, seed=1),
            "n": WhiteNoise(4, psd=v, sample_period=0.01, seed=2),
        },
    )
    compensator = M.lqg(plant, Q, R, Q_n, R_n, x_bar=x_up)
    runs = problem.evaluate(compensator, dt=0.01, backend="jax", n_trials=200, key=1)
    out["LQG Monte Carlo objective (200 trials, JAX)"] = (
        np.array([runs.objective]),
        INTEGRATED,
    )

    return out


def gro501_state_space_and_siso(M):
    """The GRO501 course notebooks numpy_state_space and siso_transfer_function_analysis."""
    out = {}

    # numpy_state_space: the mass-spring-damper k/m = 4, b/m = 1
    plant = SingleMass(mass=1.0, k=4.0, b=1.0)
    A, B, C = plant.A(), plant.B(), plant.C()
    zeros, poles, gain = M.pzmap(plant)
    out["pzmap poles"] = (np.sort_complex(poles), SAME_SCHEME)
    out["pzmap zeros, gain"] = (np.concatenate([zeros, [gain]]), SAME_SCHEME)
    Wc, rank_c = M.controllability(plant)
    Wo, rank_o = M.observability(plant)
    out["Wc, Wo"] = (np.concatenate([Wc.ravel(), Wo.ravel()]), SAME_SCHEME)
    out["ranks"] = (np.array([rank_c, rank_o]), 0.0)
    G = M.transfer_function(plant)
    out["G num, den"] = (
        np.concatenate([np.atleast_1d(G.numerator), np.atleast_1d(G.denominator)]),
        DERIVATIVE,
    )
    M.plot_pzmap(plant, show=False)
    poles_desired = np.array([-3.0, -3.5])
    out["place_gain"] = (M.place_gain(A, B, poles_desired), SAME_SCHEME)
    out["place K"] = (M.place(plant, poles_desired).params["K"], SAME_SCHEME)
    Q = np.diag([1.0, 1.0])
    R = np.array([[0.1]])
    out["lqr_gain"] = (M.lqr_gain(A, B, Q, R), SAME_SCHEME)
    Qn = np.diag([0.1, 0.1])
    Rn = np.array([[0.1]])
    out["kalman_gain"] = (M.kalman_gain(A, C, Qn, Rn), SAME_SCHEME)
    out["kalman L"] = (M.kalman(plant, Qn, Rn).params["L"], SAME_SCHEME)

    # siso_transfer_function_analysis: H = 1 / (m s² + b s + k), a PID, the loop
    H = TransferFunction([1.0], [10.0, 2.0, 10.0])
    M.plot_step_response(H, show=False)
    M.plot_pzmap(H, show=False)
    M.plot_bode(H, margins=False, show=False)
    out["H step y(t), tf=60"] = (
        M.step_response(H, tf=60.0, n_samples=121)[1],
        SAME_SCHEME,
    )
    out["H bode at w"] = (
        np.concatenate(M.bode(H, w=[0.1, 1.0, 10.0])[1:]),
        SAME_SCHEME,
    )
    C_pid = M.PID(Kp=1.0, Ki=1.0, Kd=1.0, tau=0.01)
    L = C_pid >> H
    locus = M.plot_root_locus(L, show=False)
    locus.axes.set_xlim(-1.5, 0.5)
    M.plot_bode(L, show=False)
    out["L margins pm, w_gc"] = (np.array(M.margins(L))[[1, 3]], DERIVATIVE)
    out["L root locus at k"] = (
        roots_at(M.root_locus(L, gains=[0.5, 2.0]), [0.5, 2.0]),
        DERIVATIVE,
    )
    CL = C_pid @ H
    M.plot_step_response(CL, show=False)
    M.plot_pzmap(CL, show=False)
    zeros, poles, gain = M.pzmap(CL)
    out["CL poles"] = (np.sort_complex(poles), DERIVATIVE)
    out["CL zeros"] = (np.sort_complex(zeros), DERIVATIVE)
    out["CL step y(t), tf=30"] = (
        M.step_response(CL, tf=30.0, n_samples=61)[1],
        SAME_SCHEME,
    )

    return out


def gro860_cartpole_lqr(M, reference):
    """The GRO860 course notebook cartpole_lqr, and examples/cartpole_swingup_trajopt.py's tracking law."""
    out = {}
    X_BAR = np.array([0.0, np.pi, 0.0, 0.0])
    U_BAR = np.array([0.0])
    Q = np.diag([1.0, 10.0, 1.0, 1.0])
    R = np.array([[1.0]])
    TF = 10.0

    plant = CartPole()
    lti = M.linearize(plant, x_bar=X_BAR, u_bar=U_BAR)
    out["A, B"] = (np.hstack([lti.A(), lti.B()]), DERIVATIVE)

    ctl_inf = M.lqr(lti, Q, R)
    out["K infinite"] = (ctl_inf.params["K"], DERIVATIVE)

    ctl_fin = M.lqr_finite_horizon(lti, Q, R, np.zeros((4, 4)), TF)
    ctl_fin.plot_gain_schedule(show=False)
    K_t = ctl_fin.params["K"]
    out["K finite at t = 0, 5"] = (
        np.concatenate([K_t[0].ravel(), K_t[len(K_t) // 2].ravel()]),
        INTEGRATED,
    )

    cost = QuadraticCost.from_system(plant, x_bar=X_BAR, u_bar=U_BAR, Q=Q, R=R)
    J = []
    for x0 in (
        [0.5, np.pi + 0.3, 0.0, 0.0],
        [-1.0, np.pi - 0.6, 0.0, 0.0],
        [0.0, np.pi + 1.0, 0.0, 0.0],
    ):
        for controller in (ctl_inf, ctl_fin):
            sim_plant = CartPole()
            sim_plant.x0 = np.array(x0)
            loop = controller @ sim_plant
            traj = loop.compute_trajectory(tf=TF, verbose=False)
            J.append(loop.compute_cost(cost, of=sim_plant, traj=traj))
    out["J infinite, finite at three starts"] = (np.array(J), INTEGRATED)

    # Along the swing-up plan, the same reference on both sides
    swing = CartPole()
    swing.inputs["u"].lower[0] = -10.0
    swing.inputs["u"].upper[0] = 10.0
    ctl_traj = M.lqr_trajectory(swing, reference, Q, R)
    K_traj = ctl_traj.params["K"]
    out["K along the plan at t = 0, T/2"] = (
        np.concatenate([K_traj[0].ravel(), K_traj[len(K_traj) // 2].ravel()]),
        INTEGRATED,
    )
    swing.x0 = np.array([0.5, 0.3, 0.0, 0.0])
    loop = ctl_traj @ swing
    traj = loop.compute_trajectory(tf=8.0, verbose=False)
    out["tracking loop x(8)"] = (traj.x[:, -1], INTEGRATED)

    return out


def pendulum_pid_autotuning(M):
    """examples/pendulum_pid_autotuning.py: ∂f/∂p, a digital PID compiled with the plant, its cost and its gradient in the gains."""
    import jax

    out = {}
    TF = 5.0
    DT = 0.01
    R_REF = 1.0
    plant = Pendulum()
    u_ss = (
        plant.params["m"] * plant.params["gravity"] * plant.params["l"] * np.sin(R_REF)
    )

    df_dp = M.jacobian(plant, "f", "params")
    out["df/dp (every leaf)"] = (
        np.concatenate([np.ravel(df_dp[key]) for key in sorted(df_dp)]),
        DERIVATIVE,
    )

    cost = QuadraticCost.from_system(
        plant,
        Q=np.diag([1.0 / TF, 0.0]),
        R=0.01 / TF * np.eye(1),
        x_bar=np.array([R_REF, 0.0]),
        u_bar=np.array([u_ss]),
    )
    problem = PlanningProblem(plant, cost=cost, horizon=TF)
    pid = M.PID(Kp=1.0, Ki=0.0, Kd=1.0)
    J = problem.compile(pid % DT @ plant, substeps=1)
    start = J.params
    start["r"] = np.array([R_REF])
    out["J at the start gains"] = (np.array([float(J(start))]), SAME_SCHEME)
    grad = jax.grad(J)(start)["controller"]
    out["dJ/d(Kp, Ki, Kd)"] = (
        np.concatenate([np.ravel(grad[key]) for key in ("Kp", "Ki", "Kd")]),
        SAME_SCHEME,
    )

    return out


###############################################################################
# Internal machinery
###############################################################################


def roots_at(locus, gains):
    """The closed-loop roots at the asked gains, each row in a fixed order (a locus may add gains of its own)."""
    all_gains, roots = locus
    rows = [roots[int(np.argmin(np.abs(np.asarray(all_gains) - k)))] for k in gains]
    return np.array([np.sort_complex(row) for row in rows])


def swing_up_reference():
    """The cart-pole swing-up plan of the course notebook, planned once by today's optimizer."""
    plant = CartPole()
    plant.inputs["u"].lower[0] = -10.0
    plant.inputs["u"].upper[0] = 10.0
    X_BAR = np.array([0.0, np.pi, 0.0, 0.0])
    problem = PlanningProblem(
        plant,
        horizon=4.0,
        x0=np.zeros(4),
        Xf=SingletonSet(X_BAR),
        cost=QuadraticCost.from_system(
            plant, Q=np.diag([1.0, 1.0, 0.0, 0.0]), R=np.diag([0.01]), x_bar=X_BAR
        ),
        X=plant.state.box,
        U=plant.input_box,
    )
    planner = TrajectoryOptimizationPlanner(
        problem,
        n_steps=40,
        transcription="direct_collocation",
        backend="jax",
        method="slsqp",
    )
    return planner.solve().trajectory


def compared(name, a, b):
    """One line per number set: the worst relative error against its tolerance."""
    rows = []
    for key in a:
        value_a, tol = a[key]
        value_b, _ = b[key]
        value_a = np.asarray(value_a, dtype=complex).ravel()
        value_b = np.asarray(value_b, dtype=complex).ravel()
        if value_a.shape != value_b.shape:
            rows.append((key, np.inf, tol, "shape", value_a.shape, value_b.shape))
            continue
        scale = np.maximum(np.abs(value_a), 1.0)
        error = (
            float(np.max(np.abs(value_a - value_b) / scale)) if value_a.size else 0.0
        )
        rows.append(
            (key, error, tol, "ok" if error <= tol else "DIFFERS", value_a, value_b)
        )
    return rows


def printed(value):
    """A short text of an array."""
    value = np.asarray(value)
    if np.all(np.isreal(value)):
        value = value.real
    text = np.array2string(value, precision=6, max_line_width=10_000, threshold=8)
    return text if len(text) < 90 else text[:87] + "..."


def main(selected):
    sides = (today(), proto())
    runs = {
        "pendulum_classical_control": pendulum_classical_control,
        "cartpole_lqg": cartpole_lqg,
        "gro501_state_space_and_siso": gro501_state_space_and_siso,
        "gro860_cartpole_lqr": gro860_cartpole_lqr,
        "pendulum_pid_autotuning": pendulum_pid_autotuning,
    }
    path = HERE / "results.json"
    report = json.loads(path.read_text()) if path.exists() else {}
    for name, run in runs.items():
        if selected and name not in selected:
            continue
        extra = (swing_up_reference(),) if name == "gro860_cartpole_lqr" else ()
        numbers = {}
        seconds = {}
        for side in sides:
            start = time.perf_counter()
            numbers[side.name] = run(side, *extra)
            seconds[side.name] = time.perf_counter() - start
            plt.close("all")
        rows = compared(name, numbers["today"], numbers["prototype"])
        print(
            f"\n## {name}  (today {seconds['today']:.1f} s, prototype {seconds['prototype']:.1f} s)"
        )
        for key, error, tol, status, a, b in rows:
            print(f"  {status:8s} {key:44s} rel err {error:9.2e}  tol {tol:.0e}")
            print(f"           today     {printed(a)}")
            print(f"           prototype {printed(b)}")
        report[name] = {
            "seconds": seconds,
            "rows": [
                {
                    "number": key,
                    "relative_error": error,
                    "tolerance": tol,
                    "status": status,
                }
                for key, error, tol, status, _, _ in rows
            ],
        }
    path.write_text(json.dumps(report, indent=2, default=float))


if __name__ == "__main__":
    main(sys.argv[1:])
