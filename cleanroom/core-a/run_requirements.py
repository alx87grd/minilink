"""Each requirement script's core path, run through today's minilink and through the prototype; both sets of numbers printed.

Run from the worktree root, headless:

    MINILINK_HEADLESS=1 MPLBACKEND=Agg SDL_VIDEODRIVER=dummy PYTHONPATH=$PWD \
        python cleanroom/core-a/run_requirements.py [script ...]

The prototype replaces the core on each script's path (systems, diagrams, operators,
compile, the clock, the mechanical page, linearization, the blocks it builds); the
catalog plants' hooks, the control laws, the planners, the simulator's solvers and the
analysis tools are today's (``prototype/adopt.py`` is that bridge). Numbers are seeded.
Tolerances: byte-identical where the same scheme runs; where a scheme differs, the
stated relative tolerance; a difference beyond it is printed as DIFFERS.
"""

import json
import os
import sys
import time
import warnings

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
warnings.filterwarnings("ignore")

RESULTS = []

###############################################################################
# Public API
###############################################################################


def compare(script, quantity, today, prototype, rtol=0.0, note=""):
    """One row: the two values, their largest absolute and relative gap, and the verdict against ``rtol``."""
    a = np.asarray(today, dtype=float)
    b = np.asarray(prototype, dtype=float)
    if a.shape != b.shape:
        row = dict(script=script, quantity=quantity, verdict="SHAPE", today=str(a.shape), prototype=str(b.shape), note=note)
        RESULTS.append(row)
        return row
    gap = float(np.max(np.abs(a - b))) if a.size else 0.0
    scale = float(np.max(np.abs(a))) if a.size else 0.0
    rel = gap / scale if scale > 0 else gap
    verdict = "identical" if np.array_equal(a, b) else ("within" if rel <= rtol else "DIFFERS")
    row = dict(script=script, quantity=quantity, verdict=verdict, max_abs=gap, max_rel=rel, rtol=rtol,
               today=summary(a), prototype=summary(b), note=note)
    RESULTS.append(row)
    return row


def summary(a):
    flat = a.reshape(-1)
    if flat.size <= 6:
        return [float(v) for v in flat]
    return {"shape": list(a.shape), "last": [float(v) for v in flat[-4:]], "norm": float(np.linalg.norm(flat))}


###############################################################################
# The scripts
###############################################################################


def pendulum_classical_control():
    """examples/pendulum_classical_control.py: equilibrium, linearization, transfer function, PID loops, LQR, the hand-wired saturated loop."""
    from minilink import PID, DiagramSystem, InvertedPendulum, Saturation, lqr, margins
    from minilink.analysis import step_response

    from prototype import blocks
    from prototype.adopt import adopt, as_minilink
    from prototype.diagram import DiagramSystem as ProtoDiagram

    script = "pendulum_classical_control"
    TF = 6.0
    TORQUE = 10.0
    Q = np.diag([1.0, 0.01])
    R = np.diag([0.01])
    x_down = np.array([np.pi, 0.0])

    # Today
    plant = InvertedPendulum()
    plant.x0 = np.array([0.0, 0.0])
    x_eq = plant.find_equilibrium(x_guess=x_down)
    lin = plant.linearize(x_eq)
    H = plant.transfer_function(x_bar=x_eq)
    C = PID(Kp=10.0, Ki=10.0, Kd=20.0, tau=0.2)
    L = C >> H
    CL = C @ H
    controller = lqr(plant, Q=Q, R=R, x_bar=x_eq)
    closed_loop = controller @ plant
    plant.x0 = np.array([0.35, 0.2])
    traj = closed_loop.compute_trajectory(tf=TF)

    plant_sat = InvertedPendulum()
    plant_sat.x0 = np.array([0.35, 0.2])
    loop = DiagramSystem()
    loop.add_subsystem(lqr(plant_sat, Q=Q, R=R, x_bar=x_eq), "controller")
    loop.add_subsystem(Saturation(-TORQUE, TORQUE), "limit")
    loop.add_subsystem(plant_sat, "plant")
    loop.connect("plant", "y", "controller", "x")
    loop.connect("controller", "u", "limit", "u")
    loop.connect("limit", "y", "plant", "u")
    traj_sat = loop.compute_trajectory(tf=TF)
    A_sat = loop.linearize(x_eq).A()

    # The prototype: the same plant, law and blocks, composed and compiled by the prototype
    plant_p = InvertedPendulum()
    plant_p.x0 = np.array([0.0, 0.0])
    P = adopt(plant_p)
    x_eq_p = as_minilink(P.compile()).find_equilibrium(x_guess=x_down)
    lin_p = P.linearize(x_eq_p)
    H_ml = as_minilink(P.compile()).transfer_function(x_bar=x_eq_p)
    H_p = blocks.TransferFunction(H_ml.numerator, H_ml.denominator)
    C_p = adopt(PID(Kp=10.0, Ki=10.0, Kd=20.0, tau=0.2))
    L_p = C_p >> H_p
    CL_p = C_p @ H_p
    controller_p = adopt(lqr(plant_p, Q=Q, R=R, x_bar=x_eq_p))
    closed_loop_p = controller_p @ P
    plant_p.x0 = np.array([0.35, 0.2])
    traj_p = closed_loop_p.compute_trajectory(tf=TF)

    plant_sat_p = InvertedPendulum()
    plant_sat_p.x0 = np.array([0.35, 0.2])
    P_sat = adopt(plant_sat_p)
    loop_p = ProtoDiagram()
    loop_p.add_subsystem(adopt(lqr(plant_sat_p, Q=Q, R=R, x_bar=x_eq_p)), "controller")
    loop_p.add_subsystem(blocks.Saturation(-TORQUE, TORQUE), "limit")
    loop_p.add_subsystem(P_sat, "plant")
    loop_p.connect("plant", "y", "controller", "x")
    loop_p.connect("controller", "u", "limit", "u")
    loop_p.connect("limit", "y", "plant", "u")
    traj_sat_p = loop_p.compute_trajectory(tf=TF)
    A_sat_p = loop_p.linearize(x_eq_p).A()

    # The numbers
    compare(script, "equilibrium x_eq", x_eq, x_eq_p)
    compare(script, "linearization A", lin.A(), lin_p.A())
    compare(script, "linearization B", lin.B(), lin_p.B())
    compare(script, "H numerator", H.numerator, H_ml.numerator)
    compare(script, "H denominator", H.denominator, H_ml.denominator)
    compare(script, "loop gain L poles", sorted_poles(L.linearize().A()), sorted_poles(L_p.linearize().A()), 1e-12,
            "the TF's canonical form differs (state coordinates), so poles, not matrices")
    compare(script, "closed loop CL poles", sorted_poles(CL.linearize().A()), sorted_poles(CL_p.linearize().A()), 1e-9,
            "the TF's canonical form differs (state coordinates), so poles, not matrices")
    compare(script, "margins(L) (gm, pm, w_pc, w_gc)", np.nan_to_num(margins(L), posinf=1e300),
            np.nan_to_num(margins(as_minilink(L_p.compile())), posinf=1e300), 1e-9)
    t_step = np.linspace(0.0, 10.0, 201)
    compare(script, "CL unit-step response y(t)", step_response(CL, t=t_step)[1],
            step_response(as_minilink(CL_p.compile()), t=t_step)[1], 1e-9)
    compare(script, "LQR loop: x(t), 6 s, default solver", traj.x, traj_p.x)
    compare(script, "saturated loop: x(t)", traj_sat.x, traj_sat_p.x)
    compare(script, "saturated loop: A at x_eq", A_sat, A_sat_p)


def sorted_poles(A):
    poles = np.linalg.eigvals(A)
    poles = poles[np.lexsort((poles.imag, poles.real))]
    return np.stack([poles.real, poles.imag])


###############################################################################
# Main
###############################################################################

SCRIPTS = {
    "pendulum_classical_control": pendulum_classical_control,
}


def main(names):
    for name in names or SCRIPTS:
        started = time.perf_counter()
        SCRIPTS[name]()
        print(f"# {name}: {time.perf_counter() - started:.1f} s", flush=True)

    width = max(len(r["quantity"]) for r in RESULTS)
    for row in RESULTS:
        gap = "" if "max_rel" not in row else f"max_abs {row['max_abs']:.3e}  max_rel {row['max_rel']:.3e}  rtol {row['rtol']:.0e}"
        print(f"{row['script'][:28]:28s} {row['quantity']:{width}s} {row['verdict']:9s} {gap}")
    out = os.path.join(HERE, "numbers.json")
    previous = json.load(open(out)) if os.path.exists(out) else []
    kept = [r for r in previous if r["script"] not in {row["script"] for row in RESULTS}]
    json.dump(kept + RESULTS, open(out, "w"), indent=1, default=str)


if __name__ == "__main__":
    main(sys.argv[1:])
