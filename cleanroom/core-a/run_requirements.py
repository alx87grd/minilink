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
    from prototype import blocks
    from prototype.adopt import adopt, as_minilink
    from prototype.diagram import DiagramSystem as ProtoDiagram

    from minilink import PID, DiagramSystem, InvertedPendulum, Saturation, lqr, margins
    from minilink.analysis import step_response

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


def lqg_controller_class(DynamicSystem):
    """The notebook's student law, its body verbatim, on the given ``DynamicSystem``."""
    from scipy import linalg

    class LQG_Controller(DynamicSystem):
        def __init__(self, A, B, C, D, Qn, Rn):
            super().__init__(state_dim=4)
            self.name = "Custom Cart-pole Controller"
            self.add_input_port("y", dim=4)
            self.add_input_port("r", dim=1, nominal_value=0.0)
            self.add_output_port("u", dim=1, function=self.ctl, dependencies=())
            self.add_output_port("z", dim=4, function=self.compute_state)
            self.K = np.array([-0.5, 25, -1.0, 5.0])
            P = linalg.solve_continuous_are(a=A.T, b=C.T, q=Qn, r=Rn)
            L = np.linalg.solve(Rn.T, (C @ P.T)).T
            self.L = L
            self.A = A
            self.B = B
            self.C = C
            self.D = D

        def ctl(self, x, u, t=0, params=None):
            x_hat = x
            u_cmd = -self.K @ x_hat
            u_cmd = np.array([u_cmd])
            return u_cmd

        def compute_state(self, x, u, t=0, params=None):
            return x

        def f(self, x, u, t=0, params=None):
            y = self.ports(u, "y")
            y = y - np.array([0.0, np.pi, 0.0, 0.0])
            A, B, C, L, K = self.A, self.B, self.C, self.L, self.K
            x_hat = x
            u_cmd = -K @ x_hat
            u_cmd = np.array([u_cmd])
            dx_hat = A @ x_hat + B @ u_cmd + L @ (y - C @ x_hat)
            return dx_hat

    return LQG_Controller


def cartpole_dynamic_controller():
    """teaching control/cartpole_dynamic_controller (GRO501, C5.4): a student observer law, a hand-wired noisy loop."""
    from prototype import blocks
    from prototype import system as proto_system
    from prototype.adopt import adopt
    from prototype.diagram import DiagramSystem as ProtoDiagram

    from minilink import (
        CartPole,
        DiagramSystem,
        DynamicSystem,
        NoisyCartPole,
        WhiteNoise,
        linearize,
    )
    from minilink.simulation import Simulator

    script = "cartpole_dynamic_controller"
    x_bar = np.array([0.0, np.pi, 0.0, 0.0])
    Qn = np.eye(4)
    Rn = 0.001 * np.eye(4)

    # Today
    ss = linearize(CartPole(), x_bar, np.zeros(1), eps=0.01)
    ctl = lqg_controller_class(DynamicSystem)(ss.A(), ss.B(), ss.C(), ss.D(), Qn, Rn)
    plant = NoisyCartPole()
    plant.x0[0] = 0.5
    plant.x0[1] = 3.0
    cl_sys = DiagramSystem()
    cl_sys.add_subsystem(ctl, "controller")
    cl_sys.add_subsystem(plant, "plant")
    cl_sys.add_subsystem(WhiteNoise(1, psd=1e-4, seed=1), "process_noise")
    cl_sys.add_subsystem(WhiteNoise(4, psd=1e-5, seed=2), "measurement_noise")
    cl_sys.connect("controller", "u", "plant", "u")
    cl_sys.connect("plant", "y", "controller", "y")
    cl_sys.connect("process_noise", "y", "plant", "d")
    cl_sys.connect("measurement_noise", "y", "plant", "n")
    solver_today = Simulator(cl_sys, tf=10.0, dt=0.01).solver_mode
    traj = cl_sys.compute_trajectory(tf=10.0, dt=0.01, record=("controller:u", "controller:z", "plant:y"))

    # The prototype: the student's class on the prototype's DynamicSystem, the loop wired by the prototype
    plant_lin = adopt(CartPole())
    ss_p = plant_lin.linearize(x_bar, np.zeros(1), method="fd", eps=0.01)
    ss_auto = plant_lin.linearize(x_bar, np.zeros(1))
    ctl_p = lqg_controller_class(proto_system.DynamicSystem)(ss_auto.A(), ss_auto.B(), ss_auto.C(), ss_auto.D(), Qn, Rn)

    def noisy_loop(noise_d, noise_n):
        plant_p = NoisyCartPole()
        plant_p.x0[0] = 0.5
        plant_p.x0[1] = 3.0
        loop = ProtoDiagram()
        loop.add_subsystem(ctl_p, "controller")
        loop.add_subsystem(adopt(plant_p), "plant")
        loop.add_subsystem(noise_d, "process_noise")
        loop.add_subsystem(noise_n, "measurement_noise")
        loop.connect("controller", "u", "plant", "u")
        loop.connect("plant", "y", "controller", "y")
        loop.connect("process_noise", "y", "plant", "d")
        loop.connect("measurement_noise", "y", "plant", "n")
        return loop

    # (a) today's noise blocks adopted: the wiring and compile compared bit for bit
    loop_a = noisy_loop(adopt(WhiteNoise(1, psd=1e-4, seed=1)), adopt(WhiteNoise(4, psd=1e-5, seed=2)))
    solver_proto = Simulator(__import__("prototype.adopt", fromlist=["as_minilink"]).as_minilink(loop_a.compile()), tf=10.0, dt=0.01).solver_mode
    traj_a = loop_a.compute_trajectory(tf=10.0, dt=0.01)

    # (b) the prototype's own noise: a draw per tick from (seed, tick); another generator, so statistics
    loop_b = noisy_loop(blocks.WhiteNoise(1, psd=1e-4, seed=1), blocks.WhiteNoise(4, psd=1e-5, seed=2))
    traj_b = loop_b.compute_trajectory(tf=10.0, dt=0.01)

    # The numbers
    compare(script, "linearize(eps=0.01) A, B, C, D", np.concatenate([M.ravel() for M in (ss.A(), ss.B(), ss.C(), ss.D())]),
            np.concatenate([M.ravel() for M in (ss_auto.A(), ss_auto.B(), ss_auto.C(), ss_auto.D())]),
            note="today's call runs forward mode under JAX: the eps=0.01 the notebook passes has no effect")
    compare(script, "linearize A, central differences at eps=0.01", ss.A(), ss_p.A(), 1e-4,
            "what the notebook's eps=0.01 asks for, against what it gets")
    compare(script, "solver chosen (rk4=1)", float(solver_today == "rk4"), float(solver_proto == "rk4"),
            note=f"today {solver_today!r}, prototype {solver_proto!r}")
    compare(script, "loop x(t), today's noise blocks", traj.x, traj_a.x)
    compare(script, "controller:u, today's noise blocks", traj.signals["controller:u"], traj_a.signals["controller:u"])
    compare(script, "controller:z, today's noise blocks", traj.signals["controller:z"], traj_a.signals["controller:z"])
    compare(script, "plant:y, today's noise blocks", traj.signals["plant:y"], traj_a.signals["plant:y"])
    n_today = traj.signals["plant:y"] - traj.x[4:8]
    n_proto = traj_b.signals["plant:y"] - traj_b.x[4:8]
    compare(script, "measurement noise std, prototype's noise", np.std(n_today, axis=1), np.std(n_proto, axis=1), 0.1,
            "another generator: the std of the 4 channels, √(psd/Δ) = 0.0316")
    late = traj.t > 5.0
    spread_today, spread_proto = [], []
    for seed in range(8):
        run_today = noisy_loop(adopt(WhiteNoise(1, psd=1e-4, seed=10 + seed)), adopt(WhiteNoise(4, psd=1e-5, seed=20 + seed)))
        run_proto = noisy_loop(blocks.WhiteNoise(1, psd=1e-4, seed=10 + seed), blocks.WhiteNoise(4, psd=1e-5, seed=20 + seed))
        spread_today.append(np.std(run_today.compute_trajectory(tf=10.0, dt=0.01).x[5, late]))
        spread_proto.append(np.std(run_proto.compute_trajectory(tf=10.0, dt=0.01).x[5, late]))
    compare(script, "angle error std after 5 s, mean of 8 seeds", np.mean(spread_today), np.mean(spread_proto), 0.15,
            "today's noise against the prototype's, 8 realizations each: a statistic of the balanced loop")


def running_cost_block(cost, n, m):
    """The scoring layer's integrand as a block of the loop: ``ċ = g(x, u, t)`` read from the plant's state and input."""
    from prototype.backends import array_module
    from prototype.system import DynamicSystem

    class RunningCost(DynamicSystem):
        def __init__(self):
            super().__init__(1, output_dim=0)
            self.params = cost.params
            self.add_input_port("x", n)
            self.add_input_port("u", m)

        def f(self, x, u, t=0.0, params=None):
            xp = array_module(x, u)
            x_plant, u_plant = self.ports(u, "x", "u")
            c_dot = cost.g(x_plant, u_plant, t, params)
            return xp.reshape(c_dot, (1,))

    return RunningCost()


def pendulum_pid_autotuning():
    """examples/pendulum_pid_autotuning.py: a PID on its clock, the loop compiled under JAX, the cost's gradient in the gains."""
    import jax
    from prototype.adopt import adopt

    from minilink import PID, Optimizer, Pendulum, PlanningProblem, QuadraticCost

    script = "pendulum_pid_autotuning"
    TF = 5.0
    DT = 0.01
    R_REF = 1.0
    rho = 0.01

    # Today
    plant = Pendulum()
    u_ss = plant.params["m"] * plant.params["gravity"] * plant.params["l"] * np.sin(R_REF)
    df_dp = plant.jacobian(of="f", wrt="params")
    cost = QuadraticCost.from_system(plant, Q=np.diag([1.0 / TF, 0.0]), R=rho / TF * np.eye(1),
                                     x_bar=np.array([R_REF, 0.0]), u_bar=np.array([u_ss]))
    problem = PlanningProblem(plant, cost=cost, horizon=TF)
    pid = PID(Kp=1.0, Ki=0.0, Kd=1.0)
    J = problem.compile(pid % DT @ plant, substeps=1)
    start = J.params
    start["r"] = np.array([R_REF])
    J_start = float(np.ravel(J.evaluate(start).J)[0])
    traj = J.trajectory(start)
    grad = jax.grad(J)(start)["controller"]
    program = J.program(["controller.Kp", "controller.Ki", "controller.Kd"], params=start)
    best = Optimizer(program, method="auto").solve()
    tuned = program.unpack(best.z)["controller"]

    # The prototype: the loop built by %, @ and one more block (the integrand), compiled under JAX
    plant_p = Pendulum()
    P_plant = adopt(plant_p)
    df_dp_p = P_plant.jacobian(of="f", wrt="params")
    loop = (adopt(PID(Kp=1.0, Ki=0.0, Kd=1.0)) % DT) @ P_plant
    loop.add_subsystem(running_cost_block(cost, 2, 1), "cost")
    loop.connect("plant", "x", "cost", "x")
    loop.connect("controller", "u", "cost", "u")
    loop.inputs["r"].nominal_value = np.array([R_REF])
    compiled = loop.compile(backend="jax")
    N = int(round(TF / DT))

    def J_p(params):
        xs = compiled.rollout(compiled.x0, N, params=params)
        return xs[-1, -1]

    P0 = compiled.params
    xs_p = np.asarray(compiled.rollout(compiled.x0, N, params=P0))
    J_start_p = float(J_p(P0))
    grad_p = jax.grad(J_p)(P0)["controller"]
    P_tuned = compiled.params
    for key in ("Kp", "Ki", "Kd"):
        P_tuned["controller"][key] = np.asarray(tuned[key])
    J_tuned_p = float(J_p(P_tuned))
    J_tuned = float(np.ravel(J.evaluate({**start, "controller": {**start["controller"], **tuned}}).J)[0])

    # The numbers
    compare(script, "plant df/dparams (m, l, I, gravity, d)",
            np.concatenate([np.ravel(df_dp[k]) for k in sorted(df_dp)]),
            np.concatenate([np.ravel(df_dp_p[k]) for k in sorted(df_dp_p)]))
    compare(script, "loop states x(t_k), controller then plant", traj.x, xs_p[:, :4].T)
    compare(script, "J at the start gains", J_start, J_start_p, 1e-12,
            "the integrand as a block of the loop against today's cost carried beside the state")
    compare(script, "dJ/d(Kp, Ki, Kd), jax.grad", [grad[k][0] for k in ("Kp", "Ki", "Kd")],
            [grad_p[k][0] for k in ("Kp", "Ki", "Kd")], 1e-10)
    compare(script, "J at today's tuned gains", J_tuned, J_tuned_p, 1e-12)


def racecar_kinematic_mppi():
    """examples/racecar_kinematic_mppi.py: the MPC's step diagram on a clock, closed on a hand-wired inner speed loop."""
    from prototype import blocks
    from prototype.adopt import adopt
    from prototype.diagram import DiagramSystem as ProtoDiagram

    from minilink import (
        PI,
        DiagramSystem,
        PlanningProblem,
        QuadraticCost,
        UdeSRacecar,
        UdeSRacecarDyn,
    )
    from minilink.blocks import Demux, Gain
    from minilink.control import ModelPredictiveController
    from minilink.planning import (
        MPPIPlanner,
        ReferenceTrack,
        Scene,
        Sphere,
        circuit_waypoints,
        from_waypoints,
        mount,
        point_probe,
        quadratic_hinge,
    )

    script = "racecar_kinematic_mppi"
    V_CRUISE = 3.0
    TF = 8.0

    path = circuit_waypoints(length=6.0, width=4.0, radius=1.0)
    track = ReferenceTrack(from_waypoints(path), half_width=0.6)
    scene = Scene(obstacles=[Sphere((0.0, 2.0), 0.15)])
    heading = np.arctan2(path[1, 1] - path[0, 1], path[1, 0] - path[0, 0])
    x0 = np.array([path[0, 0] - 0.1 * np.sin(heading), path[0, 1] + 0.1 * np.cos(heading), heading])

    def mpc_of():
        model = UdeSRacecar()
        model.inputs["u"].lower = np.array([0.0, -0.52])
        model.inputs["u"].upper = np.array([5.0, 0.52])
        model.inputs["u"].nominal_value = np.array([V_CRUISE, 0.0])
        centre = mount(point_probe(), on=model)
        cost = (
            QuadraticCost.from_system(model, Q=np.zeros((3, 3)), R=np.diag([2.0, 1.0]), u_bar=np.array([V_CRUISE, 0.0]))
            + track.corridor_field(centre).as_cost(weight=20.0, shaping=quadratic_hinge())
            + scene.clearance_field(centre).as_cost(weight=40.0, shaping=quadratic_hinge(threshold=0.2))
        )
        planner = MPPIPlanner(
            PlanningProblem(model, x0=x0, cost=cost, U=model.input_box, horizon=1.0),
            dt=0.1, n_rollouts=2048, temperature=0.05, noise=np.square([0.3, 0.15]), control_cost=1.0,
        )
        return ModelPredictiveController(planner, delay=False)

    def car_of():
        car = UdeSRacecarDyn(named_ports=True)
        car.x0[0:3] = x0
        return car

    # Today
    inner_loop = DiagramSystem()
    inner_loop.add_subsystem(car_of(), "car")
    inner_loop.add_subsystem(PI(Kp=40.0, Ki=40.0, ports="reference", u_min=-80.0, u_max=80.0), "speed_loop")
    inner_loop.add_subsystem(Demux([1, 1]), "commands")
    inner_loop.add_subsystem(Gain(np.eye(9)[:3]), "pose")
    inner_loop.add_input_port("u", dim=2, nominal_value=np.array([V_CRUISE, 0.0]))
    inner_loop.connect("input", "u", "commands", "u")
    inner_loop.connect("commands", "u[0]", "speed_loop", "r")
    inner_loop.connect("car", "speed", "speed_loop", "y")
    inner_loop.connect("speed_loop", "u", "car", "P_cmd")
    inner_loop.connect("commands", "u[1]", "car", "delta_cmd")
    inner_loop.connect("car", "y", "pose", "u")
    inner_loop.connect_new_output_port("pose", "y", "y")
    closed_loop = (mpc_of() % 0.1) @ inner_loop
    started = time.perf_counter()
    traj = closed_loop.compute_trajectory(tf=TF, dt=0.01)
    wall_today = time.perf_counter() - started
    lap = traj.of("plant")

    # The prototype: the same wiring on the prototype's diagram, the MPC's three blocks adopted and rewired
    inner_p = ProtoDiagram()
    inner_p.add_subsystem(adopt(car_of()), "car")
    inner_p.add_subsystem(adopt(PI(Kp=40.0, Ki=40.0, ports="reference", u_min=-80.0, u_max=80.0)), "speed_loop")
    inner_p.add_subsystem(blocks.Demux([1, 1]), "commands")
    inner_p.add_subsystem(blocks.Gain(np.eye(9)[:3]), "pose")
    inner_p.add_input_port("u", dim=2, nominal_value=np.array([V_CRUISE, 0.0]))
    inner_p.connect("input", "u", "commands", "u")
    inner_p.connect("commands", "u[0]", "speed_loop", "r")
    inner_p.connect("car", "speed", "speed_loop", "y")
    inner_p.connect("speed_loop", "u", "car", "P_cmd")
    inner_p.connect("commands", "u[1]", "car", "delta_cmd")
    inner_p.connect("car", "y", "pose", "u")
    inner_p.connect_new_output_port("pose", "y", "y")
    closed_p = (adopt(mpc_of()) % 0.1) @ inner_p
    started = time.perf_counter()
    traj_p = closed_p.compute_trajectory(tf=TF, dt=0.01)
    wall_proto = time.perf_counter() - started

    lap_p = np.vstack([traj_p.signals["plant/car:x"], traj_p.signals["plant/speed_loop:x"]])
    command_p = traj_p.signals["plant/commands:u"]

    # The numbers
    compare(script, "time grid", traj.t, traj_p.t, 1e-15, "the sample time formed by another product of the tick and the step")
    compare(script, "inner loop x(t): car (9) and speed PI (1)", lap.x, lap_p)
    compare(script, "MPC command held on the inner loop u(t)", lap.u, command_p)
    compare(script, "final car pose (x, y, heading)", lap.x[0:3, -1], lap_p[0:3, -1])
    print(f"racecar wall time [s]: today {wall_today:.2f}, prototype {wall_proto:.2f}")
    compare(script, "wall time of the run [s] (one run each)", wall_today, wall_proto, 1.0,
            "information, not a gate: same machine, one run each, the MPPI solve dominates")


def ode_simulation_classes(System, DynamicSystem):
    """The notebook's three student classes, their bodies verbatim, on the given bases."""
    m, k, b = 1.0, 1.0, 1.0
    kp, kd = 100.0, 5.0

    class NonlinearMassSpringDamper(DynamicSystem):
        def __init__(self):
            super().__init__(state_dim=2, input_dim=1, output_dim=2)

        def f(self, x, u, t=0, params=None):
            pos, vel = x
            force = u[0]
            acc = (force - k * pos - b * vel**3) / m
            return np.array([vel, acc])

        def h(self, x, u, t=0, params=None):
            y = x
            return y

    class InputSignal(System):
        def __init__(self):
            super().__init__()
            self.id = "source"
            self.add_output_port("u", function=self.signal)

        def signal(self, x, u, t=0, params=None):
            force = 1.0
            return force

    class MyCustomController(System):
        def __init__(self):
            super().__init__()
            self.add_input_port("y", dim=2)
            self.add_input_port("r")
            self.add_output_port("u", function=self.ctl, dependencies="all")

        def ctl(self, x, u, t=0, params=None):
            pos, vel, r = u
            force = kp * (r - pos) - kd * vel
            return force

    class ReferenceSignal(System):
        def __init__(self):
            super().__init__()
            self.add_output_port("r", function=self.signal)

        def signal(self, x, u, t=0, params=None):
            if t < 2.0:
                r = 0.0
            else:
                r = 1.0
            return r

    return NonlinearMassSpringDamper, InputSignal, MyCustomController, ReferenceSignal


def ode_simulation():
    """teaching dynamics/ode_simulation (GRO501 template): student classes, ``source >> plant``, ``ref >> ctl @ plant``."""
    from prototype import system as proto

    from minilink import DynamicSystem, System

    script = "ode_simulation"
    runs = {}
    for side, bases in (("today", (System, DynamicSystem)), ("prototype", (proto.System, proto.DynamicSystem))):
        Plant, Source, Controller, Reference = ode_simulation_classes(*bases)
        plant = Plant()
        open_loop = Source() >> plant
        open_traj = open_loop.compute_trajectory(tf=30.0)
        closed_loop = Reference() >> Controller() @ plant
        closed_traj = closed_loop.compute_trajectory(tf=10.0)
        runs[side] = (open_traj, closed_traj, closed_loop)

    compare(script, "open loop x(t), 30 s", runs["today"][0].x, runs["prototype"][0].x)
    compare(script, "ref >> ctl @ plant: x(t), 10 s", runs["today"][1].x, runs["prototype"][1].x)
    compare(script, "ref >> ctl @ plant: inputs, outputs (r, y)",
            [len(runs["today"][2].inputs), len(runs["today"][2].outputs)],
            [len(runs["prototype"][2].inputs), len(runs["prototype"][2].outputs)])


def sorted_poles(A):
    poles = np.linalg.eigvals(A)
    poles = poles[np.lexsort((poles.imag, poles.real))]
    return np.stack([poles.real, poles.imag])


###############################################################################
# Main
###############################################################################

SCRIPTS = {
    "pendulum_classical_control": pendulum_classical_control,
    "cartpole_dynamic_controller": cartpole_dynamic_controller,
    "pendulum_pid_autotuning": pendulum_pid_autotuning,
    "racecar_kinematic_mppi": racecar_kinematic_mppi,
    "ode_simulation": ode_simulation,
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
