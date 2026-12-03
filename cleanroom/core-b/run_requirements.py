"""The requirement scripts of the core area through the prototype and through today's minilink, seeded, side by side.

Run from the worktree root, headless:
MINILINK_HEADLESS=1 MPLBACKEND=Agg PYTHONPATH=$PWD:$PWD/cleanroom/core-b/prototype python cleanroom/core-b/run_requirements.py

Each check prints today's numbers, the prototype's, their largest absolute difference, the
tolerance, and PASS or FAIL. The prototype replaces the area's code on the script's path
(the page, the wiring, the operators, the compile, the step algebra, the blocks it builds);
today's catalog plants and control laws are leaves of its diagrams through their own
equations (``Hosted``), and the MPC block is stepped through today's compiled form
(``HostedClock``): both are outside the area.
"""

import sys
import time

import minicore as mc
import numpy as np

from minilink.simulation import Simulator

RESULTS = []


def report(check, quantity, today, proto, tol):
    today = np.asarray(today, dtype=float)
    proto = np.asarray(proto, dtype=float)
    diff = float(np.max(np.abs(today - proto))) if today.size else 0.0
    ok = diff <= tol
    RESULTS.append((check, quantity, diff, tol, ok))
    print(f"  {quantity:<44} max|Δ| = {diff:.3e}  tol {tol:.0e}  {'PASS' if ok else 'FAIL'}")
    print(f"    today: {np.array2string(today.ravel()[:6], precision=6)}")
    print(f"    proto: {np.array2string(proto.ravel()[:6], precision=6)}")


def frequency_response(lin, s):
    A, B, C, D = lin.A(), lin.B(), lin.C(), lin.D()
    return C @ np.linalg.solve(s * np.eye(A.shape[0]) - A, B) + D


###############################################################################
# 1. examples/pendulum_classical_control.py
###############################################################################


def classical_control():
    from minilink import PID, DiagramSystem, InvertedPendulum, Saturation, lqr

    print("\n1. pendulum_classical_control: connect, >>, @ on transfer functions, the LQR loop")
    TORQUE = 10.0
    plant = InvertedPendulum()
    plant.x0 = np.array([0.0, 0.0])
    x_eq = plant.find_equilibrium(x_guess=np.array([np.pi, 0.0]))
    P = mc.Hosted(plant)

    # Linearization of the plant
    lin, lin2 = plant.linearize(x_eq), P.linearize(x_eq)
    report("classical", "plant A, B (linearize)", np.hstack([lin.A(), lin.B()]), np.hstack([lin2.A(), lin2.B()]), 1e-9)

    # C >> H and C @ H: poles and the frequency response at s = 1.3j (realization-free)
    H = plant.transfer_function(x_bar=x_eq)
    C = PID(Kp=10.0, Ki=10.0, Kd=20.0, tau=0.2)
    for label, today, proto in (
        ("C >> H", C >> H, mc.Hosted(C) >> mc.Hosted(H)),
        ("C @ H", C @ H, mc.Hosted(C) @ mc.Hosted(H)),
    ):
        la, lb = today.linearize(), mc.linearize(proto)
        report("classical", f"{label}: sorted poles (real, imag)", sorted_poles(la.A()), sorted_poles(lb.A()), 1e-8)
        report("classical", f"{label}: G(1.3j)", c2r(frequency_response(la, 1.3j)), c2r(frequency_response(lb, 1.3j)), 1e-9)
        print(f"    subsystems today {list(today.subsystems)}, proto {list(proto.subsystems)}")

    # The LQR loop, controller @ plant, from x0 = (0.35, 0.2)
    Q, R = np.diag([1.0, 0.01]), np.diag([0.01])
    controller = lqr(plant, Q=Q, R=R, x_bar=x_eq)
    closed_loop = controller @ plant
    plant.x0 = np.array([0.35, 0.2])
    sim = Simulator(closed_loop, tf=6.0)
    traj = sim.solve()
    traj2 = mc.simulate(mc.Hosted(controller) @ P, 6.0, t=sim.t, solver=sim.solver_mode)
    report("classical", f"LQR loop x(t), solver {sim.solver_mode}", traj.x, traj2.x, 0.0)

    # The connect-wired saturated loop: its run, and its linearization at x_eq
    plant.inputs["u"].lower = np.array([-TORQUE])
    plant.inputs["u"].upper = np.array([TORQUE])
    loop = DiagramSystem()
    loop.add_subsystem(lqr(plant, Q=Q, R=R, x_bar=x_eq), "controller")
    loop.add_subsystem(Saturation(-TORQUE, TORQUE), "limit")
    loop.add_subsystem(plant, "plant")
    loop.connect("plant", "y", "controller", "x")
    loop.connect("controller", "u", "limit", "u")
    loop.connect("limit", "y", "plant", "u")

    loop2 = mc.DiagramSystem()
    loop2.add_subsystem(mc.Hosted(lqr(plant, Q=Q, R=R, x_bar=x_eq)), "controller")
    loop2.add_subsystem(mc.Saturation(-TORQUE, TORQUE), "limit")
    loop2.add_subsystem(P, "plant")
    loop2.connect("plant", "y", "controller", "x")
    loop2.connect("controller", "u", "limit", "u")
    loop2.connect("limit", "y", "plant", "u")

    plant.x0 = np.array([1.2, 0.0])
    sim = Simulator(loop, tf=6.0)
    traj = sim.solve()
    traj2 = mc.simulate(loop2, 6.0, t=sim.t, solver=sim.solver_mode)
    report("classical", f"saturated loop x(t), solver {sim.solver_mode}", traj.x, traj2.x, 1e-12)
    la, lb = loop.linearize(x_eq), mc.linearize(loop2, x_eq)
    report("classical", "saturated loop A at x_eq", la.A(), lb.A(), 1e-9)


def sorted_poles(A):
    p = np.sort_complex(np.linalg.eigvals(A))
    return np.concatenate([p.real, p.imag])


def c2r(z):
    z = np.asarray(z)
    return np.concatenate([z.real.ravel(), z.imag.ravel()])


###############################################################################
# 2. examples/cartpole_lqg.py
###############################################################################


def cartpole_lqg():
    from minilink import NoisyCartPole, WhiteNoise, closed_loop, kalman, lqr

    print("\n2. cartpole_lqg: closed_loop with an observer and two white-noise sources")
    x_up = np.array([0.0, np.pi, 0.0, 0.0])
    plant = NoisyCartPole()
    plant.x0 = np.array([-0.5, np.pi + 0.2, 0.0, 0.0])
    P = mc.Hosted(plant)
    w, v = 1e-2, 1e-4

    # B_w = ∂f/∂d, the disturbance's input matrix
    B_w = plant.jacobian("f", "d", x_up)
    report("lqg", "jacobian(of='f', wrt='d')", B_w, P.jacobian("f", "d", x_up), 1e-12)
    report("lqg", "jacobian(of='f', wrt='x')", plant.jacobian("f", "x", x_up), P.jacobian("f", "x", x_up), 1e-12)

    Q_n = w * B_w @ B_w.T + 1e-9 * np.eye(4)
    R_n = v * np.eye(4)
    Q, R = np.diag([1.0, 10.0, 1.0, 1.0]), np.array([[0.1]])
    gain = lqr(plant, Q, R, x_bar=x_up)
    observer = kalman(plant, Q_n, R_n, x_bar=x_up)

    loop = closed_loop(
        gain, plant, observer=observer, disturbance=WhiteNoise(1, psd=w, seed=1), noise=WhiteNoise(4, psd=v, seed=2)
    )
    loop2 = mc.closed_loop(
        mc.Hosted(gain),
        P,
        observer=mc.Hosted(observer),
        disturbance=mc.WhiteNoise(1, psd=w, seed=1),
        noise=mc.WhiteNoise(4, psd=v, seed=2),
    )
    sim = Simulator(loop, tf=8.0)
    traj = sim.solve()
    traj2 = mc.simulate(loop2, 8.0, t=sim.t, solver=sim.solver_mode)
    print(f"    today's solver {sim.solver_mode}, {len(sim.t)} samples; subsystems {list(loop2.subsystems)}")
    report("lqg", "loop x(t) (plant and observer)", traj.x, traj2.x, 1e-10)


###############################################################################
# 3. examples/pendulum_pid_autotuning.py
###############################################################################


def pid_autotuning():
    import jax
    import jax.numpy as jnp

    from minilink import PID, Pendulum, PlanningProblem, QuadraticCost

    print("\n3. pendulum_pid_autotuning: pid % dt @ plant compiled on JAX, J and dJ/dgains")
    TF, DT, R_REF = 5.0, 0.01, 1.0
    plant = Pendulum()
    u_ss = plant.params["m"] * plant.params["gravity"] * plant.params["l"] * np.sin(R_REF)
    rho = 0.01

    # ∂f/∂p, a tree like params
    df_dp = plant.jacobian(of="f", wrt="params")
    df_dp2 = mc.Hosted(plant).jacobian(of="f", wrt="params")
    keys = sorted(df_dp)
    report("pid", "jacobian(of='f', wrt='params')", [np.ravel(df_dp[k]) for k in keys], [np.ravel(df_dp2[k]) for k in keys], 1e-12)

    cost = QuadraticCost.from_system(
        plant, Q=np.diag([1.0 / TF, 0.0]), R=rho / TF * np.eye(1), x_bar=np.array([R_REF, 0.0]), u_bar=np.array([u_ss])
    )
    problem = PlanningProblem(plant, cost=cost, horizon=TF)
    pid = PID(Kp=1.0, Ki=0.0, Kd=1.0)

    # Today: the problem's compiled loop
    J = problem.compile(pid % DT @ plant, substeps=1)
    start = J.params
    start["r"] = np.array([R_REF])
    J_today = float(J(start))
    grad_today = jax.grad(J)(start)["controller"]

    # The prototype: the same loop on the prototype's clock and rollout, the cost beside the plant
    loop = (mc.Hosted(pid) % DT) @ mc.Hosted(plant)
    n_ticks = int(round(TF / DT))

    def J_proto(p_controller):
        params = {"controller": p_controller, "plant": jax.tree_util.tree_map(jnp.asarray, plant.params)}

        def rate(x, u, t):
            return cost.g(x, u, t)

        x_c = jnp.zeros(pid.n)
        x_p = jnp.asarray(plant.x0, dtype=float)
        dense, held, (x_c_N, z_N) = mc.sampled_rollout(
            loop, x_c, x_p, n_ticks, 1, params, xp=jnp, inputs={"r": jnp.array([R_REF])}, cost_rate=rate
        )
        return z_N[-1] + cost.h(z_N[:-1], TF)

    p0 = jax.tree_util.tree_map(jnp.asarray, pid.params)
    J_p = float(jax.jit(J_proto)(p0))
    grad_p = jax.grad(J_proto)(p0)
    report("pid", "J(start)", [J_today], [J_p], 1e-10)
    gains = ["Kp", "Ki", "Kd"]
    report("pid", "dJ/d(Kp, Ki, Kd)", [np.ravel(grad_today[k]) for k in gains], [np.ravel(grad_p[k]) for k in gains], 1e-9)

    # The tuned gains of the script, run again on both
    tuned = dict(pid.params, Kp=np.array([8.0]), Ki=np.array([2.0]), Kd=np.array([3.0]))
    start_tuned = dict(start, controller=tuned)
    report("pid", "J(other gains Kp=8, Ki=2, Kd=3)", [float(J(start_tuned))], [float(J_proto(jax.tree_util.tree_map(jnp.asarray, tuned)))], 1e-10)


###############################################################################
# 4. examples/racecar_kinematic_mppi.py (and racecar_toward_mpc's inner loop)
###############################################################################


def racecar_mppi(tf):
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

    print(f"\n4. racecar_kinematic_mppi: (mpc % 0.1) @ inner speed loop, tf = {tf} s")
    V_CRUISE = 3.0
    path = circuit_waypoints(length=6.0, width=4.0, radius=1.0)
    track = ReferenceTrack(from_waypoints(path), half_width=0.6)
    scene = Scene(obstacles=[Sphere((0.0, 2.0), 0.15)])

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
    heading = np.arctan2(path[1, 1] - path[0, 1], path[1, 0] - path[0, 0])
    x0 = np.array([path[0, 0] - 0.1 * np.sin(heading), path[0, 1] + 0.1 * np.cos(heading), heading])

    def make_mpc():
        planner = MPPIPlanner(
            PlanningProblem(model, x0=x0, cost=cost, U=model.input_box, horizon=1.0),
            dt=0.1,
            n_rollouts=2048,
            temperature=0.05,
            noise=np.square([0.3, 0.15]),
            control_cost=1.0,
        )
        return ModelPredictiveController(planner, delay=False)

    def make_car():
        car = UdeSRacecarDyn(named_ports=True)
        car.x0[0:3] = x0
        return car

    # Today
    car = make_car()
    inner = DiagramSystem()
    inner.add_subsystem(car, "car")
    inner.add_subsystem(PI(Kp=40.0, Ki=40.0, ports="reference", u_min=-80.0, u_max=80.0), "speed_loop")
    inner.add_subsystem(Demux([1, 1]), "commands")
    inner.add_subsystem(Gain(np.eye(9)[:3]), "pose")
    inner.add_input_port("u", dim=2, nominal_value=np.array([V_CRUISE, 0.0]))
    inner.connect("input", "u", "commands", "u")
    inner.connect("commands", "u[0]", "speed_loop", "r")
    inner.connect("car", "speed", "speed_loop", "y")
    inner.connect("speed_loop", "u", "car", "P_cmd")
    inner.connect("commands", "u[1]", "car", "delta_cmd")
    inner.connect("car", "y", "pose", "u")
    inner.connect_new_output_port("pose", "y", "y")
    started = time.perf_counter()
    traj = ((make_mpc() % 0.1) @ inner).compute_trajectory(tf=tf, dt=0.01)
    print(f"    today: {time.perf_counter() - started:.1f} s")
    lap = traj.of("plant")

    # The prototype: the same inner loop wired on the prototype's diagram
    car2 = make_car()
    inner2 = mc.DiagramSystem()
    inner2.add_subsystem(mc.Hosted(car2), "car")
    inner2.add_subsystem(mc.Hosted(PI(Kp=40.0, Ki=40.0, ports="reference", u_min=-80.0, u_max=80.0)), "speed_loop")
    inner2.add_subsystem(mc.Demux([1, 1]), "commands")
    inner2.add_subsystem(mc.Gain(np.eye(9)[:3]), "pose")
    inner2.add_input_port("u", dim=2, nominal_value=np.array([V_CRUISE, 0.0]))
    inner2.connect("input", "u", "commands", "u")
    inner2.connect("commands", "u[0]", "speed_loop", "r")
    inner2.connect("car", "speed", "speed_loop", "y")
    inner2.connect("speed_loop", "u", "car", "P_cmd")
    inner2.connect("commands", "u[1]", "car", "delta_cmd")
    inner2.connect("car", "y", "pose", "u")
    inner2.connect_new_output_port("pose", "y", "y")
    started = time.perf_counter()
    closed_loop = mc.HostedClock(make_mpc() % 0.1) @ inner2
    traj2 = closed_loop.compute_trajectory(tf=tf, dt=0.01)
    print(f"    proto: {time.perf_counter() - started:.1f} s")
    lap2 = traj2.of("plant")
    print(f"    today's plant states {lap.x.shape}, proto {lap2.x.shape}")

    report("racecar", "inner loop x(t) (car, PI), dense", lap.x, lap2.x, 1e-9)
    report("racecar", "held command u(t)", lap.u, lap2.u, 1e-9)
    car_today, car_proto = traj.of("plant/car"), traj2.of("plant/car")
    report("racecar", "traj.of('plant/car').x", car_today.x, car_proto.x, 1e-9)

    # The inner loop alone under the cruise command, a continuous diagram with slices
    inner.x0 = inner2.x0
    sim = Simulator(inner, tf=3.0)
    t_open = sim.solve()
    t_open2 = mc.simulate(inner2, 3.0, t=sim.t, solver=sim.solver_mode)
    report("racecar", f"inner loop alone x(t), solver {sim.solver_mode}", t_open.x, t_open2.x, 1e-12)


###############################################################################
# 5. The GRO501 notebooks' own systems on the prototype's classes
###############################################################################


def notebook_systems():
    from minilink import CartPole
    from minilink import DynamicSystem as TodayDynamic
    from minilink import System as TodaySystem

    print("\n5. ode_simulation and cartpole_static_controller: student-written System subclasses")
    m, k, b = 1.0, 1.0, 1.0

    def classes(System, DynamicSystem):
        class NonlinearMassSpringDamper(DynamicSystem):
            def __init__(self):
                super().__init__(state_dim=2, input_dim=1, output_dim=2)

            def f(self, x, u, t=0, params=None):
                pos, vel = x
                force = u[0]
                acc = (force - k * pos - b * vel**3) / m
                return np.array([vel, acc])

            def h(self, x, u, t=0, params=None):
                return x

        class MyCustomController(System):
            def __init__(self):
                super().__init__()
                self.add_input_port("y", dim=2)
                self.add_input_port("r")
                self.add_output_port("u", function=self.ctl, dependencies="all")

            def ctl(self, x, u, t=0, params=None):
                pos, vel, r = u
                return 100.0 * (r - pos) - 5.0 * vel

        class ReferenceSignal(System):
            def __init__(self):
                super().__init__()
                self.add_output_port("r", function=self.signal)

            def signal(self, x, u, t=0, params=None):
                return 0.0 if t < 2.0 else 1.0

        class CustomController(System):
            def __init__(self):
                super().__init__()
                self.add_input_port("y", dim=4)
                self.add_input_port("r", dim=1, nominal_value=0.0)
                self.add_output_port("u", dim=1, function=self.ctl, dependencies=("y",))
                self.K = np.array([-0.5, 25, -1.0, 5.0])

            def ctl(self, x, u, t=0, params=None):
                y = self.ports(u, "y")
                u_cmd = np.clip(-self.K @ (y - np.array([0.0, np.pi, 0.0, 0.0])), -100.0, 100.0)
                return np.array([u_cmd])

        return NonlinearMassSpringDamper, MyCustomController, ReferenceSignal, CustomController

    plant_t, ctl_t, ref_t, cart_t = classes(TodaySystem, TodayDynamic)
    plant_p, ctl_p, ref_p, cart_p = classes(mc.System, mc.DynamicSystem)

    today = ref_t() >> ctl_t() @ plant_t()
    proto = ref_p() >> ctl_p() @ plant_p()
    sim = Simulator(today, tf=5.0, dt=0.001, solver="rk4")
    traj = sim.solve()
    traj2 = mc.simulate(proto, 5.0, t=sim.t, solver="rk4")
    print(f"    subsystems today {list(today.subsystems)}, proto {list(proto.subsystems)}")
    report("notebooks", "ref >> ctl @ plant x(t), rk4", traj.x, traj2.x, 1e-12)

    cartpole = CartPole()
    cartpole.x0 = np.array([0.0, 3.0, 0.0, 0.0])
    today = cart_t() @ cartpole
    proto = cart_p() @ mc.Hosted(cartpole)
    sim = Simulator(today, tf=5.0)
    traj = sim.solve()
    traj2 = mc.simulate(proto, 5.0, t=sim.t, solver=sim.solver_mode)
    report("notebooks", f"CustomController @ CartPole x(t), {sim.solver_mode}", traj.x, traj2.x, 1e-12)


###############################################################################
# Run
###############################################################################

if __name__ == "__main__":
    tf_race = float(sys.argv[1]) if len(sys.argv) > 1 else 8.0
    for check in (classical_control, cartpole_lqg, pid_autotuning, notebook_systems):
        check()
    racecar_mppi(tf_race)

    print("\nSummary")
    for check, quantity, diff, tol, ok in RESULTS:
        print(f"  {'PASS' if ok else 'FAIL'}  {check:<10} {quantity:<44} {diff:.1e} (tol {tol:.0e})")
    print(f"{sum(r[4] for r in RESULTS)} of {len(RESULTS)} pass")
