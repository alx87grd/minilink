"""The catalog plants against Newton's law, written here from each body's geometry.

Each plant is checked at one general point: every coordinate, rate and input nonzero, and
no two parameters equal. The expected value never calls the plant's own ``H``, ``C``,
``g``, ``B`` or ``d``.
"""

import numpy as np
import pytest

from minilink.analysis.linearization import linearize
from minilink.catalog import (
    Acrobot,
    BicycleDynRate,
    Boat2D,
    Boat2DWithCurrent,
    CartPole,
    DoublePendulum,
    DrivetrainBicycle,
    Drone2D,
    Drone2DWithSideThruster,
    DynamicBicycle,
    FiveLinkManipulator,
    InvertedPendulum,
    LongitudinalSlipCar,
    LongitudinalTorqueCar,
    MountainCar,
    NoisyPendulum,
    OneLinkManipulator,
    Pendulum,
    Plane2D,
    PushT,
    Rocket,
    RotatingCartPole,
    SuspensionCar3D,
    ThreeBody,
    ThreeMass,
    TwoLinkManipulator,
    TwoMass,
)
from minilink.dynamics.catalog.manipulators.ur5 import cylinder_inertia
from minilink.dynamics.catalog.vehicles.suspension_car import (
    SpringDamper,
    attitude,
    euler_rate_map,
)
from minilink.dynamics.catalog.vehicles.terrain import Terrain
from minilink.dynamics.catalog.vehicles.tires import MagicFormulaTire, tire_slip

GRAVITY = 9.81


def rotation(angle):
    """The plane rotation by ``angle``."""
    c, s = np.cos(angle), np.sin(angle)

    return np.array([[c, -s], [s, c]])


def cross(r, F):
    """The moment about ``z`` of the plane force ``F`` at the arm ``r``."""
    return r[0] * F[1] - r[1] * F[0]


# Linked bodies: Σ Jᵢᵀ mᵢ (p̈ᵢ − g) + Σ Iⱼ θ̈ⱼ ∂θⱼ/∂q = Q, from the positions pᵢ(q) alone


def required_force(bodies, q, v, a):
    """The generalized force that gives the accelerations ``a``, by d'Alembert's principle.

    ``bodies(q)`` returns the point masses ``[(m, p)]`` and the turning bodies
    ``[(I, angle)]`` at ``q``. Every derivative is a central difference.
    """
    h1, h2 = 1e-5, 1e-3
    n = len(q)

    def stacked(q):
        masses, spins = bodies(q)
        return [np.asarray(p, dtype=float) for _, p in masses] + [
            np.array([angle]) for _, angle in spins
        ]

    masses, spins = bodies(q)
    weights = [m for m, _ in masses] + [I for I, _ in spins]
    Q = np.zeros(n)
    for i, weight in enumerate(weights):
        # J = ∂p/∂q, and the acceleration at constant rates d²p(q + s v)/ds²
        J = np.column_stack(
            [
                (stacked(q + h1 * e)[i] - stacked(q - h1 * e)[i]) / (2.0 * h1)
                for e in np.eye(n)
            ]
        )
        bias = stacked(q + h2 * v)[i] - 2.0 * stacked(q)[i] + stacked(q - h2 * v)[i]
        acceleration = J @ a + bias / h2**2

        # The weight pulls down the last axis; a turning body carries none
        if i < len(masses):
            acceleration[-1] += GRAVITY
        Q += J.T @ (weight * acceleration)

    return Q


def one_link(p, q):
    s, c = np.sin(q[0]), np.cos(q[0])
    return [(p["m1"], [p["lc1"] * s, p["lc1"] * c])], [(p["I1"], q[0])]


def two_links(p, q):
    s1, c1 = np.sin(q[0]), np.cos(q[0])
    s12, c12 = np.sin(q[0] + q[1]), np.cos(q[0] + q[1])
    center_1 = [p["lc1"] * s1, p["lc1"] * c1]
    center_2 = [p["l1"] * s1 + p["lc2"] * s12, p["l1"] * c1 + p["lc2"] * c12]
    return (
        [(p["m1"], center_1), (p["m2"], center_2)],
        [(p["I1"], q[0]), (p["I2"], q[0] + q[1])],
    )


def hanging(p, q):
    return [(p["m"], [p["l"] * np.sin(q[0]), -p["l"] * np.cos(q[0])])], [(p["I"], q[0])]


def standing(p, q):
    return [(p["m"], [p["l"] * np.sin(q[0]), p["l"] * np.cos(q[0])])], [(p["I"], q[0])]


def pole_on_a_turning_arm(p, q):
    c1, s1, c2, s2 = np.cos(q[0]), np.sin(q[0]), np.cos(q[1]), np.sin(q[1])
    across = np.array([c1, s1, 0.0])
    tip = p["l1"] * np.array([s1, -c1, 0.0]) + p["l2"] * s2 * across
    tip[2] = p["l2"] * c2
    return [(p["m2"], tip)], [(p["I1"], q[0]), (p["I2"], q[1])]


def cart_and_pole(p, q):
    pole = [q[0] + p["lcg"] * np.sin(q[1]), -p["lcg"] * np.cos(q[1])]
    return [(p["m1"], [q[0], 0.0]), (p["m2"], pole)], []


def bead(p, q):
    return [(p["mass"], [q[0], p["a"] * np.cos(p["w"] * q[0])])], []


def two_viscous_joints(p, q, v, u):
    return u - np.array([p["d1"], p["d2"]]) * v


def along_the_hill(p, q, v, u):
    # The throttle, a force tangent to the hill: Q = F ds/dx
    slope = -p["a"] * p["w"] * np.sin(p["w"] * q[0])
    return u * np.sqrt(1.0 + slope**2)


ARM = {"l1": 0.9, "lc1": 0.4, "lc2": 0.35, "m1": 1.3, "m2": 0.7, "I1": 0.11, "I2": 0.23}
ARM = {**ARM, "l2": 0.6, "d1": 0.31, "d2": 0.17}
PENDULUM = {"m": 1.3, "l": 0.8, "I": 0.37, "d": 0.21}

LINKED = [
    # plant, its numbers, its bodies, its forces (p, q, v, u)
    (OneLinkManipulator, ARM, one_link, lambda p, q, v, u: u - p["d1"] * v),
    (TwoLinkManipulator, ARM, two_links, two_viscous_joints),
    (DoublePendulum, ARM, two_links, two_viscous_joints),
    (
        Acrobot,
        ARM,
        two_links,
        lambda p, q, v, u: np.array([0.0, u[0]]) - [p["d1"] * v[0], p["d2"] * v[1]],
    ),
    (RotatingCartPole, ARM, pole_on_a_turning_arm, two_viscous_joints),
    (
        CartPole,
        {"m1": 1.2, "m2": 0.4, "lcg": 0.6},
        cart_and_pole,
        lambda p, q, v, u: np.array([u[0], 0.0]),
    ),
    (Pendulum, PENDULUM, hanging, lambda p, q, v, u: u - p["d"] * v),
    (NoisyPendulum, PENDULUM, hanging, lambda p, q, v, u: u[:1] + u[1:2] - p["d"] * v),
    (InvertedPendulum, PENDULUM, standing, lambda p, q, v, u: u - p["d"] * v),
    (MountainCar, {"mass": 1.4, "a": 0.6, "w": 2.1}, bead, along_the_hill),
]


@pytest.mark.parametrize(
    "Plant, numbers, bodies, forces", LINKED, ids=[row[0].__name__ for row in LINKED]
)
def test_linked_bodies_obey_dalembert(Plant, numbers, bodies, forces):
    plant = Plant()
    plant.params.update({k: val for k, val in numbers.items() if k in plant.params})
    plant.params["gravity"] = GRAVITY
    p = plant.params
    q = np.array([0.7, -1.1])[: plant.dof]
    v = np.array([1.3, -0.8])[: plant.dof]
    u = np.array([2.0, -1.5, 0.4])[: plant.m]

    dx = plant.f(np.concatenate([q, v]), u)

    np.testing.assert_allclose(dx[: plant.dof], v)
    np.testing.assert_allclose(
        required_force(lambda q: bodies(p, q), q, v, dx[plant.dof :]),
        forces(p, q, v, u),
        atol=1e-5,
    )


ARMS = [OneLinkManipulator, TwoLinkManipulator, FiveLinkManipulator]


@pytest.mark.parametrize("Arm", ARMS)
def test_an_arm_s_jacobian_is_the_slope_of_its_tip(Arm):
    arm = Arm()
    q = np.array([0.7, -1.1, 0.4, 0.9, -0.5])[: arm.dof]
    h = 1e-6

    slope = [
        (arm.forward_kinematics(q + e) - arm.forward_kinematics(q - e)) / (2.0 * h)
        for e in h * np.eye(arm.dof)
    ]

    np.testing.assert_allclose(arm.J(q), np.column_stack(slope), atol=1e-8)


# Free bodies: m a = Σ F in the world, I ω̇ = Σ r × F about the centre of gravity


def free_body(plant, p, x, u):
    """The mass times the acceleration and the inertia times ``ω̇``: the resultant wrench."""
    dx = plant.f(x, u)
    np.testing.assert_allclose(dx[:3], x[3:])

    return p["mass"] * dx[3:5], p["inertia"] * dx[5]


# A point of flight with both velocities negative or positive in turn: the drag
# reverses with the velocity
FLIGHTS = [
    np.array([0.3, -0.2, 0.5, 2.1, -1.4, 0.6]),
    np.array([0.3, -0.2, 0.5, -1.7, 1.9, -0.6]),
]


@pytest.mark.parametrize("x", FLIGHTS)
@pytest.mark.parametrize("Plant", [Drone2D, Drone2DWithSideThruster, Rocket])
def test_a_thrust_vehicle_obeys_newton(Plant, x):
    plant = Plant()
    p = plant.params
    p.update(mass=1.3, inertia=0.17, cda=0.23, gravity=GRAVITY)
    v, omega = x[3:5], x[5]
    body = rotation(x[2])
    if Plant is Rocket:
        # One thrust at the nozzle, y_cg below the centre of gravity, gimballed by δ
        u = np.array([14.0, 0.3])
        thrusts = [([0.0, -p["ycg"]], rotation(u[1]) @ [0.0, u[0]])]
    else:
        # Two thrusts along the body vertical, at ± the offset
        u = np.array([4.0, 7.0, 1.5])[: plant.m]
        offset = p["thruster_offset"]
        thrusts = [([-offset, 0.0], [0.0, u[0]]), ([offset, 0.0], [0.0, u[1]])]
    if Plant is Drone2DWithSideThruster:
        thrusts.append(([0.0, 0.0], [u[2], 0.0]))

    ma, moment = free_body(plant, p, x, u)

    # Each drag opposes its own velocity, quadratic plus a light linear part
    F = body @ sum(np.asarray(thrust) for _, thrust in thrusts)
    F = F - p["cda"] * v * np.abs(v) - 0.01 * v - [0.0, p["mass"] * GRAVITY]
    np.testing.assert_allclose(ma, F, atol=1e-10)
    np.testing.assert_allclose(
        moment, sum(cross(r, thrust) for r, thrust in thrusts) - 0.01 * omega
    )


@pytest.mark.parametrize("theta", [0.25, 1.1], ids=["attached", "stalled"])
def test_a_plane_obeys_newton(theta):
    """The lift across the velocity, the drag against it, each at its surface's station."""
    plant = Plane2D()
    p = plant.params
    p.update(mass=2.3, inertia=0.7, gravity=GRAVITY, l_w=0.15, l_t=0.9, Cm0=0.03)
    x = np.array([1.0, 2.0, theta, 11.0, 1.7, 0.4])
    thrust, delta = u = np.array([6.0, -0.08])
    v = x[3:5]
    speed = np.hypot(*v)
    along = v / speed
    across = np.array([-along[1], along[0]])
    heading = np.array([np.cos(theta), np.sin(theta)])
    alpha = theta - np.arctan2(v[1], v[0])

    F = thrust * heading - [0.0, p["mass"] * GRAVITY]
    M = 0.0
    for S, arm, angle in [
        (p["S_w"], p["l_w"], alpha),
        (p["S_t"], p["l_t"], alpha + delta),
    ]:
        # The flat plate, plus the attached flow's lift and its induced drag
        attached = abs(angle) < p["alpha_stall"]
        Cl = np.sin(2.0 * angle) + attached * p["Cl_alpha"] * angle
        induced = Cl**2 / (np.pi * p["e_factor"] * p["AR"])
        Cd = p["Cd0"] + 2.0 * np.sin(angle) ** 2 + attached * induced
        q_S = 0.5 * p["rho"] * speed**2 * S
        F_surface = q_S * (Cl * across - Cd * along)
        F = F + F_surface
        M += cross(-arm * heading, F_surface) + q_S * np.sqrt(S / p["AR"]) * p["Cm0"]

    ma, moment = free_body(plant, p, x, u)
    np.testing.assert_allclose(ma, F)
    np.testing.assert_allclose(moment, M)


@pytest.mark.jax
def test_a_plane_at_rest_linearizes_as_a_falling_body():
    """No air load at zero speed: the thrust and the weight alone, on every gradient."""
    pytest.importorskip("jax")
    plane = Plane2D()

    model = linearize(plane, method="jax")

    # At θ = 0 with no thrust: q̈ = [T / m, −g, 0], and the positions move at the rates
    A = np.zeros((6, 6))
    A[:3, 3:] = np.eye(3)
    B = np.zeros((6, 2))
    B[3, 0] = 1.0 / plane.params["mass"]
    np.testing.assert_allclose(model.A(), A, atol=1e-12)
    np.testing.assert_allclose(model.B(), B, atol=1e-12)


# Bodies on their own axes: the acceleration in the world is the rate of R(θ) v


def world_acceleration(dx, x):
    """``d/dt R(θ) [u, v]``, by a central difference along the motion."""
    h = 1e-6

    def velocity(x):
        return rotation(x[2]) @ x[3:5]

    return (velocity(x + h * dx) - velocity(x - h * dx)) / (2.0 * h)


@pytest.mark.parametrize("current", [None, np.array([0.6, -0.35])])
def test_a_boat_obeys_newton(current):
    boat = Boat2D() if current is None else Boat2DWithCurrent()
    p = boat.params
    p.update(mass=900.0, inertia=700.0, damping_coef=np.array([11.0, 23.0, 37.0]))
    if current is not None:
        p["current_velocity"] = current
    x = np.array([1.0, 2.0, 0.7, 1.6, -0.5, 0.3])
    u = np.array([400.0, 90.0])
    R = rotation(x[2])
    yaw_rate = x[5]

    dx = boat.f(x, u)

    # The water's velocity seen from the hull, and Fossen's loads on it
    water = np.zeros(2) if current is None else current
    surge, sway = x[3:5] - R.T @ water
    q = 0.5 * p["rho"]
    F = u - q * np.array(
        [
            p["Afc"] * p["Cx_max"] * surge * abs(surge),
            p["Alc"] * p["Cy_max"] * sway * abs(sway),
        ]
    )
    F -= p["damping_coef"][:2] * [surge, sway]
    M = cross([-p["l_t"], 0.0], u) - p["damping_coef"][2] * yaw_rate
    M -= 2.0 * q * p["Alc"] * p["loa"] * p["Cm_max"] * surge * sway
    M -= 2.0 * q * p["Alc"] * p["loa"] * p["N_max"] * yaw_rate * abs(yaw_rate)

    np.testing.assert_allclose(dx[:2], R @ x[3:5])
    np.testing.assert_allclose(dx[2], yaw_rate)
    np.testing.assert_allclose(p["mass"] * world_acceleration(dx, x), R @ F, rtol=1e-6)
    np.testing.assert_allclose(p["inertia"] * dx[5], M)

    # The inverse dynamics asks for the thrust that gave this motion
    tau = boat.inverse_dynamics(x[:3], x[3:], dx[3:], u)
    np.testing.assert_allclose(tau, [u[0], u[1], -p["l_t"] * u[1]])


BICYCLES = [DynamicBicycle, BicycleDynRate, DrivetrainBicycle]


@pytest.mark.parametrize("Plant", BICYCLES)
def test_a_dynamic_bicycle_obeys_newton(Plant):
    """The tires' small-slip forces at each axle, the drag, and the ports that read them."""
    car = Plant()
    p = car.params
    p.update(a=1.1, b=1.4, r_f=0.31, r_r=0.33, mass=1300.0, inertia=2100.0)
    vx, vy, yaw_rate, delta = 12.0, 0.4, 0.3, 0.05
    w_rear = 1.002 * vx / p["r_r"]
    x = np.concatenate([[1.0, 2.0, 0.7, vx, vy, yaw_rate], np.zeros(car.n - 6)])
    if Plant is DynamicBicycle:
        u = np.array([w_rear, delta])
    else:
        x[6:8] = w_rear, delta
        u = np.zeros(2)

    dx = car.f(x, u)

    # The slip of each contact, in its wheel's frame
    F = np.array([-0.5 * p["rho"] * p["CdA"] * vx * abs(vx), 0.0])
    M = 0.0
    loads = p["mass"] * p["gravity"] * np.array([p["b"], p["a"]]) / (p["a"] + p["b"])
    for wheel, arm, steer, load in [
        ("f", p["a"], delta, loads[0]),
        ("r", -p["b"], 0.0, loads[1]),
    ]:
        v_x, v_y = rotation(steer).T @ [vx, vy + arm * yaw_rate]
        w, r = (v_x / p["r_f"], p["r_f"]) if wheel == "f" else (w_rear, p["r_r"])
        if Plant is DrivetrainBicycle:
            tire = car.tire[wheel]
            forces = np.array(tire.forces(*tire.slip(v_x, v_y, w, r), load))
            if wheel == "f":
                forces[0] -= p["C_rr"] * load * np.tanh(v_x / p["v_c"])
        else:
            floor = abs(v_x) + p["v_min_epsilon"]
            forces = [
                p["Ck"] * (w * r - v_x) / floor,
                -p["Ca"] * np.arctan(v_y / floor),
            ]
        axle_force = rotation(steer) @ forces
        F = F + axle_force
        M += cross([arm, 0.0], axle_force)

    np.testing.assert_allclose(dx[:2], rotation(x[2]) @ [vx, vy])
    np.testing.assert_allclose(dx[2], yaw_rate)
    np.testing.assert_allclose(
        p["mass"] * world_acceleration(dx, x), rotation(x[2]) @ F, rtol=1e-5
    )
    np.testing.assert_allclose(p["inertia"] * dx[5], M)

    # The accelerometer reads F / m, and the axle loads balance its pitch and roll
    a_x, a_y = F / p["mass"]
    L = p["a"] + p["b"]
    moved = p["h_cg"] * a_x / (p["gravity"] * L)
    ltr_x = (p["a"] / L + moved) - (p["b"] / L - moved)
    ltr_y = 2.0 * p["h_cg"] * a_y / (p["track"] * p["gravity"])
    np.testing.assert_allclose(car.imu(x, u), [a_x, a_y, yaw_rate])
    np.testing.assert_allclose(car.ltr(x, u), [ltr_x, ltr_y])


def test_each_axle_of_a_bicycle_reads_the_road_under_it():
    class Lane(Terrain):
        """A friction that names its point."""

        params = {}

        def friction(self, x, y, t=0.0, params=None):
            return 10.0 * x + y

    car = DynamicBicycle(terrain=Lane())
    car.params.update(a=1.1, b=1.4)
    center = np.array([1.0, 2.0])
    heading = np.array([np.cos(0.7), np.sin(0.7)])

    friction = car.contact_friction(np.array([1.0, 2.0, 0.7]))

    front, rear = center + 1.1 * heading, center - 1.4 * heading
    np.testing.assert_allclose(friction, [front @ [10.0, 1.0], rear @ [10.0, 1.0]])


@pytest.mark.parametrize(
    "P", [9000.0, -9000.0, -1.0e6], ids=["drive", "brake", "limit"]
)
@pytest.mark.parametrize("Plant", [DrivetrainBicycle, SuspensionCar3D])
def test_the_driven_axle_obeys_its_torque_balance(Plant, P):
    """``J ω̇ = τ − r F − losses``, the torque ``P / ω`` within its limit."""
    car = Plant(wheel_angles=True)
    p = car.params
    p.update(bw_rear=0.7, bw_drive=0.4, r_f=0.31)
    x = car.x0.copy()
    x[:9] = [1.0, 2.0, 0.7, 12.0, 0.4, 0.3, 12.2 / p["r_r"], 0.05, P]
    w = x[6]

    dx = car.f(x, np.zeros(2))

    if Plant is SuspensionCar3D:
        corners = car.contact_forces(x)
        traction = corners["Fx"][2:].sum()
        front_speed = corners["vx"][:2].mean()
    else:
        traction = car.compute_tire_physics(x[3:6], x[6:8], q=x[:3])[2]
        front_speed = rotation(0.05)[:, 0] @ [12.0, 0.4 + p["a"] * 0.3]
    torque = max(P / w, -p["tau_sat"])
    losses = (p["bw_rear"] + p["bw_drive"]) * w + p["tau_fric"]
    np.testing.assert_allclose(
        p["Jw_rear"] * dx[6], torque - p["r_r"] * traction - losses, rtol=1e-3
    )
    np.testing.assert_allclose(car.power(x, np.zeros(2)), [P, torque * w], rtol=1e-3)

    # The commands are bounded both ways, and the free front wheels lose to rolling
    limits = np.array([p["P_max"], p["delta_max"]])
    np.testing.assert_allclose(car.inputs["u"].upper, limits)
    np.testing.assert_allclose(car.inputs["u"].lower, -limits)
    if Plant is SuspensionCar3D:
        assert np.all(corners["Fx"][:2] < 0.0)

    # The rolling angles turn with their wheels
    np.testing.assert_allclose(dx[-2:], [w, front_speed / p["r_f"]])


def test_the_tire_time_constant_is_the_fastest_mode_of_the_body_at_rest():
    car = DynamicBicycle()
    car.params.update(a=0.9, b=1.6, mass=1300.0, inertia=2100.0)
    h = 1e-6

    # The Jacobian of [v̇x, v̇y, ṙ] at rest, by central differences
    columns = []
    for i in (3, 4, 5):
        step = h * np.eye(6)[i]
        columns.append((car.f(step, np.zeros(2)) - car.f(-step, np.zeros(2))) / (2 * h))
    A = np.column_stack(columns)[3:]

    fastest = np.max(np.abs(np.linalg.eigvals(A)))
    np.testing.assert_allclose(car.tire_time_constant(), 1.0 / fastest, rtol=1e-4)


def test_a_suspended_car_obeys_newton_and_euler():
    """The momentum and the angular momentum of the body change by the contact forces."""
    car = SuspensionCar3D()
    p = car.params
    p.update(inertia=2300.0, Ixx=450.0, Iyy=1900.0)
    u = np.array([5000.0, 0.02])
    x = car.x0.copy()
    x[:9] = [1.0, 2.0, 0.7, 12.0, 0.4, 0.3, 12.2 / p["r_r"], 0.05, 9000.0]
    x[10:15] = [0.03, -0.02, 0.1, 0.2, -0.15]
    I = np.diag([p["Ixx"], p["Iyy"], p["inertia"]])

    def momenta(x):
        velocity = np.append(rotation(x[2]) @ x[3:5], x[12])
        omega = euler_rate_map(x[10], x[11]) @ [x[13], x[14], x[5]]
        return p["mass"] * velocity, attitude(x[10], x[11], x[2]) @ I @ omega

    dx = car.f(x, u)
    h = 1e-6
    ahead, behind = momenta(x + h * dx), momenta(x - h * dx)
    momentum_rate, spin_rate = ((b - a) / (2 * h) for b, a in zip(ahead, behind))

    corners = car.contact_forces(x)
    drag = 0.5 * p["rho"] * p["CdA"] * x[3] * abs(x[3])
    pushed = corners["F"].sum(axis=0)
    pushed[:2] -= drag * rotation(x[2])[:, 0]
    weight = np.array([0.0, 0.0, p["mass"] * p["gravity"]])
    arms = corners["C"] - [x[0], x[1], x[9]]

    np.testing.assert_allclose(dx[:2], rotation(x[2]) @ x[3:5])
    np.testing.assert_allclose(dx[[2, 9, 10, 11]], x[[5, 12, 13, 14]])
    np.testing.assert_allclose(momentum_rate, pushed - weight, rtol=1e-5)
    np.testing.assert_allclose(
        spin_rate, np.cross(arms, corners["F"]).sum(axis=0), rtol=1e-5, atol=1e-2
    )

    # The accelerometer: the contact forces and the drag, in the body's axes
    R = attitude(x[10], x[11], x[2])
    np.testing.assert_allclose(car.imu(x, u)[:3], R.T @ pushed / p["mass"])


def test_a_contact_of_the_suspended_car_moves_with_the_body():
    """Each contact's velocity is that of the body's point there, and slides the tire."""
    car = SuspensionCar3D()
    x = car.x0.copy()
    x[:9] = [1.0, 2.0, 0.7, 12.0, 0.4, 0.3, 40.0, 0.05, 0.0]
    x[10:15] = [0.03, -0.02, 0.1, 0.2, -0.15]
    corners = car.contact_forces(x)

    def moved(h):
        pose = np.array([x[10], x[11], x[2]]) + h * np.array([x[13], x[14], x[5]])
        center = [x[0], x[1], x[9]] + h * np.append(rotation(x[2]) @ x[3:5], x[12])
        points = (corners["C"] - [x[0], x[1], x[9]]) @ attitude(x[10], x[11], x[2])
        return center + points @ attitude(*pose).T

    h = 1e-6
    velocity = (moved(h) - moved(-h)) / (2.0 * h)
    np.testing.assert_allclose(corners["v_C"], velocity, atol=1e-7)

    # Each spring closes at the rate its gap changes along the motion
    dx = car.f(x, np.zeros(2))
    gap_rate = car.contact_forces(x + h * dx)["d"] - car.contact_forces(x - h * dx)["d"]
    gap_rate /= 2.0 * h
    p = car.params
    static = p["mass"] * p["gravity"] * np.array([p["b"], p["b"], p["a"], p["a"]])
    static /= 2.0 * (p["a"] + p["b"])
    for i, wheel in enumerate(car.wheels):
        load = car.suspension[wheel].load(
            corners["d"][i], gap_rate[i], static[i], p["h_cg"]
        )
        np.testing.assert_allclose(corners["Fz"][i], load, rtol=1e-5)

    # A steady side slip pushes each tire back, across its wheel and against the slip
    assert np.all(corners["Fy"] * corners["vy"] < 0.0)
    across = np.sum(corners["F"] * corners["e_y"], axis=1)
    np.testing.assert_allclose(across, corners["Fy"])


def test_a_damper_resists_the_closing_gap():
    spring = SpringDamper(k=1.0e4, c=700.0, F_eps=1e-6)

    np.testing.assert_allclose(spring.load(0.48, -0.1, 3000.0, 0.5), 3270.0)


# Tires, from the published curves


def test_the_slip_of_a_rolling_wheel():
    # Sliding to the left at 0.5 m/s: pushed to the right. Turning 4 % too fast: driven
    for speed in (12.0, -12.0):
        w = (speed + 0.5) / 0.3
        kappa, alpha = tire_slip(speed, 0.5, w, 0.3, 0.1)
        np.testing.assert_allclose(kappa, 0.5 / 12.1)
        np.testing.assert_allclose(alpha, -np.arctan(0.5 / 12.1))


def test_the_magic_formula():
    """``F = D sin(C atan(B s − E (B s − atan(B s))))``, Pacejka's four coefficients."""
    tire = MagicFormulaTire(mu=0.9, c_kappa=14.0, C=1.4, E=-0.6)
    Fz, kappa = 3000.0, 0.12

    B = 14.0 / (1.4 * 0.9)
    Bs = B * kappa
    F = 0.9 * Fz * np.sin(1.4 * np.arctan(Bs + 0.6 * (Bs - np.arctan(Bs))))

    np.testing.assert_allclose(tire.forces(kappa, 0.0, Fz)[0], F, rtol=1e-5)


# Longitudinal cars


@pytest.mark.parametrize("speed", [20.0, -20.0])
def test_a_longitudinal_car_obeys_newton(speed):
    """The traction is the friction ratio times the driven axle's load, which transfers."""
    slip = 0.013
    car = LongitudinalSlipCar()
    numbers = {"xc": 0.8, "yc": 0.45, "mass": 1300.0, "mu_max": 0.9}
    car.params.update(numbers)
    p = car.params

    dx = car.f(np.array([3.0, speed]), np.array([slip]))
    acceleration = dx[1]

    drag = 0.5 * p["rho"] * p["cdA"] * speed * abs(speed)
    mu = 0.9 * np.tanh(0.5 * p["mu_slope"] * slip)
    load = p["mass"] * (p["gravity"] * p["xc"] - acceleration * p["yc"]) / p["length"]
    traction = p["mass"] * acceleration + drag
    np.testing.assert_allclose(dx[0], speed)
    np.testing.assert_allclose(traction, mu * load)

    # The driven wheel: the torque, less the traction at its radius
    driven = LongitudinalTorqueCar()
    driven.params.update(numbers)
    p = driven.params
    w = (speed + slip * (abs(speed) + 1e-6)) / p["wheel_radius"]
    dx = driven.f(np.array([3.0, speed, w, 0.0]), np.array([300.0]))
    np.testing.assert_allclose(dx[[0, 1, 3]], [speed, acceleration, w], rtol=1e-6)
    np.testing.assert_allclose(
        p["wheel_inertia"] * dx[2], 300.0 - p["wheel_radius"] * traction, rtol=1e-6
    )


# Particles


@pytest.mark.parametrize("Plant, masses", [(TwoMass, 2), (ThreeMass, 3)])
def test_a_mass_chain_obeys_newton(Plant, masses):
    chain = Plant()
    m = np.array([1.2, 0.7, 1.9])[:masses]
    k = np.array([3.1, 2.3, 4.7])[:masses]
    b = np.array([0.31, 0.17, 0.43])[:masses]
    for i in range(masses):
        chain.params.update({f"m{i + 1}": m[i], f"k{i + 1}": k[i], f"b{i + 1}": b[i]})
    x = np.array([0.4, -0.7, 1.1])[:masses]
    v = np.array([1.3, 0.6, -0.8])[:masses]

    dx = chain.f(np.concatenate([x, v]), np.array([2.5]))

    # Each spring pulls its mass back toward the neighbour before it, the wall first,
    # and pulls that neighbour forward
    tension = k * np.diff(x, prepend=0.0)
    F = -tension + np.append(tension[1:], 2.5) - b * v
    np.testing.assert_allclose(dx[:masses], v)
    np.testing.assert_allclose(m * dx[masses:], F)


def test_three_softened_bodies_attract_each_other():
    plant = ThreeBody(masses=[1.2, 0.7, 1.9], G=1.3, softening=0.4)
    r = np.array([[0.9, -0.3, 0.2], [-0.8, 0.4, 0.5], [0.1, 1.2, -0.6]])
    v = np.array([[0.4, 0.3, 0.1], [0.2, -0.5, 0.3], [-0.6, 0.1, 0.7]])

    dx = plant.f(np.concatenate([r, v]).reshape(-1), np.zeros(0))

    # The potential −G mᵢ mⱼ / √(d² + ε²) of each pair, its slope by central differences
    m = np.array([1.2, 0.7, 1.9])

    def potential(r):
        pairs = [(0, 1), (0, 2), (1, 2)]
        return -sum(
            1.3 * m[i] * m[j] / np.sqrt(np.sum((r[i] - r[j]) ** 2) + 0.4**2)
            for i, j in pairs
        )

    h = 1e-6
    F = np.zeros((3, 3))
    for i, axis in np.ndindex(3, 3):
        step = np.zeros((3, 3))
        step[i, axis] = h
        F[i, axis] = -(potential(r + step) - potential(r - step)) / (2.0 * h)
    np.testing.assert_allclose(dx[:9], v.reshape(-1))
    np.testing.assert_allclose(dx[9:].reshape(3, 3) * m[:, None], F, atol=1e-8)
    np.testing.assert_allclose(
        plant.potential_energy(np.concatenate([r, v]).reshape(-1)), potential(r)
    )


# A pushed block


@pytest.mark.parametrize(
    "motion", [0.02, 0.2, -0.2], ids=["sticks", "slides", "slides back"]
)
@pytest.mark.parametrize("side", ["bar", "under the bar", "stem"])
def test_a_pushed_block_moves_on_its_limit_surface(side, motion):
    """The block's twist against the contact's three laws: velocity, friction cone, moment."""
    plant = PushT()
    p = plant.params
    w, c, mu = p["w"], p["c"], p["mu"]
    theta = 0.7
    R = rotation(theta)
    q = np.array([0.04, -0.06])

    # The pusher on a face of the bar or on the stem's right side; the centroid is
    # 19w/14 under the top
    if side == "bar":
        r, normal = np.array([0.6 * w, 19.0 / 14.0 * w]), np.array([0.0, -1.0])
    elif side == "under the bar":
        r, normal = np.array([1.1 * w, 5.0 / 14.0 * w]), np.array([0.0, 1.0])
    else:
        r, normal = (
            np.array([0.5 * w, 19.0 / 14.0 * w - 2.5 * w]),
            np.array([-1.0, 0.0]),
        )
    tangent = np.array([-normal[1], normal[0]])
    gap = p["radius"] - 1e-9
    push = 0.05 * normal + motion * tangent
    x = np.concatenate([q + R @ (r - gap * normal), q, [theta]])
    u = R @ push

    dx = plant.f(x, u)
    v = R.T @ dx[2:4]
    omega = dx[4]
    contact = v + omega * np.array([-r[1], r[0]])

    # The velocity follows the friction force, and its moment turns the block over c²
    np.testing.assert_allclose(dx[:2], u)
    np.testing.assert_allclose(omega, cross(r, v) / c**2, rtol=1e-6)
    np.testing.assert_allclose(contact @ normal, push @ normal, rtol=1e-5)
    ratio = (v @ tangent) / (v @ normal)
    if motion == 0.02:
        assert abs(ratio) < mu
        np.testing.assert_allclose(contact, push, atol=1e-6)
    else:
        # On the edge of the cone, along the pusher's sliding
        np.testing.assert_allclose(abs(ratio), mu, rtol=1e-6)
        assert ratio * ((push - contact) @ tangent) > 0.0


def test_the_inertia_of_a_solid_cylinder():
    """Against the second moments of a cylinder filled with points."""
    side = np.linspace(-1.0, 1.0, 201)
    X, Y = np.meshgrid(side, side)
    inside = X**2 + Y**2 <= 1.0
    xx = np.mean((0.3 * X[inside]) ** 2)
    zz = 1.1**2 / 12.0

    I = np.diag(cylinder_inertia(2.0, 1.1, 0.3, axis=2))

    np.testing.assert_allclose(
        I, 2.0 * np.array([xx + zz, xx + zz, 2.0 * xx]), rtol=1e-2
    )
