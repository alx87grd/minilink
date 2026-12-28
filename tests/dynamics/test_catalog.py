"""Every catalog plant: both backends, its drawing, its ports."""

from __future__ import annotations

import unittest

import numpy as np
import pytest

import minilink.catalog as catalog
from minilink.catalog import PushT
from minilink.core.backends import configure_jax
from minilink.dynamics.catalog.aerial.drone import (
    ConstantSpeedHelicopterTunnel,
    Drone2D,
    Drone2DWithSideThruster,
    SpeedControlledDrone2D,
)
from minilink.dynamics.catalog.aerial.plane import Plane2D
from minilink.dynamics.catalog.aerial.rocket import Rocket
from minilink.dynamics.catalog.astro.three_body import ThreeBody
from minilink.dynamics.catalog.contact.bouncing_spheres import BouncingSpheres
from minilink.dynamics.catalog.equations.integrators import (
    DoubleIntegrator,
)
from minilink.dynamics.catalog.equations.oscillators import Lorenz, VanDerPol
from minilink.dynamics.catalog.manipulators.arms import (
    FiveLinkManipulator,
    KinematicManipulator,
    OneLinkManipulator,
    TwoLinkManipulator,
    planar_joint_positions,
)
from minilink.dynamics.catalog.manipulators.ur5 import UR5Manipulator
from minilink.dynamics.catalog.marine.boat import Boat2D, Boat2DWithCurrent
from minilink.dynamics.catalog.mass_spring_damper.linear import (
    FloatingTwoMass,
    SingleMass,
    ThreeMass,
    TwoMass,
)
from minilink.dynamics.catalog.pendulum.cartpole import (
    CartPole,
    NoisyCartPole,
    RotatingCartPole,
    UnderactuatedRotatingCartPole,
)
from minilink.dynamics.catalog.pendulum.double_pendulum import Acrobot, DoublePendulum
from minilink.dynamics.catalog.pendulum.pendulum import (
    InvertedPendulum,
    Pendulum,
    TwoIndependentPendulums,
)
from minilink.dynamics.catalog.vehicles.drivetrain_bicycle import DrivetrainBicycle
from minilink.dynamics.catalog.vehicles.dynamic_bicycle import (
    BicycleDynRate,
    DynamicBicycle,
)
from minilink.dynamics.catalog.vehicles.mountain_car import MountainCar
from minilink.dynamics.catalog.vehicles.propulsion import (
    LongitudinalSlipCar,
    LongitudinalTorqueCar,
)
from minilink.dynamics.catalog.vehicles.racecar import UdeSRacecar, UdeSRacecarDyn
from minilink.dynamics.catalog.vehicles.steering import (
    HolonomicMobileRobot,
    KinematicBicycle,
)
from minilink.dynamics.catalog.vehicles.suspension import QuarterCar
from minilink.graphical.animation.primitives import Arrow, Box, Circle, Rod, TorqueArrow
from minilink.graphical.catalog.skins import car_skin_2d, car_skin_3d
from tests.helpers import (
    geometry_smoke,
    resolve_draw_frame,
    resolved_primitive_count,
)

# Plants that need constructor arguments.
FACTORIES = {
    "KinematicManipulator": lambda: catalog.KinematicManipulator(2, 2),
}

# Still NumPy-only (S22). Empty since 2026-09-06: every catalog plant traces.
NUMPY_ONLY: frozenset[str] = frozenset()


def _cases():
    for name in catalog.__all__:
        marks = ()
        if name in NUMPY_ONLY:
            marks = pytest.mark.xfail(strict=True, reason=f"{name} is NumPy-only (S22)")
        yield pytest.param(name, id=name, marks=marks)


def _random_points(sys, count=3, seed=0):
    rng = np.random.default_rng(seed)
    x0 = np.asarray(sys.x0, dtype=float)
    u0 = np.asarray(sys.u_nominal, dtype=float)
    for _ in range(count):
        yield (
            x0 + 0.3 * rng.standard_normal(x0.shape),
            u0 + 0.3 * rng.standard_normal(u0.shape),
            float(rng.uniform(0.0, 1.0)),
        )


@pytest.mark.jax
@pytest.mark.parametrize("name", list(_cases()))
def test_plant_compiles_on_both_backends_and_agrees(name):
    pytest.importorskip("jax")
    sys = FACTORIES.get(name, getattr(catalog, name))()
    numpy_ev = sys.compile(backend="numpy", verbose=False)
    jax_ev = sys.compile(backend="jax", verbose=False)
    for x, u, t in _random_points(sys):
        np.testing.assert_allclose(
            np.asarray(jax_ev.f(x, u, t)), numpy_ev.f(x, u, t), rtol=1e-9, atol=1e-11
        )
        outs_np = numpy_ev.outputs(x, u, t)
        outs_jax = jax_ev.outputs(x, u, t)
        assert set(outs_np) == set(outs_jax)
        for port, value in outs_np.items():
            np.testing.assert_allclose(
                np.asarray(outs_jax[port]), value, rtol=1e-9, atol=1e-11
            )


# The tf of these plants reads its params and is one xp body: it traces under jax.jit.
TRACED_TF = (
    "OneLinkManipulator",
    "TwoLinkManipulator",
    "FiveLinkManipulator",
    "KinematicManipulator",
    "DoublePendulum",
    "Acrobot",
    "RotatingCartPole",
    "UnderactuatedRotatingCartPole",
    "InvertedPendulum",
    "TwoIndependentPendulums",
    "MountainCar",
    "KinematicBicycle",
    "Plane2D",
    "Boat2DWithCurrent",
)


@pytest.mark.jax
@pytest.mark.parametrize("name", TRACED_TF)
def test_tf_traces_under_jit_and_agrees(name):
    jax = pytest.importorskip("jax")
    configure_jax(enable_x64=True)
    sys = FACTORIES.get(name, getattr(catalog, name))()
    x, u, t = next(_random_points(sys))
    frames = sys.tf(x, u, t)
    traced = jax.jit(lambda x: sys.tf(x, u, t))(x)
    assert set(traced) == set(frames)
    for key, T in frames.items():
        np.testing.assert_allclose(np.asarray(traced[key]), T, rtol=1e-9, atol=1e-11)


class TestCatalogSmoke(unittest.TestCase):
    def test_low_risk_equation_reference_values(self):
        np.testing.assert_allclose(
            DoubleIntegrator().f(np.array([2.0, 4.0]), np.array([3.0])), [4.0, 3.0]
        )
        np.testing.assert_allclose(
            VanDerPol(mu=0.5).f(np.array([1.0, 2.0]), np.array([0.0])), [2.0, -1.0]
        )
        np.testing.assert_allclose(
            Lorenz().f(np.array([0.0, 0.0, 0.0]), np.array([])), [0.0, 0.0, 0.0]
        )
        np.testing.assert_allclose(
            Lorenz().f(np.array([1.0, 1.0, 1.0]), np.array([])),
            [0.0, 26.0, -5.0 / 3.0],
        )

    def test_three_body_energy_and_dynamics(self):
        sys = ThreeBody(preset="figure_eight")
        x0 = sys.x0
        dx = sys.f(x0, np.array([]))
        self.assertEqual(dx.shape, (18,))
        np.testing.assert_allclose(dx[0:9], x0[9:18])  # the positions' rates
        self.assertEqual(sys.state.labels[:4], ["r1x", "r1y", "r1z", "r2x"])
        e0 = sys.total_energy(x0)
        self.assertLess(e0, 0.0)
        traj = sys.compute_trajectory(tf=1.0, n_samples=400, show=False, verbose=False)
        e_drift = abs(sys.total_energy(traj.x[:, -1]) - e0) / abs(e0)
        self.assertLess(e_drift, 1e-2)

    def test_bouncing_spheres_fall_rest_and_bounce(self):
        sys = BouncingSpheres(n_x=3, n_y=2)
        self.assertEqual(sys.n, 36)
        m, r = sys.params["masses"], sys.params["radii"]
        g, k = sys.params["g"], sys.params["k_contact"]

        # Above the floor: v̇ = −g e_z
        dx = sys.f(sys.x0, sys.u_nominal)
        np.testing.assert_allclose(dx[:18], sys.x0[18:])
        np.testing.assert_allclose(dx[18:].reshape(6, 3), [[0.0, 0.0, -g]] * 6)

        # At rest at the depth d = m g / k: the floor holds the weight, v̇ = 0
        p = sys.x0[:18].reshape(6, 3).copy()
        p[:, 2] = r - m * g / k
        x_rest = np.concatenate([p.ravel(), np.zeros(18)])
        np.testing.assert_allclose(sys.f(x_rest, sys.u_nominal), 0.0, atol=1e-12)

        # Dropped, every sphere is pushed back up from its lowest point
        traj = sys.compute_trajectory(tf=5.0, solver="rk4", dt=0.001, verbose=False)
        z = traj.x[:18].reshape(6, 3, -1)[:, 2, :]
        for z_i in z:
            lowest = int(np.argmin(z_i))
            self.assertGreater(z_i[lowest:].max(), z_i[lowest] + 0.5)

    def test_mass_spring_damper_reference_matrices(self):
        single = SingleMass(mass=2.0, k=4.0, b=6.0)
        np.testing.assert_allclose(single.A(), [[0.0, 1.0], [-2.0, -3.0]])
        np.testing.assert_allclose(single.B(), [[0.0], [0.5]])
        two = TwoMass(m=1.0, k=2.0, b=0.2, output_mass=1)
        np.testing.assert_allclose(two.C(), [[1.0, 0.0, 0.0, 0.0]])
        three = ThreeMass(m=2.0, k=4.0, b=0.0, output_mass=3)
        np.testing.assert_allclose(three.B()[-1], [0.5])

    def test_mass_chain_rejects_an_output_mass_outside_the_chain(self):
        # A typo in the measured mass must not silently measure another mass.
        for plant_class, count in ((TwoMass, 2), (ThreeMass, 3)):
            for output_mass in (0, count + 1):
                with self.assertRaisesRegex(ValueError, f"between 1 and {count}"):
                    plant_class(output_mass=output_mass)

    def test_vehicle_reference_values(self):
        bicycle = KinematicBicycle()
        np.testing.assert_allclose(
            bicycle.f(np.array([0.0, 0.0, 0.0]), np.array([2.0, 0.0])), [2.0, 0.0, 0.0]
        )
        np.testing.assert_allclose(
            HolonomicMobileRobot().f(np.array([1.0, 2.0]), np.array([3.0, 4.0])),
            [3.0, 4.0],
        )
        car = LongitudinalSlipCar()
        self.assertGreater(car.acceleration(speed=0.0, slip=0.1), 0.0)
        mountain = MountainCar()
        np.testing.assert_allclose(mountain.H(np.array([0.0])), [[1.0]])

    def test_quarter_car_damps_against_the_road_vertical_velocity(self):
        # The road rises under the wheel at z' = dz/dx * vx, so the damper
        # force b (y' - z') grows linearly with the forward speed vx.
        car = QuarterCar()
        b, mass = car.params["b"], car.params["mass"]
        x = np.array([2.0, 0.0, 0.0])  # [x, y, ẏ]: positions, then the rate
        u = np.zeros(1)
        a0, a3 = (car.f(x, u, params=dict(car.params, vx=vx))[2] for vx in (0.0, 3.0))
        np.testing.assert_allclose(a3 - a0, 3.0 * b * car.dz(2.0) / mass)
        np.testing.assert_allclose(a3, 1.5436826659862837, rtol=1e-12)

    def test_drone_body_is_drawn_with_its_width_and_height(self):
        drone = Drone2D()
        drone.width = 2.0
        drone.height = 0.3
        body = drone.get_kinematic_geometry()["body"][0]
        self.assertEqual((body.length_x, body.length_y), (2.0, 0.3))
        default = Drone2D().get_kinematic_geometry()["body"][0]
        self.assertEqual((default.length_x, default.length_y), (1.2, 0.18))

    def test_pyro_designed_force_velocity_and_torque_arrows_are_present(self):
        arrow_cases = [
            (Plane2D(), 6),
            (Drone2D(), 2),
            (Drone2DWithSideThruster(), 3),
            (SpeedControlledDrone2D(), 1),
            (ConstantSpeedHelicopterTunnel(), 1),
            (Rocket(), 1),
            (Boat2D(), 1),
            (Boat2DWithCurrent(), 2),
            (QuarterCar(), 1),
            (MountainCar(), 1),
            (HolonomicMobileRobot(), 1),
            (LongitudinalTorqueCar(), 1),
            (CartPole(), 1),
            (KinematicManipulator(2, 2), 1),
        ]
        for system, expected in arrow_cases:
            with self.subTest(system=system.name):
                self.assertEqual(resolved_primitive_count(system, Arrow), expected)
                geometry_smoke(system)
        boat = Boat2D()
        boat.show_hydrodynamic_forces = True
        self.assertEqual(resolved_primitive_count(boat, Arrow), 2)
        self.assertEqual(resolved_primitive_count(boat, TorqueArrow), 1)
        geometry_smoke(boat)
        torque_cases = [
            (Pendulum(), 1),
            (TwoIndependentPendulums(), 2),
            (Acrobot(), 1),
            (OneLinkManipulator(), 1),
            (TwoLinkManipulator(), 2),
        ]
        for system, expected in torque_cases:
            with self.subTest(system=system.name):
                self.assertEqual(
                    resolved_primitive_count(system, TorqueArrow), expected
                )
                geometry_smoke(system)


class TestCartPole(unittest.TestCase):
    def test_compile_and_graphics_contract(self):
        sys = CartPole()
        x = np.zeros(sys.n)
        u = np.zeros(sys.m)
        np.testing.assert_allclose(
            sys.compile(backend="numpy").f(x, u, 0.0), np.zeros(sys.n)
        )
        frame = resolve_draw_frame(sys)
        cart_boxes = [
            primitive for primitive in frame["primitives"] if isinstance(primitive, Box)
        ]
        self.assertEqual(len(cart_boxes), 1)
        self.assertEqual(cart_boxes[0].length_z, sys.cart_depth)
        self.assertEqual(sys.camera_scale, 10.0)
        wheels = [
            primitive
            for primitive in frame["primitives"]
            if isinstance(primitive, Circle) and primitive.color == "black"
        ]
        self.assertEqual(len(wheels), 2)
        self.assertAlmostEqual(wheels[0].radius, sys.wheel_radius)
        pole = next(p for p in frame["primitives"] if isinstance(p, Rod))
        self.assertAlmostEqual(pole.linewidth, sys.line_width)
        self.assertTrue(any((isinstance(p, Rod) for p in frame["primitives"])))
        geometry_smoke(sys)

    def test_noise_ports_add_disturbance_and_sensor_noise(self):
        sys = NoisyCartPole()
        self.assertEqual(sys.name, "NoisyCartPole")
        self.assertEqual(sys.inputs["d"].dim, 1)
        self.assertEqual(sys.inputs["n"].dim, 4)
        x = np.array([0.1, 0.2, 0.3, 0.4])
        F = np.array([1.0])
        w = np.array([0.5])
        v = np.array([0.01, 0.02, 0.03, 0.04])
        u = np.concatenate([F, w, v])
        np.testing.assert_allclose(sys.h(x, u), x + v)
        q, dq = x[:2], x[2:]
        np.testing.assert_allclose(
            sys.generalized_force(q, dq, u),
            sys.B(q) @ (F + w),
        )


class TestManipulatorCatalog(unittest.TestCase):
    def test_two_link_fk_matches_planar_geometry_tip(self):
        arm = TwoLinkManipulator()
        q = np.array([0.2, -0.1])
        tip, _ = planar_joint_positions(q, arm.lengths())
        np.testing.assert_allclose(arm.forward_kinematics(q), tip[-1])

    def test_ur5_forward_inverse_dynamics_roundtrip(self):
        arm = UR5Manipulator()
        rng = np.random.default_rng(1)
        for _ in range(8):
            q = rng.uniform(-1.0, 1.0, 6)
            v = rng.uniform(-1.0, 1.0, 6)
            u = rng.uniform(-5.0, 5.0, 6)
            qdd = arm.forward_dynamics(q, v, u)
            tau = arm.inverse_dynamics(q, v, qdd, u)
            np.testing.assert_allclose(
                tau, arm.generalized_force(q, v, u), rtol=0.0, atol=1e-10
            )
            qdd_rnea_h = arm.forward_dynamics_rnea_h(q, v, u)
            np.testing.assert_allclose(
                arm.inverse_dynamics_matrix(q, v, qdd_rnea_h, u),
                arm.generalized_force(q, v, u),
                rtol=0.0,
                atol=1e-10,
            )

    def test_ur5_params_override_and_skin(self):
        arm = UR5Manipulator()
        q = np.linspace(-0.4, 0.3, 6)
        params = dict(arm.params)
        params["gravity"] = 0.0
        np.testing.assert_allclose(arm.g(q, params), np.zeros(6), atol=1e-12)

        x = arm.q2x(q, np.zeros(6))
        frames = arm.tf(x, np.zeros(6))
        np.testing.assert_allclose(frames["joint6"][:3, 3], arm.forward_kinematics(q))
        geometry_smoke(arm, x, np.zeros(6))


@pytest.mark.jax
class TestBicycleDynRate(unittest.TestCase):
    def setUp(self):
        configure_jax(enable_x64=True)
        self.named = BicycleDynRate(named_ports=True)
        self.uy = BicycleDynRate()

    def test_inverse_propulsion_dynamics_inverts_wheel_spin(self):
        rate = self.named
        x = np.array([1.0, 2.0, 0.1, 3.0, 0.2, 0.05, 4.0, 0.1])
        u_rate = np.array([0.5, -0.1])

        tau = float(np.asarray(rate.inverse_propulsion_dynamics(x, u_rate)))
        tau_ground = float(
            np.asarray(rate.rear_wheel_ground_torque(x[3:6], x[6], x[7], rate.params))
        )
        w_dot = (tau - tau_ground) / rate.params["Jw_rear"]
        self.assertAlmostEqual(w_dot, u_rate[0], places=9)


# The params family: a method reads the params it is given


def stored(cls, **attributes):
    """A factory of ``cls`` whose stored params are the ones given (the defaults for None)."""

    def make(params=None):
        plant = cls()
        for name, value in attributes.items():
            setattr(plant, name, value)
        if params is not None:
            plant.params = params
        return plant

    make.__name__ = cls.__name__
    make.defaults = lambda: cls().params
    return make


def speed_two_link(params=None):
    """A velocity-controlled two-link arm; ``params`` are the arm's."""
    arm = TwoLinkManipulator()
    if params is not None:
        arm.params = params
    return KinematicManipulator.from_manipulator(arm)


speed_two_link.defaults = lambda: TwoLinkManipulator().params


PARAMS_CASES = [
    # The arms: kinematics, effector ports, frames and torque arcs
    (stored(OneLinkManipulator), "forward_kinematics", "l1", 3.0),
    (stored(OneLinkManipulator), "J", "l1", 3.0),
    (stored(OneLinkManipulator), "h_p", "l1", 3.0),
    (stored(OneLinkManipulator), "h_pdot", "l1", 3.0),
    (stored(OneLinkManipulator), "get_dynamic_geometry", "l1", 3.0),
    (stored(TwoLinkManipulator), "forward_kinematics", "l1", 0.7),
    (stored(TwoLinkManipulator), "J", "l2", 0.4),
    (stored(TwoLinkManipulator), "h_p", "l1", 0.7),
    (stored(TwoLinkManipulator), "h_pdot", "l2", 0.4),
    (stored(TwoLinkManipulator), "tf", "l1", 0.7),
    (stored(TwoLinkManipulator), "get_dynamic_geometry", "l1", 0.7),
    (stored(FiveLinkManipulator), "forward_kinematics", "l", np.full(5, 0.6)),
    (stored(FiveLinkManipulator), "J", "l", np.full(5, 0.6)),
    (stored(FiveLinkManipulator), "h_p", "l", np.full(5, 0.6)),
    (stored(FiveLinkManipulator), "h_pdot", "l", np.full(5, 0.6)),
    (stored(FiveLinkManipulator), "tf", "l", np.full(5, 0.6)),
    (stored(FiveLinkManipulator), "get_dynamic_geometry", "l", np.full(5, 0.6)),
    (speed_two_link, "tf", "l1", 0.7),
    (speed_two_link, "get_dynamic_geometry", "l2", 0.4),
    # The double pendulum and the acrobot: frames and torque arcs
    (stored(DoublePendulum), "tf", "l1", 1.5),
    (stored(DoublePendulum), "get_dynamic_geometry", "l1", 1.5),
    (stored(Acrobot), "tf", "l1", 1.5),
    (stored(Acrobot), "get_dynamic_geometry", "l1", 1.5),
    # The rotating cart-poles: frames
    (stored(RotatingCartPole), "tf", "l1", 1.4),
    (stored(UnderactuatedRotatingCartPole), "tf", "l2", 1.4),
    # The single pendulums: frames and torque arcs
    (stored(Pendulum), "get_dynamic_geometry", "l", 1.5),
    (stored(InvertedPendulum), "get_dynamic_geometry", "l", 1.5),
    (stored(TwoIndependentPendulums), "tf", "l", 1.5),
    (stored(TwoIndependentPendulums), "get_dynamic_geometry", "l", 1.5),
    # The mass-spring-damper chains: the ground spring drawn only when k ≠ 0
    (stored(SingleMass), "get_dynamic_geometry", "k", 0.0),
    (stored(TwoMass), "get_dynamic_geometry", "k1", 0.0),
    (stored(ThreeMass), "get_dynamic_geometry", "k1", 0.0),
    (stored(FloatingTwoMass), "get_dynamic_geometry", "k1", 1.0),
    # The mountain car: the bead on the hill
    (stored(MountainCar), "tf", "a", 0.7),
    (stored(MountainCar), "forward_kinematic_effector", "a", 0.7),
    # The dynamic bicycles: contact velocity and tire force arrows
    (stored(DynamicBicycle), "get_dynamic_geometry", "a", 1.3),
    (stored(DynamicBicycle), "get_dynamic_geometry", "Ca", 80000.0),
    # The kinematic car: its steered front wheels
    (stored(KinematicBicycle), "tf", "a", 3.0),
    # The longitudinal cars: the traction arrow
    (
        stored(LongitudinalSlipCar),
        "get_dynamic_geometry",
        "length",
        3.0,
    ),
    (
        stored(LongitudinalSlipCar),
        "get_dynamic_geometry",
        "mu_max",
        1.2,
    ),
    (
        stored(LongitudinalTorqueCar),
        "get_dynamic_geometry",
        "mu_max",
        1.2,
    ),
    (
        # Rolling at 10 m/s with the wheel near its rolling speed: the slip is not clipped
        stored(
            LongitudinalTorqueCar,
            x0=np.array([0.0, 10.0, 33.0, 0.0]),
        ),
        "get_dynamic_geometry",
        "wheel_radius",
        0.4,
    ),
    # The quarter car: the spring down to the road
    (stored(QuarterCar), "get_dynamic_geometry", "a", np.full(6, 0.4)),
    # The planar aircraft: its chords and its lift and drag arrows
    (stored(Plane2D), "tf", "l_t", 1.3),
    (stored(Plane2D), "get_dynamic_geometry", "rho", 1.5),
    # The boats: the thrust, hydrodynamic and current arrows
    (stored(Boat2D), "get_dynamic_geometry", "l_t", 4.0),
    (
        stored(Boat2D, show_hydrodynamic_forces=True),
        "get_dynamic_geometry",
        "damping_coef",
        np.array([20.0, 20.0, 200.0]),
    ),
    (stored(Boat2DWithCurrent), "tf", "loa", 7.0),
    (
        stored(Boat2DWithCurrent),
        "get_dynamic_geometry",
        "current_velocity",
        np.array([1.0, -0.5]),
    ),
    # The planar drones: the thrust arrows at the thrusters
    (stored(Drone2D), "get_dynamic_geometry", "thruster_offset", 0.7),
    (stored(Drone2DWithSideThruster), "get_dynamic_geometry", "thruster_offset", 0.7),
]


def opened(value):
    """A drawing opened into nested values: each primitive into its fields."""
    if isinstance(value, dict):
        return {key: opened(item) for key, item in value.items()}
    if isinstance(value, (list, tuple)):
        return [opened(item) for item in value]
    if hasattr(value, "__dict__"):
        return {key: opened(item) for key, item in vars(value).items()}
    return np.asarray(value)


def method_args(plant, method):
    """A state and input off the nominal ones; the joint angles for the kinematics."""
    rng = np.random.default_rng(0)
    x0 = np.asarray(plant.x0, dtype=float)
    u0 = np.asarray(plant.u_nominal, dtype=float)
    x = x0 + 0.3 * rng.standard_normal(x0.shape)
    u = u0 + 0.5 + 0.3 * rng.standard_normal(u0.shape)
    if method in ("forward_kinematics", "J", "forward_kinematic_effector"):
        return (x[: plant.dof],)
    return (x, u, 0.0)


def case_id(value):
    return getattr(value, "__name__", None)


@pytest.mark.parametrize("make, method, key, value", PARAMS_CASES, ids=case_id)
def test_a_method_reads_the_params_it_is_given(make, method, key, value):
    plant = make()
    params = {**make.defaults(), key: value}
    args = method_args(plant, method)

    given = opened(getattr(plant, method)(*args, params=params))
    from_stored = opened(getattr(make(params), method)(*args))
    default = opened(getattr(plant, method)(*args))

    np.testing.assert_equal(given, from_stored)
    with pytest.raises(AssertionError):
        np.testing.assert_equal(given, default)


# The dynamic bicycles on a law of the tire module


# The boat's damping: the current loads of the attack angle, smooth at rest


def test_boat_damping_is_the_attack_angle_current_load():
    boat = Boat2D()
    p = boat.params
    rng = np.random.default_rng(0)

    for vr in rng.uniform(-3.0, 3.0, (20, 3)):
        # X = −½ ρ A_FC C_X V², Y = −½ ρ A_LC C_Y V², N = −½ ρ A_LC L_oa C_N V² + …
        alpha = -np.arctan2(vr[1], vr[0])
        speed_squared = vr[0] ** 2 + vr[1] ** 2
        Cx, Cy, Cm = boat.current_coefficients(alpha)
        current_load = (
            -0.5
            * p["rho"]
            * speed_squared
            * np.array([p["Afc"] * Cx, p["Alc"] * Cy, p["Alc"] * p["loa"] * Cm])
        )
        yaw_drag = p["N_max"] * p["rho"] * p["Alc"] * p["loa"] * abs(vr[2]) * vr[2]
        expected = p["damping_coef"] * vr + current_load + [0.0, 0.0, yaw_drag]

        np.testing.assert_allclose(boat.damping(vr), expected, rtol=1e-12)


# The drivetrain bicycle: the full-size car launches, reaches its top speed, turns


# The car ladder's heading is psi, and the wheelbase is a + b


def test_the_saturated_linear_tire_given_runs_on_its_own_numbers():
    from minilink.dynamics.catalog.vehicles.tires import LinearSaturation

    v = np.array([10.0, 0.5, 0.2])
    u = np.array([35.3, 0.05])
    default = DynamicBicycle()
    given = DynamicBicycle(tire=LinearSaturation())  # Its defaults are rung 3's numbers

    assert given.params["tire"]["f"] == {
        "mu": 1.0,
        "Ca": 60000.0,
        "Ck": 100000.0,
        "v_eps": 0.1,
    }
    np.testing.assert_allclose(
        given.compute_tire_physics(v, u), default.compute_tire_physics(v, u), rtol=1e-12
    )
    assert given.solver_info["smallest_time_constant"] == pytest.approx(
        default.solver_info["smallest_time_constant"], rel=1e-12
    )


# Every car rung publishes one frame set, so any car look draws any rung


CAR_FRAMES = {"body", "axle_front", "wheel_fl", "wheel_fr"}


@pytest.mark.parametrize(
    "make",
    [
        KinematicBicycle,
        UdeSRacecar,
        DynamicBicycle,
        BicycleDynRate,
        DrivetrainBicycle,
        UdeSRacecarDyn,
    ],
    ids=lambda m: m.__name__,
)
def test_every_car_rung_publishes_the_car_frames_and_wears_any_car_look(make):
    car = make()
    frames = car.tf(np.zeros(car.n), np.zeros(car.m))

    assert CAR_FRAMES <= set(frames)
    for look in (car_skin_2d, car_skin_3d):
        assert set(look(car)) - {"world"} <= set(frames)


def test_the_push_stays_in_the_friction_cone_and_turns_with_the_scene():
    plant = PushT()
    rng = np.random.default_rng(0)
    mu = plant.params["mu"]
    contacts = 0
    for _ in range(500):
        p = rng.uniform([-0.09, -0.12], [0.09, 0.07])
        r, n, distance = plant.nearest_point(p, plant.params)
        if not 0.013 < distance < 0.015:
            continue
        u = rng.uniform(-0.1, 0.1, 2)
        dx = plant.f(np.array([*p, 0.0, 0.0, 0.0]), u)
        lam = dx[2:4]
        lam_n = n @ lam
        lam_t = n[0] * lam[1] - n[1] * lam[0]
        contacts += lam_n > 0.0
        assert lam_n >= -1e-12
        assert abs(lam_t) <= mu * lam_n + 1e-9

        # The whole scene turned by a quarter turn
        R = np.array([[0.0, -1.0], [1.0, 0.0]])
        dx_turned = plant.f(np.array([*(R @ p), 0.0, 0.0, np.pi / 2]), R @ u)
        assert np.allclose(dx_turned[2:4], R @ lam, atol=1e-9)
        assert np.isclose(dx_turned[4], dx[4], atol=1e-9)
    assert contacts > 5
