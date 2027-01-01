"""Tires, terrain, the racecar and the 3-D car."""

import numpy as np
import pytest

from minilink import KinematicBicycle
from minilink.catalog import (
    DrivetrainBicycle,
    DynamicBicycle,
    FormulaCar3D,
    UdeSRacecar,
    UdeSRacecarDyn,
)
from minilink.core.backends import configure_jax
from minilink.core.diagram import DiagramSystem
from minilink.core.system import DynamicSystem, automatic_step_of
from minilink.dynamics.catalog.vehicles.dynamic_bicycle import BicycleDynRate
from minilink.dynamics.catalog.vehicles.propulsion import LongitudinalSlipCar
from minilink.dynamics.catalog.vehicles.suspension_car import (
    SuspensionCar3D,
)
from minilink.dynamics.catalog.vehicles.terrain import (
    Bumps,
    Slope,
    Terrain,
    TerrainBlock,
)
from minilink.dynamics.catalog.vehicles.tires import (
    BrushTire,
    LinearSaturation,
    LinearTire,
    MagicFormulaTire,
    brush_saturation,
    smooth_floor,
    tire_slip,
)
from minilink.graphical.catalog import (
    car_skin_3d,
    formula_car_skin_3d,
    offroad_car_skin_3d,
)

MU = 0.9
FZ = 1200.0
C_KAPPA = 10.0
C_ALPHA = 13.0

LAWS = [LinearTire, BrushTire, MagicFormulaTire]


def make(law):
    """The law on this module's numbers."""
    return law(mu=MU, c_alpha=C_ALPHA, c_kappa=C_KAPPA)


def forces(law, kappa, alpha, Fz=FZ):
    """The law's forces on this module's numbers."""
    Fx, Fy = make(law).forces(kappa, alpha, Fz)

    return np.asarray(Fx), np.asarray(Fy)


def test_the_three_laws_agree_at_small_slip():
    """Up to a slip demand of 0.3 the laws differ by less than 5 % of ``mu Fz``."""
    z = np.linspace(0.0, 0.3, 61)
    alpha = z * MU / C_ALPHA

    lateral = [forces(law, 0.0 * alpha, alpha)[1] for law in LAWS]

    for i in range(3):
        for j in range(i + 1, 3):
            assert np.max(np.abs(lateral[i] - lateral[j])) < 0.05 * MU * FZ


def saturated_linear_forces(vx, vy, w, R, Fz, Ca, Ck, mu, v_min_epsilon):
    """The saturated linear tire written out at one contact: the law's reference."""
    kappa, alpha = tire_slip(vx, vy, w, R, v_min_epsilon)
    Fx = Ck * kappa
    Fy = Ca * alpha
    F_max = mu * Fz
    F_total = np.sqrt(Fx**2 + Fy**2)
    ratio = np.where(F_total > F_max, F_max / np.maximum(F_total, 1e-12), 1.0)

    return Fx * ratio, Fy * ratio


def test_linear_saturation_is_its_reference_bit_for_bit():
    """The law gives the reference's bits: linear inside the circle, on it beyond."""
    rng = np.random.default_rng(3)
    vx = 10.0 * rng.standard_normal(500)
    vy = 2.0 * rng.standard_normal(500)
    w = 30.0 * rng.standard_normal(500)
    R, Fz, Ca, Ck, mu, v_eps = 0.3, 7357.5, 60000.0, 100000.0, 1.0, 0.1

    tire = LinearSaturation(mu=mu, Ca=Ca, Ck=Ck, v_eps=v_eps)
    kappa, alpha = tire.slip(vx, vy, w, R)
    Fx, Fy = tire.forces(kappa, alpha, Fz)
    Fx_ref, Fy_ref = saturated_linear_forces(vx, vy, w, R, Fz, Ca, Ck, mu, v_eps)

    np.testing.assert_array_equal(Fx, Fx_ref)
    np.testing.assert_array_equal(Fy, Fy_ref)


def test_the_smooth_floor_lifts_off_smoothly():
    """``max(F, 0)`` away from zero, ``F_eps / 2`` at zero."""
    F_eps = 1.0

    assert smooth_floor(1.0e3, F_eps) == pytest.approx(1.0e3)
    assert smooth_floor(-1.0e3, F_eps) == pytest.approx(0.0, abs=1e-3)
    assert smooth_floor(0.0, F_eps) == pytest.approx(0.5 * F_eps)


def test_saturation_is_c1_at_the_sliding_threshold():
    """Value and slope match at z = 3, where the contact patch finishes sliding."""
    z = 3.0
    step = 1.0e-6

    left = brush_saturation(z - step)
    right = brush_saturation(z + step)
    slope_left = (brush_saturation(z - step) - brush_saturation(z - 2 * step)) / step
    slope_right = (brush_saturation(z + 2 * step) - brush_saturation(z + step)) / step

    assert left == pytest.approx(right, abs=1e-6)
    assert brush_saturation(z) == pytest.approx(1.0 / 3.0)
    assert slope_left == pytest.approx(slope_right, abs=1e-5)
    assert slope_left == pytest.approx(-1.0 / 9.0, abs=1e-4)


TERRAINS = [Terrain, Slope, Bumps]

RNG = np.random.default_rng(11)
X = 4.0 * RNG.standard_normal(50)
Y = 4.0 * RNG.standard_normal(50)


@pytest.mark.parametrize("make", TERRAINS, ids=lambda m: m.__name__)
def test_the_gradient_is_the_derivative_of_the_height(make):
    """The closed-form gradient against a central difference of the height."""
    terrain = make()
    h = 1.0e-6

    dz_dx, dz_dy = terrain.gradient(X, Y)
    fd_x = (terrain.height(X + h, Y) - terrain.height(X - h, Y)) / (2.0 * h)
    fd_y = (terrain.height(X, Y + h) - terrain.height(X, Y - h)) / (2.0 * h)

    np.testing.assert_allclose(dz_dx, fd_x, atol=1e-8)
    np.testing.assert_allclose(dz_dy, fd_y, atol=1e-8)


class Points(DynamicSystem):
    """Fixed points in the plane: ``[x_1 … x_n, y_1 … y_n]``, held."""

    def __init__(self, n_points):
        super().__init__(state_dim=2 * n_points, input_dim=1, output_dim=2 * n_points)

    def f(self, x, u, t=0.0, params=None):
        return 0.0 * x

    def h(self, x, u, t=0.0, params=None):
        return x


def test_the_block_in_a_diagram_returns_the_fields_at_its_input_points():
    bumps = Bumps()
    points = Points(4)
    points.x0 = np.array([0.1, 0.7, 1.3, -0.4, 0.2, -0.5, 0.9, 1.6])
    p_x = points.x0[:4]
    p_y = points.x0[4:]
    diagram = DiagramSystem()
    diagram.add_subsystem(points, "wheels")
    diagram.add_subsystem(TerrainBlock(bumps, n_points=4), "terrain")
    diagram.connect("wheels", "y", "terrain", "u")

    assert diagram.params["terrain"]["terrain"] is bumps.params  # One home
    run = diagram.compute_trajectory(
        tf=0.1, record=["terrain:height", "terrain:gradient", "terrain:friction"]
    )

    np.testing.assert_allclose(
        run.signals["terrain:height"][:, -1], bumps.height(p_x, p_y)
    )
    np.testing.assert_allclose(
        run.signals["terrain:gradient"][:, -1],
        np.concatenate(bumps.gradient(p_x, p_y)),
    )
    np.testing.assert_allclose(
        run.signals["terrain:friction"][:, -1], bumps.friction(p_x, p_y)
    )


def test_ports_and_state_layout():
    """Nine states, two bounded commands, and the sensor ports the demos read."""
    car = UdeSRacecarDyn()
    named = UdeSRacecarDyn(named_ports=True)

    assert car.n == 9
    assert list(car.inputs) == ["u"]  # One stacked port, the bicycle rungs' convention
    assert car.inputs["u"].upper == pytest.approx(
        [car.params["P_max"], car.params["delta_max"]]
    )
    assert list(named.inputs) == ["P_cmd", "delta_cmd"]
    assert named.inputs["P_cmd"].upper == pytest.approx(car.params["P_max"])
    assert named.inputs["delta_cmd"].lower == pytest.approx(-car.params["delta_max"])
    assert set(car.outputs) == {
        "y",
        "x",
        "speed",
        "slip",
        "grip",
        "imu",
        "power",
        "ltr",
    }
    assert car.h(car.x0, np.zeros(car.m)).shape == (9,)


@pytest.mark.jax
@pytest.mark.parametrize(
    "make", [UdeSRacecarDyn, DrivetrainBicycle], ids=lambda m: m.__name__
)
def test_the_automatic_step_keeps_euler_stable_at_rest(make):
    """The hint's step, ``Δt = 0.1 τ``, keeps ``|λ| Δt < 2`` on the plant's stiffest mode.

    Measured on the Jacobian at rest, where the slip denominators sit on their floor
    and the tire modes are stiffest, rather than on the formula that produced the
    hint, so that a mode the estimate forgets shows up here.
    """
    jax = pytest.importorskip("jax")
    configure_jax(enable_x64=True)
    jnp = jax.numpy
    car = make(named_ports=False)
    dt = automatic_step_of(car.solver_info)

    A = np.asarray(jax.jacfwd(car.f)(jnp.zeros(car.n), jnp.zeros(2)))
    fastest_rate = np.abs(np.linalg.eigvals(A)).max()

    assert fastest_rate * dt < 2.0
    assert 10.0 * dt <= min(car.params["engine_tau"], car.params["steering_tau"])


def test_top_speed_is_set_by_the_power_and_the_drag():
    """Full power on a straight settles at a steady speed, with the power budget closed."""
    car = UdeSRacecarDyn()
    p = car.params
    n = 2001
    car.x0 = np.zeros(car.n)

    u = np.vstack([np.full(n, p["P_max"]), np.zeros(n)])
    traj = car.compute_trajectory(u=u, tf=25.0, n_samples=n, verbose=False)

    top_speed = traj.x[3, -1]
    assert 9.0 < top_speed < 12.0
    assert abs(car.f(traj.x[:, -1], np.array([p["P_max"], 0.0]))[3]) < 0.05
    P, P_wheel = car.power(traj.x[:, -1], np.zeros(2))
    assert P == pytest.approx(p["P_max"], rel=1e-3)
    assert P_wheel <= p["P_max"] + 1e-9


@pytest.mark.parametrize(
    "make",
    [
        KinematicBicycle,
        DynamicBicycle,
        BicycleDynRate,
        DrivetrainBicycle,
        UdeSRacecar,
        UdeSRacecarDyn,
    ],
    ids=lambda make: make.__name__,
)
def test_every_bicycle_gives_its_state_on_x_and_closes_a_state_feedback(make):
    """``y`` and ``x`` are the state, labeled by it; ``StateFeedback @ car`` wires on every rung."""
    from minilink.control.state import StateFeedback

    car = make()
    x = np.arange(car.n, dtype=float)

    assert car.outputs["x"].labels == car.state.labels == car.outputs["y"].labels
    assert car.outputs["x"].units == car.state.units
    assert car.outputs["x"].compute(
        x, np.zeros(car.m), 0.0, car.params
    ) == pytest.approx(x)

    closed_loop = StateFeedback(np.zeros((car.m, car.n))) @ car
    assert closed_loop.n == car.n


DYNAMIC_RUNGS = [DynamicBicycle, BicycleDynRate, DrivetrainBicycle]


def rung_point(car, rng):
    """A state and an input of the rung at cruise, its rear wheel near rolling."""
    x = rng.normal(0.0, 1.0, car.n)
    x[3] += 8.0
    u = rng.normal(0.0, 1.0, car.m) * np.where(np.arange(car.m) == 0, 10.0, 0.1)
    rolling = x[3] / car.params["r_r"] * (1.0 + 0.05 * rng.normal())
    if car.n >= 8:
        x[6] = rolling
    else:
        u[0] = rolling

    return x, u


@pytest.mark.parametrize("make", DYNAMIC_RUNGS, ids=lambda make: make.__name__)
def test_every_dynamic_rung_publishes_its_physics(make):
    """``speed``, ``slip``, ``grip``, ``imu`` and ``ltr`` on each rung, its ``imu`` its own ``v̇ + ω × v``."""
    car = make()
    rng = np.random.default_rng(1)

    assert {"speed", "slip", "grip", "imu", "ltr"} <= set(car.outputs)
    assert car.outputs["grip"].labels == ["phi_f", "phi_r"]
    assert car.outputs["ltr"].labels == ["LTR_x", "LTR_y"]

    for _ in range(10):
        x, u = rung_point(car, rng)
        dx = car.f(x, u)
        vx, vy, r = x[3:6]

        # The specific force at the centre of gravity is the body's: a = v̇ + ω × v
        specific_force = np.array([dx[3] - r * vy, dx[4] + r * vx])
        assert car.imu(x, u)[:2] == pytest.approx(specific_force, abs=1e-9)
        assert car.speed(x, u) == pytest.approx([vx])
        assert np.all(car.grip(x, u) >= 0.0)


def test_the_ports_read_the_input_only_where_the_wheel_rate_and_steer_are_inputs():
    """On the dynamic bicycle they are inputs: its ports move with ``u``; above it, they are states."""
    rng = np.random.default_rng(2)
    for make in DYNAMIC_RUNGS:
        car = make()
        x, u = rung_point(car, rng)
        moved = u + np.array([5.0, 0.1])
        reads_u = make is DynamicBicycle

        for port in ("slip", "grip", "imu", "ltr"):
            compute = car.outputs[port].compute
            changed = not np.allclose(
                compute(x, u, 0.0, None), compute(x, moved, 0.0, None)
            )
            assert changed == reads_u, (make.__name__, port)
            assert (car.outputs[port].dependencies == "all") == reads_u


def cruising(car, v, **states):
    """The car rolling straight at ``v`` at its ride height, the rear wheels matched."""
    x = car.x0.copy()
    x[3] = v
    x[6] = v / car.params["r_r"]
    for index, value in states.items():
        x[int(index[1:])] = value
    return x


# The car on the terrains


def test_the_wheel_frames_sit_at_the_hubs_and_the_contact_vectors_draw():
    car = SuspensionCar3D(wheel_angles=True)
    car.show_contact_vectors = True
    x = car.x0.copy()

    frames = car.tf(x, np.zeros(2))
    arrows = car.get_dynamic_geometry(x, np.zeros(2))

    for wheel in car.wheels:
        hub = frames[f"wheel_{wheel}"][:3, 3]
        assert hub[2] == pytest.approx(car.params["r_f"], abs=1e-9)
    assert len(arrows["world"]) == 8


# The presets and their looks


@pytest.mark.parametrize(
    "skin", [car_skin_3d, formula_car_skin_3d, offroad_car_skin_3d]
)
def test_a_3d_look_fits_the_3d_car_and_the_bicycle(skin):
    for car in (
        SuspensionCar3D(wheel_angles=True),
        DrivetrainBicycle(wheel_angles=True),
    ):
        car.skin = skin

        look = car.skin(car)
        frames = car.tf(car.x0, np.zeros(2))

        assert set(look) - {"world"} <= set(frames)


def test_the_front_axle_frame_sits_on_the_ground_between_its_contacts():
    car = SuspensionCar3D(terrain=Slope())
    x = car.x0.copy()
    x[0] = -10.0
    x[9] = car.terrain.height(-10.0, 0.0) + car.params["h_cg"]
    x[11] = -0.1

    frames = car.tf(x, np.zeros(2))
    corners = car.corner_geometry(x)
    axle = frames["axle_front"][:3, 3]

    assert np.allclose(axle, 0.5 * (corners["C"][0] + corners["C"][1]))
    assert axle[2] == pytest.approx(car.terrain.height(axle[0], axle[1]), abs=1e-3)


# The ladder: the same car as the drivetrain bicycle, a model of its own


def test_the_drive_and_the_servo_are_the_drivetrain_bicycle_s():
    """Rolling straight on flat ground, ``[w_rear_dot, delta_dot, P_dot]`` agree."""
    car = SuspensionCar3D()
    bicycle = DrivetrainBicycle()
    rng = np.random.default_rng(3)

    for _ in range(10):
        x = cruising(car, rng.uniform(2.0, 30.0))
        x[6] *= rng.uniform(0.9, 1.2)  # The rear wheels slipping
        x[7] = rng.uniform(-0.7, 0.7)
        x[8] = rng.uniform(-1.0e5, 1.0e5)
        u = np.array([rng.uniform(-2.0e5, 2.0e5), rng.uniform(-1.0, 1.0)])

        rates_3d = car.f(x, u)[6:9]
        rates_planar = bicycle.f(x[:9], u)[6:9]

        # The rear load differs by the lift-off's smooth corner only
        np.testing.assert_allclose(rates_3d, rates_planar, rtol=1e-3, atol=1e-6)


# The terrain in time, and the numbers a preset or a user changes


def test_the_wheel_angles_only_add_two_states_to_the_racecar():
    x = np.array([1.0, 0.4, 0.2, 4.0, -0.3, 0.8, 85.0, 0.1, 30.0, 2.0, 3.0])
    u = np.array([40.0, 0.2])
    car = UdeSRacecarDyn(wheel_angles=True)
    dx = car.f(x, u)
    np.testing.assert_allclose(dx[:9], UdeSRacecarDyn().f(x[:9], u))
    assert dx[9] == pytest.approx(x[6])
    assert dx[10] > 0.0
    np.testing.assert_allclose(car.tf(x, u)["body"][:2, 3], x[:2])


def test_a_friction_map_lowers_the_grip_of_the_axle_on_it_only():
    class IceAhead(Terrain):
        """Ice where x > 0."""

        def friction(self, x, y, t=0.0, params=None):
            return np.where(x > 0.0, 0.1, 1.0)

    car = DrivetrainBicycle(named_ports=False, terrain=IceAhead())
    v, u = np.array([10.0, 1.0, 0.0]), np.array([10.0 / 0.3, 0.0])
    _, front, _, rear = car.compute_tire_physics(v, u, q=np.zeros(3))
    _, front_dry, _, rear_dry = car.compute_tire_physics(
        v, u, q=np.array([-5.0, 0.0, 0.0])
    )
    assert abs(front) < 0.2 * abs(front_dry)
    assert rear == rear_dry


def test_the_axle_nearer_the_centre_of_gravity_carries_more():
    car = FormulaCar3D()
    car.params["a"], car.params["b"] = 0.8, 1.4
    fl, fr, rl, rr = np.asarray(car.loads(car.rest_state(), np.zeros(car.m)))

    # Vertical and pitch balance at rest: ΣFz = m g, a F_front = b F_rear
    weight = car.params["mass"] * car.params["gravity"]
    assert fl + fr + rl + rr == pytest.approx(weight, rel=1e-2)
    assert 0.8 * (fl + fr) == pytest.approx(1.4 * (rl + rr), rel=1e-2)


@pytest.mark.parametrize("slip", [0.02, -0.02])
def test_the_load_moves_off_the_driven_axle_with_the_acceleration(slip):
    car = LongitudinalSlipCar()
    car.params.update(xc=0.9, yc=0.6, length=2.3, mass=3.0, rho=1.2, cdA=0.4)
    p, v = car.params, 5.0
    a = car.f(np.array([0.0, v]), np.array([slip]))[1]

    # m a = μ N − ½ ρ CdA v², with N = m (g x_c − a y_c) / L
    mu = np.tanh(p["mu_slope"] * slip / 2) * p["mu_max"]
    N = p["mass"] * (p["gravity"] * p["xc"] - a * p["yc"]) / p["length"]
    drag = 0.5 * p["rho"] * p["cdA"] * v**2
    assert p["mass"] * a == pytest.approx(mu * N - drag, rel=1e-10)
