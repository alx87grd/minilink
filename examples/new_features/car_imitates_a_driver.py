"""A car learns to drive from demonstrations: behavior cloning, a diffusion policy, MPC and PPO on one task."""

import numpy as np

from minilink import PlanningProblem, QuadraticCost, System, Uniform
from minilink.catalog import KinematicBicycle
from minilink.control import ModelPredictiveController
from minilink.core import CallableSet, Gaussian, array_module
from minilink.core.distributions import CounterKey, child_seed, sample_index
from minilink.graphical.catalog import Circle, Line
from minilink.learning import (
    EpisodeKeyboard,
    ImitationLearningPlanner,
    ReinforcementLearningPlanner,
    collect_demonstrations,
)
from minilink.planning import (
    MPPIPlanner,
    Scene,
    Sphere,
    mount,
    point_probe,
    quadratic_hinge,
)

########################################################
### Tunables
########################################################

EXPERT = "script"  # or "keyboard": drive the demonstrations yourself
N_DEMOS = 60
PPO = True  # False: skip the reinforcement learning

########################################################
### The plant: a car in a lane, an obstacle in its way
########################################################

dt = 0.1  # [s]
cruise = 3.0  # [m/s]
finish = 5.0  # [m]
obstacle_radius = 1.5  # [m]


class ObstacleLane(KinematicBicycle):
    """The bicycle, drawn with its lane, the obstacle and the finish line."""

    def get_kinematic_geometry(self):
        geometry = super().get_kinematic_geometry()
        lane = Line([[-12.0, 0.0, 0.0], [14.0, 0.0, 0.0]], color="gray")
        line = Line([[finish, -1.0, 0.0], [finish, 1.0, 0.0]], color="green")
        obstacle = Circle(radius=obstacle_radius, color="red", fill=True)
        geometry["world"] = [*geometry.get("world", []), lane, line, obstacle]

        return geometry


plant = ObstacleLane()
plant.camera_follow_frame = None
plant.camera_scale = 12.0
plant.state.lower = np.array([-12.0, -5.0, -np.pi])
plant.state.upper = np.array([16.0, 5.0, np.pi])
plant.inputs["u"].lower = np.array([2.0, -0.5])
plant.inputs["u"].upper = np.array([4.0, 0.5])
plant.inputs["u"].nominal_value = np.array([cruise, 0.0])

########################################################
### The task: past the finish line, clear of the obstacle
########################################################

scene = Scene(obstacles=[Sphere((0.0, 0.0), obstacle_radius)])
clearance = scene.clearance_field(mount(point_probe(), on=plant))

cost = QuadraticCost.from_system(
    plant,
    x_bar=np.zeros(3),
    u_bar=np.array([cruise, 0.0]),
    Q=np.diag([0.0, 1.0, 2.0]),
    R=np.diag([2.0, 1.0]),
) + clearance.as_cost(weight=50.0, shaping=quadratic_hinge(threshold=1.0))


def past_the_line(x, t=0.0, params=None):
    """In the lane past the finish line."""
    xp = array_module(x)

    # x ≥ finish, |y| ≤ 1
    margins = xp.stack([x[0] - finish, 1.0 - x[1], 1.0 + x[1]])

    return margins


problem = PlanningProblem(
    plant,
    x0=Uniform([-9.0, -0.5, -0.1], [-7.0, 0.5, 0.1]),
    cost=cost,
    X=plant.state.box & clearance.as_set(),
    U=plant.input_box,
    Xf=CallableSet(past_the_line),
    horizon=6.0,
)

########################################################
### The expert: a driver that passes left or right at random
########################################################


class Driver(System):
    """Steer to a point ahead, on the side drawn for the trajectory up to the obstacle, on the lane after it; a noisy hand."""

    is_random = True

    def __init__(self):
        super().__init__()
        self.params = {"seed": 0, "offset": 2.3, "lookahead": 3.0, "gain": 1.2}
        self.add_input_port("y", dim=3)
        self.add_output_port("u", dim=2, function=self.ctl, dependencies="all")

    def ctl(self, x, u, t=0.0, params=None):
        params = self.params if params is None else params
        xp = array_module(u, t)

        seed = params["seed"]
        offset = params["offset"]
        L = params["lookahead"]
        gain = params["gain"]
        hand = Gaussian(np.zeros(2), [0.2, 0.05])

        # The side of the trajectory, draw 0, and the noise of the tick, draw k + 1
        k = sample_index(t, dt)
        side = xp.sign(hand.sample(CounterKey(seed, 0))[0])
        w = hand.sample(CounterKey(seed, k + 1))

        # Bearing of the point ahead, from the heading
        y_bar = xp.where(u[0] < 0.5, offset * side, 0.0)
        bearing = xp.arctan2(y_bar - u[1], L) - u[2]

        # u = [v, δ] + w, within the car's bounds
        command = xp.stack([cruise + w[0], gain * bearing + w[1]])
        command = xp.clip(command, plant.inputs["u"].lower, plant.inputs["u"].upper)

        return command

    def realize(self, key):
        seed = self.params["seed"] if key is None else child_seed(key, "seed")

        return dict(self.params, seed=seed)


if EXPERT == "keyboard":
    # Left and right steer, up and down change the speed, escape stops
    expert = EpisodeKeyboard(key_axes=[("up", "down"), ("left", "right")])
else:
    expert = Driver() % dt

demonstrations = collect_demonstrations(problem, expert, N_DEMOS, dt=dt)

########################################################
### Two policies fitted to the demonstrations
########################################################

# One input per state: the mean of the two sides
cloning = ImitationLearningPlanner(problem, demonstrations, hidden=(128, 128)).solve()
print(cloning)

# A sequence of inputs, drawn on one side or the other
diffusion = ImitationLearningPlanner(
    problem,
    demonstrations,
    method="diffusion",
    hidden=(128, 128),
    n_steps=16,
    n_applied=8,
    n_iterations=20_000,
).solve()
print(diffusion)

########################################################
### MPC on the same cost
########################################################

mppi = MPPIPlanner(
    problem.replace(x0=np.array([-8.0, 0.0, 0.0]), X0=None, horizon=2.0, Xf=None),
    dt=dt,
    n_rollouts=512,
    alpha=1.0,
)
mpc = ModelPredictiveController(mppi) % dt

policies = {"MPC": mpc, "Cloning": cloning, "Diffusion": diffusion}

########################################################
### PPO on the same cost, without demonstrations
########################################################

if PPO:
    ppo = ReinforcementLearningPlanner(
        problem,
        dt=dt,
        n_rollouts=32,
        n_steps_per_update=128,
        batch_size=256,
        gamma=0.99,
    ).solve(n_timesteps=600_000)
    print(ppo)
    policies["PPO"] = ppo

########################################################
### One judge
########################################################

comparison = problem.compare(policies, n_trials=100, key=1)
print(comparison)
comparison.plot_simulated_trajectory(signals="x")

########################################################
### The diffusion policy at the wheel
########################################################

plant.x0 = np.array([-8.0, 0.0, 0.0])
closed_loop = diffusion.controller @ plant
closed_loop.plot_diagram()
traj = closed_loop.compute_trajectory(tf=6.0)
plant.plot_trajectory(traj.of("plant"))
closed_loop.animate()
