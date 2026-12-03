"""A drone learns to fly: a neural law trained by reinforcement to bring a planar drone back to hover."""

import jax
import numpy as np

from minilink import (
    CostFunction,
    Drone2D,
    Gaussian,
    PlanningProblem,
    ReinforcementLearningPlanner,
    control,
    jacobian,
    poles,
)
from minilink.analysis import plot_region_of_attraction, region_of_attraction

########################################################
### Tunables
########################################################

TRAINING_TIMESTEPS = 600_000

########################################################
### The plant
########################################################


class NormalizedDrone(Drone2D):
    def __init__(self):
        super().__init__()
        self.params["mass"] = 1.0
        self.params["inertia"] = 0.1
        self.inputs["u"].lower = np.array([-1.0, -1.0])
        self.inputs["u"].upper = np.array([1.0, 1.0])
        self.state.upper = np.array([10.0, 10.0, 2.0 * np.pi, 10.0, 10.0, 10.0])
        self.state.lower = -self.state.upper

    def thrusts(self, u, params):
        mass = params["mass"]
        gravity = params["gravity"]

        # T = m g (½ + 0.2 u): half the weight each at u = 0
        T = mass * gravity * (0.5 + 0.2 * u)

        return T

    def f(self, x, u, t=0.0, params=None):
        params = self.params if params is None else params

        dx = super().f(x, self.thrusts(u, params), t, params)

        return dx

    def get_dynamic_geometry(self, x, u, t=0, params=None):
        params = self.params if params is None else params

        return super().get_dynamic_geometry(x, self.thrusts(u, params), t, params)


plant = NormalizedDrone()

########################################################
### The task
########################################################


class HoverCost(CostFunction):
    def g(self, x, u, t=0.0, params=None):
        Q = np.diag([1.0, 1.0, 6.0, 0.1, 0.1, 0.1])
        R = 0.001 * np.eye(2)

        g = x @ Q @ x + u @ R @ u

        return g

    def h(self, x, t=0.0, params=None):
        return 0.0


problem = PlanningProblem(
    plant,
    cost=HoverCost(),
    x0=Gaussian(np.zeros(6), [5.0, 5.0, 1.0, 1.0, 1.0, 0.2]),
    U=plant.input_box,
    horizon=np.inf,
)

########################################################
### Reinforcement learning
########################################################

planner = ReinforcementLearningPlanner(
    problem,
    dt=0.05,
    normalize=False,
    n_rollouts=1,
    n_steps_per_update=2048,
    batch_size=64,
    gamma=0.99,
)
planner.solve(n_timesteps=TRAINING_TIMESTEPS)
planner.plot_learning_curve()
planner.plot_control_law()

########################################################
### Simulation of the closed-loop
########################################################

controller = planner.controller

plant.x0 = np.array([-1.0, -2.0, 1.0, 0.0, 0.0, 0.0])
closed_loop = controller @ plant
closed_loop.plot_diagram()
closed_loop.compute_trajectory(tf=10.0, dt=0.01)
closed_loop.plot_trajectory()
closed_loop.animate()

########################################################
### Monte Carlo: J over starts x0 ~ N(0, Σ)
########################################################

# Many flights from random starts, each scored by the hover cost J: its mean, spread and
# worst case, and every flight drawn as one faint line
comparison = problem.compare(
    PPO=controller, dt=0.05, n_trials=100, episode_length=10.0, key=1
)
print("\nMonte Carlo: the hover cost J over random starts x0 ~ N(0, Σ)\n")
print(comparison)
comparison.plot_simulated_trajectory(signals="x")

########################################################
### Analysis
########################################################

hover = np.zeros(6)

# The network's local gain at hover, K = ∂u/∂x: how much each rotor command moves when
# one state moves a little (a row per rotor, a column per state)
print(
    "\nThe network's local gain at hover, K = ∂u/∂x (rows: rotors, columns: states)\n"
)
print(jacobian(closed_loop, of="controller:u", wrt="x", x_bar=hover))

# The closed loop's poles at hover, eig(A + B K): the network linearized like any law;
# every real part negative means hover is locally stable
print(
    "\nThe closed loop's poles at hover, eig(A + B K): stable when every real part < 0\n"
)
print(poles(closed_loop, x_bar=hover))

# A gust on the left rotor's command, seen in the height: z(jω) / d(jω), the loop with a
# disturbance input d added to the command, since the learned law has no reference
print("\nBode: a gust d on the left rotor's command, seen in the height z(jω) / d(jω)")
disturbed_loop = control.closed_loop(
    controller, plant, reference=False, disturbance=True
)
disturbed_loop.plot_diagram()
disturbed_loop.plot_bode(x_bar=hover, of=("y", 1), wrt=("d", 0))

# Region of attraction: {x : V(x) <= c} with V(x) = (x - x*)ᵀ P (x - x*), a set of states
# proven to return to the equilibrium x*, drawn on the (x, y) plane
region = region_of_attraction(closed_loop, hover)
print("\nRegion of attraction, {x : V(x) <= c}: states proven to return to hover\n")
print(region)
plot_region_of_attraction(closed_loop, region, x_axis=0, y_axis=1)

# The Monte Carlo cost J(p) on the same draws, compiled once on JAX: p holds every number of
# the loop (plant, network, cost, starts), and ∂J/∂p comes through the network in one pass
J = problem.compile(controller, dt=0.05, backend="jax", episode_length=10.0)
runs = J.realize(key=1, n_trials=100)
dJ = jax.grad(J)(runs)
print(
    "\nThe Monte Carlo cost J and its gradient ∂J/∂m with respect to the drone's mass\n"
)
print(J(runs))
print(dJ["plant"]["mass"])
