"""An expert with two answers: the denoising field of a diffusion policy, beside the mean of behavior cloning."""

import jax.numpy as jnp
import numpy as np

from minilink import DynamicSystem, PlanningProblem, QuadraticCost, System, Uniform
from minilink.core import CallableSet
from minilink.core.distributions import child_seed, standard_uniform
from minilink.learning import (
    ImitationLearningPlanner,
    animate_denoising,
    collect_demonstrations,
    plot_denoising_field,
    plot_policy_draws,
    plot_sequence_draws,
)

########################################################
### The task: reach either side, x = −1 or x = 1
########################################################

dt = 0.1  # [s]


class Cart(DynamicSystem):
    """A cart driven in velocity: ``dx = u``."""

    def __init__(self):
        super().__init__(1, input_dim=1, output_dim=1)
        self.params = {}
        self.state.lower = np.array([-1.2])
        self.state.upper = np.array([1.2])
        self.inputs["u"].lower = np.array([-1.0])
        self.inputs["u"].upper = np.array([1.0])

    def f(self, x, u, t=0.0, params=None):
        return u


def on_a_side(x, t=0.0, params=None):
    """Near one of the two sides: ``x² ≥ 0.8``."""
    return x**2 - 0.8


plant = Cart()
problem = PlanningProblem(
    plant,
    x0=Uniform([-0.6], [0.6]),
    cost=QuadraticCost.from_system(plant, x_bar=[0.0], Q=np.eye(1), R=np.eye(1)),
    U=plant.input_box,
    Xf=CallableSet(on_a_side),
    horizon=3.0,
)

########################################################
### The expert: a side drawn at random for each run
########################################################


class Driver(System):
    """Go to the side ``s = ±1`` of the run: ``u = 3 (s − x)``, within the input's bounds."""

    is_random = True

    def __init__(self):
        super().__init__()
        self.params = {"seed": 0}
        self.add_input_port("y", dim=1)
        self.add_output_port("u", dim=1, function=self.ctl, dependencies=("y",))

    def ctl(self, x, u, t=0.0, params=None):
        params = self.params if params is None else params

        seed = params["seed"]

        s = jnp.sign(standard_uniform(seed, 0, 1) - 0.5)
        v = jnp.clip(3.0 * (s - u), -1.0, 1.0)

        return v

    def realize(self, key):
        seed = self.params["seed"] if key is None else child_seed(key, "seed")

        return dict(self.params, seed=seed)


demonstrations = collect_demonstrations(problem, Driver() % dt, 60, dt=dt)

########################################################
### One input at a time: the law and the denoising field
########################################################

one_step = ImitationLearningPlanner(problem, demonstrations, method="diffusion").solve()
x_middle = np.array([0.0])

plot_policy_draws(one_step, demonstrations=demonstrations)
plot_denoising_field(one_step, x_middle)

########################################################
### Sequences: the draws take a side, the mean takes none
########################################################

for method in ("diffusion", "regression"):
    policy = ImitationLearningPlanner(
        problem, demonstrations, method=method, n_steps=8, n_applied=4
    ).solve()
    plot_sequence_draws(
        policy, x_middle, demonstrations=demonstrations, title=method.capitalize()
    )
    if method == "diffusion":
        animate_denoising(policy, x_middle, demonstrations=demonstrations)
    print(problem.evaluate(policy, n_trials=100, key=1))
