"""Push-T: a diffusion policy learns to push a T-shaped block to a goal pose, from demonstrations by hand or by a script."""

import jax
import jax.numpy as jnp
import numpy as np

from minilink import PlanningProblem, QuadraticCost, StepSystem, Uniform
from minilink.catalog import PushT
from minilink.core import CallableSet, array_module
from minilink.core.distributions import child_seed, standard_normal, standard_uniform
from minilink.core.kinematics import Rz
from minilink.learning import (
    EpisodeKeyboard,
    ImitationLearningPlanner,
    animate_denoising,
    collect_demonstrations,
    plot_sequence_draws,
)

########################################################
### Tunables
########################################################

EXPERT = "script"  # or "keyboard": push the T yourself with the arrow keys
N_DEMOS = 200
N_TRIALS = 100

########################################################
### The task: the block within a tolerance of the goal pose at the end
########################################################

dt = 0.1  # [s]
lever = 0.06  # [m], weighs the angle error against the position error
tolerance = 0.015  # [m]

plant = PushT()
goal = plant.goal


def pose_error(q):
    """The distance [m] of the block's pose ``q = [x, y, θ]`` to the goal."""
    xp = array_module(q)

    e = q[:2] - goal[:2]
    chord = 2.0 * xp.sin(0.5 * (q[2] - goal[2]))

    # √(|e|² + (l · 2 sin(Δθ / 2))²), the small number keeps its gradient finite
    error = xp.sqrt(e @ e + (lever * chord) ** 2 + 1e-12)

    return error


def at_goal(x, t=0.0, params=None):
    """Within the tolerance of the goal pose."""
    margin = tolerance - pose_error(x[2:])

    return margin[None]


problem = PlanningProblem(
    plant,
    x0=Uniform([-0.2, -0.2, -0.08, -0.08, -np.pi], [-0.14, 0.2, 0.08, 0.08, np.pi]),
    cost=QuadraticCost.from_system(
        plant,
        x_bar=np.array([0.0, 0.0, *goal]),
        Q=np.diag([0.0, 0.0, 100.0, 100.0, 0.0]),
        R=np.eye(2),
    ),
    U=plant.input_box,
    Xf=CallableSet(at_goal),
    horizon=20.0,
)

########################################################
### The scripted expert
########################################################


def candidate_pushes(gap):
    """The pushes on the faces of the T, in its frame: the disc's centres at contact and the normals, ``(P, 2)`` each."""
    radius = plant.params["radius"]

    centres = []
    normals = []
    for lower, upper in plant.boxes(plant.params):
        for axis in (0, 1):
            for side, sign in ((lower, 1.0), (upper, -1.0)):
                n = sign * np.eye(2)[axis]
                for s in np.linspace(lower[1 - axis], upper[1 - axis], 9)[1:-1]:
                    r = np.zeros(2)
                    r[axis] = side[axis]
                    r[1 - axis] = s
                    c = r - radius * n

                    # The disc fits at the contact and at the start of the push
                    at_contact = plant.nearest_point(c, plant.params)[2]
                    at_start = plant.nearest_point(c - gap * n, plant.params)[2]
                    if at_contact > radius - 1e-9 and at_start > radius + 0.003:
                        centres.append(c)
                        normals.append(n)

    return np.array(centres), np.array(normals)


class Pilot(StepSystem):
    """
    Choose the push that reduces the pose error fastest, walk around the block to it, push, repeat.

    The state is the push under way, its index (−1: none) and whether the disc
    is on it. Equally good pushes are drawn at random, and the hand is noisy.
    """

    is_random = True

    def __init__(self):
        super().__init__(state_dim=2)
        self.x0 = np.array([-1.0, 0.0])

        # Speed [m/s], radius of the walk [m], gap from its end to the contact [m],
        # pose error at which the pilot stops [m], relative noise of the hand
        self.params = {
            "seed": 0,
            "speed": 0.15,
            "ring": 0.13,
            "gap": 0.012,
            "done": 0.004,
            "noise": 0.1,
        }
        self.centres, self.normals = candidate_pushes(self.params["gap"])

        self.add_input_port("y", dim=5)
        self.add_output_port("u", dim=2, function=self.ctl, dependencies="all")

    def step(self, x, u, k=0, params=None):
        x_next, _ = self.decide(x, u, k, params)

        return x_next

    def ctl(self, x, u, k=0, params=None):
        _, command = self.decide(x, u, k, params)

        return command

    def decide(self, x, y, k, params=None):
        """The push under way after tick ``k``, and the velocity of the disc."""
        params = self.params if params is None else params

        seed = params["seed"]
        speed = params["speed"]
        ring = params["ring"]
        gap = params["gap"]
        done = params["done"]
        noise = params["noise"]
        radius = plant.params["radius"]
        C = jnp.asarray(self.centres)
        N = jnp.asarray(self.normals)

        # The disc seen from the block, and the pose error
        q = y[2:]
        R = Rz(y[4])[:2, :2]
        p = R.T @ (y[:2] - y[2:4])
        error = pose_error(q)
        arrived = error < done

        # How fast each push reduces the error: −de/dt, by a finite step
        def rate(c, n):
            contact = jnp.concatenate([y[2:4] + R @ (c + 1e-4 * n), q])
            dq = plant.f(contact, speed * R @ n)[2:]
            return (error - pose_error(q + 0.05 * dq)) / 0.05

        rates = jax.vmap(rate)(C, N)

        # Keep the push while it pays, else draw one among the fastest
        i = x[0].astype(int)
        pays = (i >= 0) & ((x[1] < 0.5) | (rates[i] > 0.1 * speed))
        fastest = rates >= rates.max() - 0.1 * jnp.abs(rates.max())
        draws = standard_uniform(seed, 2 * k, len(C))
        i = jnp.where(pays, i, jnp.argmax(jnp.where(fastest, draws, -1.0)))
        c = C[i]
        n = N[i]
        start = c - gap * n
        pushing = (pays & (x[1] > 0.5)) | (jnp.linalg.norm(p - start) < 0.006)

        # Push: along the normal, corrected towards the line of the push
        tangent = jnp.stack([-n[1], n[0]])
        u_push = jnp.minimum(speed, 0.02 + 2.0 * error) * n
        u_push = u_push + 3.0 * (tangent @ (c - p)) * tangent

        # Walk: straight to the start when the way is clear, else out to the ring and along it
        def towards(target):
            e = target - p
            return e * jnp.minimum(speed / (jnp.linalg.norm(e) + 1e-9), 8.0)

        way = p + jnp.linspace(0.0, 1.0, 30)[:, None] * (start - p)
        distances = jax.vmap(lambda z: plant.nearest_point(z, plant.params)[2])(way)
        clear = distances.min() > radius + 0.003
        r = jnp.linalg.norm(p)
        a = jnp.arctan2(p[1], p[0])
        turn = jnp.arctan2(start[1], start[0]) - a
        a = a + 0.25 * jnp.sign(jnp.sin(turn))
        u_ring = towards(ring * jnp.stack([jnp.cos(a), jnp.sin(a)]))
        u_walk = jnp.where(r < ring - 0.01, speed * p / (r + 1e-9), u_ring)
        u_walk = jnp.where(clear, towards(start), u_walk)

        # At rest at the goal; the noise grows with the speed
        u = jnp.where(arrived, 0.0, R @ jnp.where(pushing, u_push, u_walk))
        w = noise * standard_normal(seed, 2 * k + 1, 3)
        u = (1.0 + w[0]) * u + jnp.linalg.norm(u) * w[1:]
        u = jnp.clip(u, plant.inputs["u"].lower, plant.inputs["u"].upper)

        x_next = jnp.stack([jnp.where(arrived, -1, i), pushing & ~arrived])

        return x_next.astype(float), u

    def realize(self, key):
        seed = self.params["seed"] if key is None else child_seed(key, "seed")

        return dict(self.params, seed=seed)


########################################################
### Demonstrations
########################################################

if EXPERT == "keyboard":
    # An episode waits for a first key; push the T onto the green outline, then
    # wait for the end. Escape stops the session: the trajectories kept are saved, the
    # next session adds to them
    demonstrations = collect_demonstrations(
        problem,
        EpisodeKeyboard(key_axes=[("right", "left"), ("up", "down")]),
        N_DEMOS,
        dt=dt,
        folder="output/push_t_demonstrations",
    )
else:
    demonstrations = collect_demonstrations(problem, Pilot() % dt, N_DEMOS, dt=dt)

print(f"{len(demonstrations)} demonstrations")

########################################################
### The diffusion policy
########################################################


def features(x):
    """The disc seen from the block, the block and the disc seen from the goal, and the block's error on a finer scale."""
    xp = array_module(x)

    e = x[2:4] - goal[:2]
    a = x[4] - goal[2]
    p_block = Rz(x[4])[:2, :2].T @ (x[:2] - x[2:4])
    angle = xp.stack([xp.cos(a), xp.sin(a)])
    fine = xp.tanh(xp.stack([e[0] / 0.02, e[1] / 0.02, xp.sin(a) / 0.3]))

    z = xp.concatenate([p_block / 0.1, e / 0.1, x[:2] / 0.1, angle, fine])

    return z


# Sequences of 1.6 s, drawn again after 0.4 s
diffusion = ImitationLearningPlanner(
    problem,
    demonstrations,
    method="diffusion",
    features=features,
    hidden=(256, 256, 256),
    n_steps=16,
    n_applied=4,
    n_iterations=20_000,
).solve()
print(diffusion)

########################################################
### Its score on new starts
########################################################

evaluation = problem.evaluate(diffusion, n_trials=N_TRIALS, key=1, substeps=10)
print(evaluation)

########################################################
### The policy at work
########################################################

plant.x0 = np.array([-0.17, 0.1, -0.05, 0.05, -2.0])

# The disc's paths under sequences drawn from the start, and the noise that becomes them
views = dict(x_axis=0, y_axis=1, demonstrations=demonstrations)
plot_sequence_draws(diffusion, plant.x0, **views)
animate_denoising(diffusion, plant.x0, **views)

closed_loop = diffusion.controller @ plant
closed_loop.plot_diagram()
traj = closed_loop.compute_trajectory(tf=20.0)
plant.plot_trajectory(traj.of("plant"))
closed_loop.animate()
