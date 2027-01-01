"""Demonstrations of a planning problem: one collector, for a control block or a person at the keyboard."""

import warnings
from pathlib import Path

import numpy as np

from minilink.core.backends import require_jax
from minilink.core.discrete.sampled_diagram import base_period_of
from minilink.core.distributions import child_seed
from minilink.core.system import automatic_step_of
from minilink.core.trajectory import Trajectory
from minilink.planning.evaluation import evaluate_trajectory
from minilink.planning.evaluator import closed_loop_of, controller_of, is_sampled
from minilink.simulation import RealtimeSimulator
from minilink.simulation.realtime import PygameInput, RealtimeInput

###############################################################################
# Public API
###############################################################################


def collect_demonstrations(
    problem, expert, n_episodes, *, dt, key=0, folder=None, renderer="pygame"
):
    """
    Run ``expert`` on ``n_episodes`` starts of ``problem``; return the successful trajectories, a list of ``Trajectory``.

    The starts are drawn from ``problem.x0`` and an episode lasts
    ``problem.horizon``. A trajectory is kept when it stays in the constraints and
    ends in ``problem.Xf``; a warning counts the trajectories dropped. The trajectories are
    sampled at ``dt``: ``u[:, k]`` is the mean of the input applied from
    ``x[:, k]`` to ``x[:, k + 1]``.

    Parameters
    ----------
    expert : System, PlanningSolution or RealtimeInput
        A controller that ``problem.evaluate`` accepts, run in closed loop, or
        an input device, run in game mode by a person.
    folder : path, optional
        Where the trajectories are saved. The trajectories already there count: only the
        missing episodes are played, on new starts.
    renderer : str or None
        The view of the game mode.
    """
    # A policy fitted to the trajectories ticks at dt: a period no clock holds is refused here
    base_period_of([dt])

    demonstrations = [] if folder is None else load_demonstrations(folder)
    require_period(demonstrations, dt)
    n_missing = n_episodes - len(demonstrations)
    if n_missing <= 0:
        return demonstrations[:n_episodes]

    # A stream of starts of its own, a new one for each session of a folder
    n_played = 0 if folder is None else played_episodes(folder)
    seed = child_seed(key, f"demonstrations {n_played}")

    # The same (trajectory, success) pairs from either kind of expert
    if isinstance(expert, RealtimeInput):
        episodes = game_episodes(problem, expert, n_missing, dt, seed, renderer)
    else:
        episodes = closed_loop_episodes(problem, expert, n_missing, dt, seed)

    n_played = 0
    n_dropped = 0
    for i, (traj, success) in enumerate(episodes, start=n_played):
        n_played += 1
        if success:
            demonstrations.append(traj)
        else:
            n_dropped += 1
        if folder is not None:
            save_episode(folder, i, traj if success else None)

    if n_dropped > 0:
        warnings.warn(
            f"{n_dropped} of the {n_played} trajectories played were dropped: they left the "
            "constraints or did not end in problem.Xf. "
            f"{len(demonstrations)} demonstrations are returned",
            stacklevel=2,
        )

    return demonstrations


def load_demonstrations(folder):
    """The trajectories saved in ``folder``, in order."""
    return [Trajectory.load(path) for path in sorted(Path(folder).glob("*.npz"))]


class EpisodeKeyboard(PygameInput):
    """Arrow keys or a joystick; an episode waits for a first key, escape ends the session."""

    def __init__(self, **options):
        super().__init__(**options)
        self.stopped = False

    def open(self, sys):
        super().open(sys)
        pygame = self.pygame
        self.stopped = False

        while True:
            event = pygame.event.wait()
            escape = event.type == pygame.KEYDOWN and event.key == pygame.K_ESCAPE
            if event.type == pygame.QUIT or escape:
                self.stopped = True
                return
            if event.type in (pygame.KEYDOWN, pygame.JOYBUTTONDOWN):
                return

    def poll(self, t, x):
        u, should_stop = super().poll(t, x)
        self.stopped = self.stopped or should_stop

        return u, self.stopped


###############################################################################
# Internal machinery
###############################################################################


def closed_loop_episodes(problem, controller, n_episodes, dt, seed):
    """The evaluator's trajectories of ``controller``, each with its success."""
    # A sampled controller keeps its own clock; a continuous one is recorded between the samples
    loop = closed_loop_of(problem, controller_of(controller))
    sampled = is_sampled(loop)
    if sampled:
        clock = {}
    else:
        clock = {"dt": dt / int(np.ceil(dt / automatic_step_of(loop.solver_info)))}

    evaluation = problem.evaluate(
        controller, n_trials=n_episodes, key=seed, trajectories=True, **clock
    )
    success = np.asarray(evaluation.reached) & ~np.asarray(evaluation.failed)

    for i, traj in enumerate(evaluation.trajectories):
        plant = traj.of("plant")
        if not sampled:
            plant = held_input_of(plant)

        yield sampled_at(plant, dt), success[i]


def game_episodes(problem, device, n_episodes, dt, seed, renderer):
    """One live simulation per start, each with its success; a trajectory stopped early ends the session."""
    jax = require_jax()
    require_playable(problem)

    # About 30 frames per second, a whole number of them per dt
    frame_dt = dt / max(round(30 * dt), 1)
    sim = RealtimeSimulator(
        problem.sys,
        frame_dt=frame_dt,
        tf=problem.t0 + problem.horizon,
        input=device,
        renderer=renderer,
    )

    for x0 in np.asarray(problem.sample_x0(jax.random.PRNGKey(seed), n_episodes)):
        traj = sim.run(x0=x0, t0=problem.t0)
        if traj.t[-1] < problem.t0 + problem.horizon - 0.5 * frame_dt:
            return

        evaluation = evaluate_trajectory(problem, traj)
        success = np.all(evaluation.reached) and not np.any(evaluation.failed)

        yield sampled_at(traj, dt), success

        # An escape on the last frame
        if getattr(device, "stopped", False):
            return


def held_input_of(traj):
    """The trajectory with its continuous input replaced by its mean over each step, the input held there."""
    u = np.asarray(traj.u)

    # ū_j = ½ (u_j + u_{j+1}), the trapezoidal rule; the end sample keeps its own
    u_held = np.concatenate([0.5 * (u[:, :-1] + u[:, 1:]), u[:, -1:]], axis=1)

    return Trajectory(t=traj.t, x=traj.x, u=u_held)


def sampled_at(traj, dt):
    """The trajectory at ``0, dt, 2 dt, …``, the input averaged over each period; refuses a ``dt`` its step does not divide."""
    t = np.asarray(traj.t)
    x = np.asarray(traj.x)
    u = np.asarray(traj.u)

    step = t[1] - t[0]
    stride = round(dt / step)
    if stride < 1 or abs(stride * step - dt) > 1e-6 * dt:
        raise ValueError(
            f"the trajectory's step {step:.4g} s does not divide dt={dt} s"
        )

    # ū_k = (1 / s) Σ_j u_{ks + j}, j = 0 … s − 1: the held input of the same displacement
    k = np.arange(0, len(t), stride)
    j = np.arange(stride)
    u_mean = u[:, np.minimum(k[:, None] + j, len(t) - 1)].mean(axis=-1)

    return Trajectory(t=t[k], x=x[:, k], u=u_mean)


def save_episode(folder, i, traj):
    """Count episode ``i`` as played, and save its trajectory under its number when there is one."""
    folder = Path(folder)
    folder.mkdir(parents=True, exist_ok=True)
    (folder / "n_runs.txt").write_text(str(i + 1))
    if traj is not None:
        traj.save(folder / f"{i:04d}.npz")


def played_episodes(folder) -> int:
    """The number of episodes played into ``folder``, the trajectories dropped included."""
    folder = Path(folder)
    counter = folder / "n_runs.txt"
    n_saved = max((int(path.stem) + 1 for path in folder.glob("*.npz")), default=0)
    n_counted = int(counter.read_text()) if counter.exists() else 0

    return max(n_saved, n_counted)


def require_period(demonstrations, dt):
    """Refuse saved trajectories sampled at another period than ``dt``."""
    for traj in demonstrations:
        if not np.isclose(traj.t[1] - traj.t[0], dt):
            raise ValueError(
                f"the folder holds trajectories sampled at {traj.t[1] - traj.t[0]:.4g} s, "
                f"not at dt={dt} s: use another folder"
            )


def require_playable(problem):
    """Refuse a problem the live loop does not run: no finite horizon, random parameters or disturbances."""
    if problem.horizon is None:
        raise ValueError("a game episode needs a finite problem horizon")
    if problem.distributions or problem.disturbances:
        raise ValueError(
            "the game mode draws the start only: it runs neither random "
            "parameters nor disturbances"
        )
