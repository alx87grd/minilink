"""Model predictive control: a planner's solve closed on the loop, one solve per tick."""

from __future__ import annotations

import time

import numpy as np

from minilink.blocks import UnitDelay
from minilink.core.discrete.step_diagram import StepDiagramSystem
from minilink.core.system import System
from minilink.core.trajectory import Trajectory

###############################################################################
# Public API
###############################################################################


class ModelPredictiveController(StepDiagramSystem):
    """
    The receding horizon: at tick ``k``, ``z_k = solve(x_k, shift(z_{k−1}))`` and ``u_k = command(z_k, x_k, t_k)``.

    Three blocks of the step algebra: ``solve`` (static), ``memory`` (a
    unit delay holding the last plan, for the warm start) and ``command``
    (static); ``delay=True`` puts a second unit delay between ``solve`` and
    ``command``, the plan of the previous tick applied. ``inputs`` maps a
    leaf of the planner's tree to an input port (``{"x0": "y"}``). Clock it
    and close it: ``(mpc % dt) @ plant``.
    """

    def __init__(
        self, planner, *, inputs=None, delay=False, warm_start=True, verbose=False
    ):
        super().__init__()
        self.name = "MPC"
        self.planner = planner
        self.face = planner.compile()
        inputs = {"x0": "y"} if inputs is None else dict(inputs)
        n_z = self.face.n_z

        # The blocks
        solve = PlanSolver(self.face, inputs, warm_start, verbose)
        memory = UnitDelay(n_z)
        memory.x0 = np.full(n_z, np.nan)
        command = PlanCommand(self.face, solve.port_dims["y"], planner.problem.sys.m)
        self.add_subsystem(solve, "solve")
        self.add_subsystem(memory, "memory")
        self.add_subsystem(command, "command")
        if delay:
            late = UnitDelay(n_z)
            late.x0 = np.full(n_z, np.nan)
            self.add_subsystem(late, "delay")

        # The ports: the measurement (and any mapped leaf) in, the command and the plan out
        for port, dim in solve.port_dims.items():
            self.add_input_port(port, dim=dim)
            self.connect("input", port, "solve", port)
        self.connect("input", "y", "command", "y")
        self.connect("solve", "z", "memory", "u")
        self.connect("memory", "y", "solve", "z_prev")
        if delay:
            self.connect("solve", "z", "delay", "u")
            self.connect("delay", "y", "command", "z")
        else:
            self.connect("solve", "z", "command", "z")
        self.connect_new_output_port("command", "u", "u")
        self.connect_new_output_port("solve", "z", "z")


class PlanSolver(System):
    """``z = pv.solve(P, z0)``: the tree with its mapped leaves read from the ports, started from the last plan shifted to the tick."""

    def __init__(self, face, inputs, warm_start, verbose):
        super().__init__()
        self.name = "solve"
        self.face = face
        self.inputs_map = inputs
        self.warm_start = warm_start
        self.verbose = verbose
        params = face.params
        self.port_dims = {
            port: int(np.size(leaf_of(params, path))) for path, port in inputs.items()
        }
        for port, dim in self.port_dims.items():
            self.add_input_port(port, dim=dim)
        self.add_input_port("z_prev", dim=face.n_z)
        self.add_output_port("z", dim=face.n_z, function=self.solve, dependencies="all")

    def solve(self, x, u, t=0.0, params=None):
        face = self.face
        signals = self.ports(u)
        z_prev = signals["z_prev"]

        # The tree at this tick: its mapped leaves from the ports, t0 the tick's time
        P = face.params
        for path, port in self.inputs_map.items():
            set_leaf(P, path, signals[port])
        P["t0"] = float(t)

        # The start: the last plan shifted to the tick, else the default guess
        if self.warm_start and np.all(np.isfinite(z_prev)):
            z0 = face.shift(z_prev, t, x0=P["x0"])
        else:
            z0 = face.initial(P)

        start = time.perf_counter()
        z, status = face.solve(P, z0)
        if self.verbose:
            print(
                f"t = {t:6.2f}  success = {status['success']}  J = {status['J']:.4g}  {time.perf_counter() - start:.3f} s"
            )

        # A failed solve keeps the last plan
        if not (status["success"] and np.all(np.isfinite(z))) and np.all(
            np.isfinite(z_prev)
        ):
            z = face.shift(z_prev, t)

        return z


class PlanCommand(System):
    """``u = pv.command(z, x, t)``: the plan's input at the tick."""

    def __init__(self, face, y_dim, m):
        super().__init__()
        self.name = "command"
        self.face = face
        self.add_input_port("z", dim=face.n_z)
        self.add_input_port("y", dim=y_dim)
        self.add_output_port("u", dim=m, function=self.command, dependencies="all")

    def command(self, x, u, t=0.0, params=None):
        z, y = self.ports(u, "z", "y")
        return self.face.command(z, y, t)


###############################################################################
# Internal machinery
###############################################################################


def leaf_of(tree, path):
    for key in path.split("."):
        tree = tree[key]
    return tree


def set_leaf(tree, path, value):
    keys = path.split(".")
    for key in keys[:-1]:
        tree = tree[key]
    tree[keys[-1]] = np.asarray(value, dtype=float)


def mpc_animation_overlays(
    traj, mpc, loop, *, scene=None, track=None, samples=0, trail=True, traj_plant=None
):
    """The overlays of an MPC run: the corridor, the obstacles, the plan of each tick, the executed trail, the sampled futures."""
    # Lazy import: the graphics load on first use, not with the controller
    from minilink.graphical.animation.drawables import SceneHistory, SceneVisualizer
    from minilink.graphical.animation.primitives import (
        HorizonPolyline,
        TrajectoryPolyline,
    )
    from minilink.planning.spatial.overlays import TrackCorridorOverlay

    face = mpc.face
    run = traj.of("plant")
    ticks = plan_ticks(traj, face.n_z)

    # Each tick's plan, rolled out from the measurement it was solved at
    plans = []
    fans = [[] for _ in range(samples)]
    for k, z in ticks:
        P = face.params
        P["x0"] = measurement_of(loop, run, k)
        P["t0"] = float(traj.t[k])
        plans.append((float(traj.t[k]), plan_of(face, z, P)))
        if samples:
            X = face.samples(P, z, samples)
            t = traj.t[k] + face.dt * np.arange(X.shape[1])
            for i in range(samples):
                fans[i].append(
                    (
                        float(traj.t[k]),
                        Trajectory(t, X[i].T, np.zeros((face.m, X.shape[1]))),
                    )
                )

    overlays = []
    if track is not None:
        overlays.append(TrackCorridorOverlay(track))
    if scene is not None:
        overlays.append(SceneVisualizer(scene))
    layers = {"plan": HorizonPolyline(plans)}
    for i, fan in enumerate(fans):
        layers[f"sample_{i}"] = HorizonPolyline(
            fan, color="0.6", linewidth=0.5, style="-"
        )
    if trail:
        layers["trail"] = TrajectoryPolyline(run, window="prefix")
    overlays.append(SceneHistory(**layers))

    return overlays


def plan_of(face, z, P):
    """The plan ``z`` as a trajectory: rolled out (a held-input plan) or read from its knots."""
    if hasattr(face, "planned_trajectory"):
        return face.planned_trajectory(z, P)
    return face.solution(z, P).trajectory


def plant_run(traj, loop):
    """The plant's run inside the loop: ``traj.of("plant")``."""
    return traj.of("plant")


def plan_ticks(traj, n_z):
    """The plan solved at each tick: the memory's state one sample later (the memory is the controller's first state), kept where it changes."""
    ticks = []
    for k in range(traj.t.size - 1):
        z = traj.x[:n_z, k + 1]
        if not np.all(np.isfinite(z)):
            continue
        if ticks and np.array_equal(z, ticks[-1][1]):
            continue
        ticks.append((k, z))
    return ticks


def measurement_of(loop, run, k):
    """The controller's input at tick ``k``: the plant's output ``y = h(x, u, t)``."""
    plant = loop.subsystems["plant"]
    return np.asarray(plant.h(run.x[:, k], run.u[:, k], run.t[k]), dtype=float)
