"""The sibling step algebra: the one-step map, a block on a clock, and a clocked block closed on a plant."""

import math

import numpy as np

from .diagram import DiagramSystem
from .system import StepSystem

###############################################################################
# Public API
###############################################################################


def step_map(f, x, u, t, dt, params, solver="rk4"):
    """One step of ``dx/dt = f(x, u, t)`` over ``dt``, the input held: Euler or the classical RK4."""
    if solver == "euler":
        # x⁺ = x + Δt f(x, u, t)
        x_next = x + dt * f(x, u, t, params)
        return x_next

    k1 = f(x, u, t, params)
    k2 = f(x + 0.5 * dt * k1, u, t + 0.5 * dt, params)
    k3 = f(x + 0.5 * dt * k2, u, t + 0.5 * dt, params)
    k4 = f(x + dt * k3, u, t + dt, params)

    # x⁺ = x + Δt/6 (k₁ + 2 k₂ + 2 k₃ + k₄)
    x_next = x + dt / 6.0 * (k1 + 2.0 * k2 + 2.0 * k3 + k4)

    return x_next


def discretize(sys, dt, solver="euler"):
    """``sys`` on a clock of period ``dt``: ``x[k+1] = x[k] + dt f(x[k], u[k], t_k)`` (Euler), ``t_k = k dt``."""
    if is_clocked(sys):
        sys.sample_period = float(dt)
        return sys
    return SampledSystem(sys, dt, solver)


def is_clocked(sys):
    return getattr(sys, "sample_period", None) is not None


class SampledSystem(StepSystem):
    """A continuous or static system on a clock; its time is the clock's, ``t_k = k Δ`` seconds.

    Ports, state and parameters are the system's own objects, so an edit of one
    is an edit of the other.
    """

    def __init__(self, sys, sample_period, solver="euler"):
        self.name = f"{sys.name} % {sample_period:g}"
        self.id = sys.id
        self.traj = None
        self.sys = sys
        self.sample_period = float(sample_period)
        self.solver = solver
        self.inputs = sys.inputs
        self.outputs = sys.outputs

    @property
    def state(self):
        return self.sys.state

    @property
    def x0(self):
        return self.sys.x0

    @property
    def params(self):
        return self.sys.params

    def step(self, x, u, t=0.0, params=None):
        params = self.sys.params if params is None else params
        if self.sys.n == 0:
            return x
        return step_map(self.sys.f, x, u, t, self.sample_period, params, self.solver)


class SampledDiagramSystem(DiagramSystem):
    """A computer closed on a continuous plant: ``(controller % Δ) @ plant``.

    At each tick ``t_k = k Δ`` the controller reads the plant, steps, and its
    output is held; the plant is integrated over the period by ``N`` steps of
    the one-step map. Its state is ``[x_controller, x_plant]``.
    """

    def __init__(self, controller, plant):
        super().__init__()
        self.name = f"{controller.name} @ {plant.name}"
        self.add_subsystem(controller, "controller")
        self.add_subsystem(plant, "plant")
        self.sample_period = controller.sample_period

    @property
    def controller(self):
        return self.subsystems["controller"]

    @property
    def plant(self):
        return self.subsystems["plant"]

    def compute_trajectory(self, tf=10.0, dt=None, backend="numpy", solver="rk4"):
        from .simulate import simulate_sampled

        self.traj = simulate_sampled(self, tf, dt, backend, solver)
        return self.traj


def sampled_rollout(loop, x_controller, x_plant, n_ticks, substeps, params, t0=0.0, solver="rk4", xp=np, inputs=None, cost_rate=None):
    """The loop over ``n_ticks`` periods, ``substeps`` plant steps each: the plant's dense states, the controller's, the held inputs.

    One function for NumPy (loops) and JAX (``lax.scan`` of ``lax.scan``); with
    ``cost_rate(x, u, t)`` the running cost is integrated beside the plant's state.
    """
    from .compile import compile_system

    controller = loop.controller
    plant = compile_system(loop.plant, "numpy")
    T = loop.sample_period
    h = T / substeps
    u_index = plant_input_slice(loop.plant)
    u_plant_nominal = xp.asarray(plant.u_nominal)
    inputs = {} if inputs is None else inputs
    p_controller = params["controller"]
    p_plant = params["plant"]

    def f_plant(z, u, t, p):
        dx = plant.f(z[: plant.n], u, t, p)
        if cost_rate is None:
            return dx
        return xp.concatenate([dx, xp.reshape(cost_rate(z[: plant.n], u[u_index], t), (1,))])

    def tick(carry, k):
        x_c, z = carry
        t_k = t0 + k * T

        # The controller reads the plant at the tick: y, or the state x
        y = plant.output("y", z[: plant.n], u_plant_nominal, t_k, p_plant)
        u_c = controller_input(controller, y, z[: plant.n], inputs, xp)
        u_k = xp.reshape(controller.outputs["u"].function(x_c, u_c, t_k, p_controller), (-1,))
        x_c_next = xp.reshape(xp.asarray(controller.step(x_c, u_c, t_k, p_controller)), (-1,))

        # The plant over the period, the input held: N steps of the one-step map
        u_plant = set_slice(u_plant_nominal, u_index, u_k, xp)
        dense = []
        for j in range(substeps):
            z = step_map(f_plant, z, u_plant, t_k + j * h, h, p_plant, solver)
            dense.append(z)
        return (x_c_next, z), (xp.stack(dense), u_k)

    z0 = x_plant if cost_rate is None else xp.concatenate([x_plant, xp.zeros(1)])
    carry = (x_controller, z0)
    if xp is np:
        dense, held = [], []
        for k in range(n_ticks):
            carry, (zs, u_k) = tick(carry, k)
            dense.append(zs)
            held.append(u_k)
        return np.concatenate(dense), np.stack(held), carry
    import jax

    carry, (dense, held) = jax.lax.scan(tick, carry, xp.arange(n_ticks))
    return dense.reshape(-1, z0.size), held, carry


###############################################################################
# Internal machinery
###############################################################################


def controller_input(controller, y, x, inputs, xp):
    pieces = []
    for name, port in controller.inputs.items():
        if name == "y":
            pieces.append(y)
        elif name == "e":
            # An error-driven law reads e = r − y, the comparison made at the tick
            r = xp.asarray(inputs.get("r", xp.zeros(port.dim)), dtype=float)
            pieces.append(r - y[: port.dim])
        elif name == "x":
            pieces.append(x)
        else:
            pieces.append(xp.asarray(inputs.get(name, port.nominal_value), dtype=float))
    return xp.concatenate(pieces)


def plant_input_slice(plant):
    i = 0
    for name, port in plant.inputs.items():
        if name == "u":
            return slice(i, i + port.dim)
        i += port.dim
    raise KeyError("the plant has no input u")


def set_slice(vector, sl, value, xp):
    return xp.concatenate([vector[: sl.start], value, vector[sl.stop :]])


def substeps_of(period, dt):
    return max(1, math.ceil(period / dt - 1e-9))

