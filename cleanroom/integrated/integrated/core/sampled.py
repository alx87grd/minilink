"""The clock: a block on a period ``h``, its input held over each period.

``block % h`` is the computer's law (one Euler step a period for a continuous law);
``discretize(sys, h, solver=, substeps=)`` a discrete-time model integrated by its own
solver; ``exact_hold(A, B, h)`` the zero-order-hold pair ``(A_d, B_d)``. A loop's continuous
plant is never wrapped: the compile integrates it inside each tick (round 2, core 3).
"""

import math

import numpy as np

from integrated.core.system import StepSystem, automatic_step_of

SOLVERS = ("euler", "rk4")

###############################################################################
# Public API
###############################################################################


class SampledSystem(StepSystem):
    """``x(t + h) = F(x(t), u(t), t)`` at the sampling instants: a view of ``source`` on a clock.

    Its ports, ``params``, state and ``x0`` are the source's own. A continuous source is
    stepped by ``solver`` in ``substeps`` steps a period; a static source is read at the
    instants; a tick law keeps its own count ``k``.
    """

    def __init__(self, source, sample_period, *, solver="euler", substeps=1):
        if solver not in SOLVERS:
            raise ValueError(f"solver={solver!r}: pass one of {SOLVERS}")
        if not float(sample_period) > 0.0:
            raise ValueError(f"sample_period must be positive, got {sample_period}")
        StepSystem.__init__(self, source.n)
        self.source = source
        self.sample_period = float(sample_period)
        self.solver = solver
        self.substeps = int(substeps)
        self.name = source.name
        self.state = source.state
        self.inputs = source.inputs
        self.outputs = source.outputs
        self.solver_info = {"sample_period": self.sample_period}
        # The camera hints are the source's (read through __getattr__) unless set on the view
        for name in [key for key in vars(self) if key.startswith("camera_")]:
            del self.__dict__[name]

    @property
    def params(self):
        return self.source.params

    @params.setter
    def params(self, value):
        if "source" in vars(self) and value is not self.source.params:
            self.source.params = value

    @property
    def x0(self):
        return self.source.x0

    @x0.setter
    def x0(self, value):
        if "source" in vars(self):
            self.source.x0 = value

    @property
    def sys(self):
        return self.source

    def step(self, x, u, k=0, params=None):
        """``x_{k+1} = F(x_k, u_k, k h)``: the source's step, or its flow over one period."""
        return update(self.source, x, u, k, self.sample_period, params, self.solver, self.substeps)

    def h(self, x, u, k=0, params=None):
        port = next(iter(self.outputs.values()), None)
        if port is None:
            return np.zeros(0)
        return port.compute(x, u, self.time_of(k), params)

    def time_of(self, k):
        return k if isinstance(self.source, StepSystem) else k * self.sample_period

    # Display: the source's drawing and its camera hints

    def get_kinematic_geometry(self):
        return self.source.get_kinematic_geometry()

    def tf(self, x, u, t=0, params=None):
        return self.source.tf(x, u, t, self.params if params is None else params)

    def get_dynamic_geometry(self, x, u, t=0, params=None):
        return self.source.get_dynamic_geometry(x, u, t, self.params if params is None else params)

    def __getattr__(self, name):
        # A view: what it does not define is read from its source, a block's own attributes (an
        # MPC block's compiled face ``pv``) and any source's camera hints and look; a diagram's
        # structure stays its own
        source = vars(self).get("source")
        if source is not None and not name.startswith("_"):
            if name.startswith(("camera_", "scene_")) or not hasattr(source, "subsystems"):
                return getattr(source, name)
        return StepSystem.__getattr__(self, name)


def discretize(sys, dt, *, solver="rk4", substeps=1):
    """The discrete-time model of ``sys`` at period ``dt``: ``x_{k+1} = Φ(x_k, u_k, t_k)``, ``substeps`` steps of ``solver``."""
    return SampledSystem(sys, dt, solver=solver, substeps=substeps)


def exact_hold(A, B, dt):
    """The zero-order hold: ``A_d = e^{A Δ}``, ``B_d = ∫₀^Δ e^{A s} ds B``, from the block exponential."""
    # Lazy import: SciPy's matrix exponential, only when an exact hold is asked
    from scipy.linalg import expm

    A = np.atleast_2d(np.asarray(A, dtype=float))
    B = np.atleast_2d(np.asarray(B, dtype=float))
    n, m = B.shape

    # exp([[A, B], [0, 0]] Δ) = [[A_d, B_d], [0, I]]
    M = np.zeros((n + m, n + m))
    M[:n, :n] = A
    M[:n, n:] = B
    E = expm(M * dt)
    A_d = E[:n, :n]
    B_d = E[:n, n:]

    return A_d, B_d


def base_period_of(periods):
    """``Δ``, the greatest common divisor of the periods: every period a whole number of it."""
    periods = [float(p) for p in periods]
    scale = 1e9
    g = 0
    for p in periods:
        g = math.gcd(g, int(round(p * scale)))
    return g / scale


def sampled_substeps(plant, sample_period):
    """``⌈Δ / Δt⌉``: the plant's automatic step fitted into one period."""
    dt = automatic_step_of({**plant.solver_info, "sample_period": None})
    return max(1, int(math.ceil(sample_period / dt - 1e-9)))


###############################################################################
# Internal machinery
###############################################################################


def update(source, x, u, k, h, params, solver, substeps):
    """One period of ``source``: ``step(x, u, k)`` for a tick law, else the flow under the held ``u``."""
    if isinstance(source, StepSystem):
        return source.step(x, u, k, params)
    if source.n == 0:
        return x
    t_k = k * h
    return flow_step(source.f, x, u, t_k, h, params, solver, substeps)


def flow_step(f, x, u, t, h, params, solver, substeps):
    """``x(t + h)``: ``substeps`` steps of Euler or RK4 on ``ẋ = f(x, u, t)`` with ``u`` held.

    Under JAX the steps are one traced step looped (``fori_loop``), not ``substeps`` copies of it.
    """
    dt = h / substeps

    def step(j, x):
        tj = t + j * dt
        if solver == "euler":
            # x_{j+1} = x_j + Δt f(x_j, u, t_j)
            return x + dt * f(x, u, tj, params)
        # x_{j+1} = x_j + Δt/6 (k₁ + 2k₂ + 2k₃ + k₄)
        k1 = f(x, u, tj, params)
        k2 = f(x + 0.5 * dt * k1, u, tj + 0.5 * dt, params)
        k3 = f(x + 0.5 * dt * k2, u, tj + 0.5 * dt, params)
        k4 = f(x + dt * k3, u, tj + dt, params)
        return x + dt / 6.0 * (k1 + 2.0 * k2 + 2.0 * k3 + k4)

    if substeps > 1 and type(x).__module__.startswith("jax"):
        import jax

        return jax.lax.fori_loop(0, substeps, step, x)
    for j in range(substeps):
        x = step(j, x)
    return x
