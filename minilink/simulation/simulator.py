"""The continuous-time simulator: integrate ``dx = f(x, u, t)`` of a ``DynamicSystem`` or a diagram on a time grid."""

import time

import numpy as np

from minilink.core.backends import (
    BACKEND_NUMPY,
)
from minilink.core.compile.compiler import build_on_auto
from minilink.core.inspect import body_line, format_inspect, inspect_inline
from minilink.core.params import checked
from minilink.core.system import DynamicSystem, automatic_step_of
from minilink.core.trajectory import Trajectory
from minilink.simulation.input_coercion import coerce_forced_input, require_x0
from minilink.simulation.sim_reporting import (
    print_simulation_preamble,
    print_simulation_report,
)
from minilink.simulation.solver_warnings import emit_discontinuous_solver_warnings
from minilink.simulation.solvers.euler_fixed import integrate_euler
from minilink.simulation.solvers.rk4_fixed import integrate_rk4
from minilink.simulation.solvers.scipy_ivp import integrate_scipy
from minilink.simulation.time_grid import build_time_grid

# User-facing solver labels: (solver backend key, options)
SOLVER_PRESETS: dict[str, tuple[str, dict]] = {
    "scipy": (
        "scipy",
        {
            "method": "RK45",
            "rtol": 1e-4,
            "atol": 1e-7,
            "use_jac": False,
        },
    ),
    "scipy_stiff": (
        "scipy",
        {
            "method": "Radau",
            "rtol": 1e-4,
            "atol": 1e-7,
            "use_jac": True,
        },
    ),
    "scipy_max": (
        "scipy",
        {
            "method": "DOP853",
            "rtol": 1e-6,
            "atol": 1e-8,
            "use_jac": False,
        },
    ),
    "scipy_ultra": (
        "scipy",
        {
            "method": "DOP853",
            "rtol": 1e-8,
            "atol": 1e-10,
            "use_jac": False,
        },
    ),
    "scipy_lsoda": (
        "scipy",
        {
            "method": "LSODA",
            "rtol": 3e-7,
            "atol": 1e-11,
            "use_jac": False,
        },
    ),
    "euler": ("euler", {}),
    "rk4": ("rk4", {}),
}

# Solvers that integrate on the output grid itself (every non-SciPy backend):
# their automatic dt comes from the plant time constant instead of
# DEFAULT_N_SAMPLES.
FIXED_STEP_SOLVERS = tuple(
    label for label, (backend, _) in SOLVER_PRESETS.items() if backend != "scipy"
)

###############################################################################
# Public API
###############################################################################


class Simulator:
    """
    Integrate a compiled system along a discrete time grid.

    The dynamics follow ``dx/dt = f(x, u, t)``. Inputs are nominal for
    :meth:`solve`, whose ``u=`` accepts callables, constants, or sampled
    input trajectories and converts them to the solver's sampled input matrix.
    The system has state dimension ``n`` and input dimension ``m`` (from
    ``sys.n`` and ``sys.m``). ``compute_trajectory`` is the facade; use the class
    directly for repeated simulations with the same solver, grid and backend.

    Parameters
    ----------
    sys : System
        Model to simulate; compiled with ``backend`` as below.
    x0 : array_like, optional
        Initial state in :math:`\\mathbb{R}^n`. If ``None``, uses ``sys.x0``.
    t0, tf : float
        Start and end time.
    n_samples : int, optional
        Number of time samples (including endpoints) when ``dt`` is not set.
    dt : float, optional
        Step size when ``n_samples`` is not set. The grid ends at ``tf``: when
        ``dt`` does not divide ``tf - t0``, its last step is shorter.
    solver : str, optional
        Solver mode; if ``None``, chosen by :meth:`select_solver`. ``"rk4"`` and
        ``"euler"`` step at the grid's fixed ``dt`` (compiled rollouts, a
        uniform grid whose last step may be shorter); ``"scipy"`` and its presets (``"scipy_stiff"``,
        ``"scipy_max"``, ``"scipy_ultra"``, ``"scipy_lsoda"``) are adaptive.
    verbose : bool
        Print setup information (default quiet).
    backend : str
        Name passed as ``backend`` to :meth:`~minilink.core.system.System.compile`.
        Typical values are ``numpy`` (default) or ``jax``. Use ``"auto"``
        (:data:`~minilink.core.backends.BACKEND_AUTO`) to try JAX if importable, then fall back to NumPy.

    Attributes
    ----------
    last_stats : dict or None
        The solver's statistics of the latest :meth:`solve`, overwritten by
        the next one: ``solver``, ``mode``, ``nfev`` (evaluations of ``f``),
        ``njev`` (of ``∂f/∂x``), ``nlu`` (LU decompositions), and an adaptive
        solver's ``success`` and ``status``; ``None`` before the first solve.

    Notes
    -----
    A discontinuous loop, or a signal held over a sample period with a solver
    or a step that does not suit it, is announced by a :class:`UserWarning`
    (:mod:`minilink.simulation.solver_warnings`); Python's warning filters
    silence it or turn it into an error. With ``verbose`` the notes go to
    the setup panel instead.
    """

    def __init__(
        self,
        sys,
        tf=10,
        *,
        x0=None,  # Initial state; sys.x0 when None
        t0=0,
        n_samples=None,
        dt=None,
        solver=None,
        verbose=False,
        backend=BACKEND_NUMPY,
    ):
        require_dynamic_system(sys)

        # The model and the options as given
        self.verbose = verbose
        self.sys = sys
        self.user_solver = solver
        self.user_specified_dt = dt is not None
        self.auto_time_grid = n_samples is None and dt is None
        self.t0 = float(t0)
        self.tf = float(tf)

        # The initial state, checked
        self.x0 = require_x0(sys.x0 if x0 is None else x0, sys.n)

        # Compile the system: its numbers, taken now, are what a solve runs on unless
        # it is given a tree (solve(params=...))
        self.backend, self.evaluator = self.resolve_and_build_evaluator(sys, backend)

        # Solver and time grid. With an automatic grid the solver is chosen
        # first and the grid is sized to it; an explicit grid is built as given.
        self.t = None
        self.n_samples = None
        self.solver_mode = None
        if self.auto_time_grid:
            self.solver_mode = self.select_solver(sys, solver)
            self.t, dt, n_samples = self.select_time_vector(
                t0, tf, None, None, sys, solver_mode=self.solver_mode
            )
            self.n_samples = len(self.t)
        else:
            self.t, dt, n_samples = self.select_time_vector(t0, tf, n_samples, dt, sys)
            self.n_samples = len(self.t)
            self.solver_mode = self.select_solver(sys, solver)

        # The solver's integrating function and its options
        solver_backend_key, self.solver_backend_options = self.parse_solver(
            self.solver_mode
        )
        self.solver_backend = self.select_backend(solver_backend_key)
        self.dt = dt

        # Advisories for discontinuous loops and held signals: warned, or listed
        # in the setup panel when verbose
        setup_notes = emit_discontinuous_solver_warnings(
            solver_mode=self.solver_mode,
            solver_info=sys.solver_info,
            dt=dt,
            user_solver=self.user_solver,
            user_specified_dt=self.user_specified_dt,
            verbose=self.verbose,
        )

        # The solver's statistics of the latest solve
        self.last_stats: dict | None = None

        if self.verbose:
            print_setup_panel(self, setup_notes)

    def __str__(self):
        return simulator_text(self)

    def solve(self, *, u=None, port=None, params=None, record=()):
        """
        Run the simulation over ``self.t``: the nominal input, or ``u`` prescribed.

        ``u`` is ``None`` for the constant :math:`\\bar{u}` of the compiled
        evaluator; else a sampled matrix ``(m, n_samples)``, a function ``u(t)``, a
        constant vector, or a scalar for a one-input system. A sampled input is
        held over each sample period and a function of time is read where the
        solver evaluates ``f``, on every solver; ``port`` prescribes one
        port and keeps the others at their nominal values. ``params=None`` runs
        on the numbers taken when the simulator was built (the compiled form); a
        tree, the system's complete tree at other numbers (``p = sim.params``, a
        copy, edited), runs on those without a recompile: a sweep on one
        simulator compiles once.

        ``record`` names a diagram's signals to keep in the trajectory's
        ``signals`` (``"block:port"``, a block's whole input ``"block:u"``, a
        nested block by its path): a fixed-step simulation reads them off each step's
        own first stage, any other simulation computes them at the saved samples after
        the simulation, both on the numbers the trajectory was made with.

        The solver's statistics (evaluations of ``f``, of ``∂f/∂x``, LU
        decompositions) are kept in :attr:`last_stats`.

        Returns
        -------
        Trajectory
            State and input time series, ``(n, n_samples)`` and ``(m, n_samples)``.
        """
        params = self.tree_of(params)
        local, nested = split_record(record)
        from_pass = bool(local) and self.solver_mode in FIXED_STEP_SOLVERS

        # The input as the trajectory keeps it, and as the solver reads it: ū,
        # the samples held, or u(t) read where the solver evaluates f
        u_traj, u_solver = input_of(self.sys, self.evaluator, self.t, u, port)
        from_pass = from_pass and not callable(u_solver)

        # Integrate with the selected solver, timed when verbose
        time_solve = self.verbose
        if time_solve:
            t0 = time.perf_counter()
        x_traj, records, counters = self.solver_backend(
            self.evaluator,
            self.t,
            self.x0,
            u_solver,
            params,
            **({"record": local} if from_pass else {}),
            **self.solver_backend_options,
        )
        self.last_stats = dict(counters or {})

        # The named signals: off the steps' own pass, or at the saved samples
        signals = self.recorded_signals(x_traj, u_traj, params, local, nested, records)
        traj = Trajectory(t=self.t, x=x_traj, u=u_traj, signals=signals)

        if time_solve:
            print_simulation_report(
                elapsed_s=time.perf_counter() - t0,
                n_samples=traj.n_samples,
                x_final=traj.x[:, -1] if traj.n > 0 else None,
                counters=counters,
            )

        return traj

    @property
    def params(self) -> dict:
        """The numbers the simulator runs on, taken at its build: a copy, the tree ``solve(params=)`` takes edited."""
        return self.evaluator.params

    def tree_of(self, params):
        """The tree a solve takes: ``None`` (the compiled numbers), or ``params`` checked complete against them."""
        return None if params is None else checked(params, self.evaluator.params)

    # Solver and time-grid selection

    def select_time_vector(self, t0, tf, n_samples, dt, sys, solver_mode=None):
        """
        Build time samples on [t0, tf] and return (time_vector, dt, len).

        An explicit ``n_samples`` or ``dt`` wins; both together are refused. With neither, the automatic grid depends on the
        solver: fixed-step solvers (:data:`FIXED_STEP_SOLVERS`) integrate on
        the grid, so ``dt`` is :func:`~minilink.core.system.automatic_step_of`:
        the system's smallest time constant scaled by
        :data:`~minilink.core.system.AUTO_DT_SCALE` (:data:`~minilink.core.system.DEFAULT_STEP`
        when the system states none), rounded down to a divisor
        of the sample period when a block holds a signal; adaptive solvers pick
        their own steps, so the grid is only a reporting resolution with
        :data:`~minilink.simulation.time_grid.DEFAULT_N_SAMPLES` points.
        """
        # An adaptive solver picks its own steps: the DEFAULT_N_SAMPLES reporting grid
        default_dt = None

        # A fixed-step solver steps on the grid: Δt = 0.1 τ_min, dividing the hold period
        if solver_mode in FIXED_STEP_SOLVERS:
            default_dt = automatic_step_of(sys.solver_info)

        return build_time_grid(
            t0, tf, n_samples=n_samples, dt=dt, default_dt=default_dt
        )

    def select_solver(self, sys, user_solver=None):
        """
        Choose the solver backend label from the system and options.

        - If the user has specified a solver, return it.
        - If the system has discontinuous behavior, return ``"euler"``.
        - If a block holds a signal over a sample period (``solver_info
          ["sample_period"]``, a noise source), return ``"rk4"``:
          the automatic grid then steps at a divisor of that period.
        - Otherwise, return ``"scipy"``.
        """
        if user_solver is not None:
            return user_solver
        if sys.solver_info.get("discontinuous_behavior", False):
            return "euler"
        if sys.solver_info.get("sample_period") is not None:
            return "rk4"
        return "scipy"

    ###########################################################################
    # Internal machinery
    ###########################################################################

    def resolve_and_build_evaluator(self, sys, backend):
        """``(backend, evaluator)``: ``sys`` compiled with ``backend``, or JAX then NumPy on ``"auto"``."""
        return build_on_auto(
            lambda backend: self.build_evaluator(sys, backend), backend
        )

    def build_evaluator(self, sys, backend):
        """``sys`` compiled with ``backend``."""
        return sys.compile(backend=backend)

    def parse_solver(self, solver):
        """``(backend key, options)`` of a solver label, the options a copy of the preset's."""
        if solver not in SOLVER_PRESETS:
            raise ValueError(
                f"Unknown solver {solver!r}; expected one of {list(SOLVER_PRESETS)!r}."
            )
        key, options = SOLVER_PRESETS[solver]

        return key, dict(options)

    def select_backend(self, solver_backend_key):
        """
        The integrating function of a solver backend key.

        Each is ``integrate(evaluator, times, x0, u=None, params=None, ...) ->
        (x, records, counters)`` over an evaluator of the dynamics primitives
        (``f(x, u, t)`` and its ``nominal_input``). ``u`` is ``None`` (the
        nominal input), a sampled ``(m, n_pts)`` matrix (each sample held over
        its period), or a function ``u(t)`` (read where the method evaluates
        ``f``). ``x`` is ``(n, n_pts)``; ``records`` are a diagram's named
        signals read off each step's own pass, ``(n_steps, r)``, when a
        fixed-step preset is given ``record=`` (else ``None``); ``counters``
        are the simulation's evaluation counts for the verbose panel.
        """
        if solver_backend_key == "scipy":
            return integrate_scipy
        if solver_backend_key == "euler":
            return integrate_euler
        if solver_backend_key == "rk4":
            return integrate_rk4
        raise ValueError(f"Unknown solver '{solver_backend_key}'")

    def recorded_signals(self, x_traj, u_traj, params, local, nested, records):
        """
        The trajectory's named signals by name, ``(dim, n_samples)`` each, on the simulation's numbers.

        ``records`` are the fixed-step simulation's own, at the start of each step, the
        last sample one more signal pass; without them every saved sample takes
        one pass (vectorized on JAX). A nested block's signal is read one level at
        a time by the diagram.
        """
        signals = {}
        if local:
            ev = self.evaluator
            layout = ev.record_layout(local)
            xs = np.asarray(x_traj, dtype=float).T
            us = np.asarray(u_traj, dtype=float).T
            if records is None:
                values = values_at_samples(ev, layout, xs, us, self.t, params)
            else:
                last = ev.record_at(xs[-1], us[-1], self.t[-1], params, layout)
                values = np.concatenate(
                    [np.asarray(records, dtype=float), np.asarray(last)[None, :]]
                )

            # Each name's columns of the stacked record
            start = 0
            for name, sl, op in layout:
                dim = (sl.stop - sl.start) if op is None else int(op.u_dim)
                signals[name] = values[:, start : start + dim].T
                start += dim

        if nested:
            tree = self.evaluator.params if params is None else params
            traj = Trajectory(t=self.t, x=x_traj, u=u_traj)
            for name in nested:
                signals[name] = self.sys.port_samples(traj, name, tree)

        return signals


###############################################################################
# Internal machinery
###############################################################################


def split_record(record):
    """``(local, nested)``: the names a simulation's own signal pass reads, and those of a block inside a nested diagram."""
    names = tuple(record or ())
    local = tuple(name for name in names if "/" not in name.rpartition(":")[0])
    nested = tuple(name for name in names if name not in local)

    return local, nested


def input_of(sys, evaluator, times, u, port):
    """
    ``(u_traj, u_solver)``: a trajectory's input as the trajectory keeps it, ``(m, n_samples)``, and as the solver reads it.

    ``None`` is the nominal input ``ū`` on every sample, which the solver reads
    as ``None``; a function of time is sampled for the trajectory and read by
    the solver as ``u(t)`` of the full input; any other ``u`` (a matrix, a
    vector, a scalar) is the sampled matrix, each sample held over its period.
    ``port`` describes one input port, the others at their nominal values.
    """
    if u is None:
        u_traj = np.zeros((sys.m, len(times)))
        if sys.m > 0:
            u_traj[:, :] = evaluator._u_nominal.reshape(sys.m, 1)
        return u_traj, None

    u_traj = coerce_forced_input(sys, times, u, port=port)
    if not callable(u):
        return u_traj, u_traj

    def u_of_t(t):
        return coerce_forced_input(sys, np.array([t]), u, port)[:, 0]

    return u_traj, u_of_t


def values_at_samples(ev, layout, xs, us, ts, params):
    """The recorded values at every saved sample, ``(n_samples, r)``: one signal pass each, one ``vmap`` on JAX."""
    if ev.backend == "jax":
        jax = ev.jax
        at = jax.vmap(
            lambda x, u, t: ev.record_at(x, u, t, params, layout), in_axes=(0, 0, 0)
        )
        return np.asarray(jax.jit(at)(xs, us, ts))

    return np.stack(
        [ev.record_at(x, u, t, params, layout) for x, u, t in zip(xs, us, ts)]
    )


def require_dynamic_system(sys) -> None:
    """Refuse a system without continuous state: a static leaf or a step system."""
    if not isinstance(sys, DynamicSystem):
        if sys.n == 0:
            raise TypeError(
                "Static System leaves use StaticSimulator via "
                "compute_trajectory, or construct StaticSimulator directly."
            )
        raise TypeError(
            f"Cannot simulate {type(sys).__name__} with n={sys.n}; "
            "use DynamicSystem for state evolution."
        )


def print_setup_panel(sim: Simulator, notes: list[str]) -> None:
    """The verbose setup panel: model, grid, solver, backend and the advisories."""
    print_simulation_preamble(
        title="===               Time-Domain Simulation                  ===",
        system_name=sim.sys.name,
        n=sim.sys.n,
        m=sim.sys.m,
        x0=sim.x0,
        t0=sim.t0,
        tf=sim.tf,
        n_samples=sim.n_samples,
        dt=sim.dt,
        solver_mode=sim.solver_mode,
        user_solver=sim.user_solver,
        backend=sim.backend,
        auto_time_grid=sim.auto_time_grid,
        solver_options=sim.solver_backend_options or None,
        notes=notes or None,
    )


def simulator_text(sim):
    """The print text of a simulator: its solver, step and grid, and the system."""
    headline = (
        f"Simulator, solver={sim.solver_mode!r}, dt={sim.dt:g}, N={sim.n_samples}"
    )
    body = [body_line("sys", inspect_inline(sim.sys))]

    return format_inspect(headline, body)
