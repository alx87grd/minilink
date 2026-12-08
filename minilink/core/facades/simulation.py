"""Simulation shortcuts: compile a system, simulate it, score the run."""

import numpy as np

###############################################################################
# Public API
###############################################################################


class SystemSimulation:
    """
    Simulation shortcuts every :class:`~minilink.core.system.System` has: compile, simulate, score.

    Relies on attributes defined by :class:`~minilink.core.system.System`
    (``n``, ``m``, ``x0``, ``traj``). The latest rollout is cached on
    :attr:`traj` as a convenience only; library code never reads it as an
    input. On a static ``System`` (``n=0``), :meth:`compute_trajectory` uses
    :class:`~minilink.simulation.static_simulator.StaticSimulator`;
    :class:`DynamicSimulation` and :class:`StepSimulation` override it.
    """

    def compile(self, *, backend="numpy", verbose=False):
        """
        Convenience shortcut to compile the system into a backend evaluator.

        This delegates to :func:`minilink.core.compile.compile`.
        """
        # A real cycle through minilink.core.system
        from minilink.core.compile.compiler import compile as compile_system

        return compile_system(self, backend=backend, verbose=verbose)

    def compute_trajectory(
        self,
        tf=10,
        u=None,
        *,
        port=None,
        t0=0,
        n_samples=None,
        dt=None,
        solver=None,
        show=False,
        x0=None,
        backend="numpy",
        verbose=False,
    ):
        """
        Convenience shortcut to sample boundary IO on a time grid, under the nominal input or ``u``.

        On static ``System`` leaves (``n=0``), this uses
        :class:`~minilink.simulation.static_simulator.StaticSimulator`, not ODE
        integration. Continuous systems override via :class:`DynamicSimulation`.

        Parameters
        ----------
        u : array_like or callable, optional
            The prescribed input: a sampled matrix ``(m, N)`` (a column per
            sample, the layout of ``traj.u``), a function ``u(t)`` of the full
            input, a constant vector, or a scalar on a one-input system; ``None``
            is the nominal input. With ``port`` it describes that one
            port, the others at their nominal values.
        n_samples : int, optional
            Number of time samples on ``[t0, tf]``, endpoints included.
        backend : str
            Passed to the simulator (default ``"numpy"``).
            Use ``backend="auto"`` (see :data:`~minilink.core.backends.BACKEND_AUTO`)
            to try JAX then fall back to NumPy.
        verbose : bool
            Print simulator setup (solver, ``dt``, compile backend). Default
            ``False``: the run is silent unless asked.

        Returns
        -------
        Trajectory
            The sampled trajectory, also stored in :attr:`traj`.
        """
        # A real cycle through minilink.core.system
        from minilink.simulation.static_simulator import StaticSimulator

        sim = StaticSimulator(
            self,
            x0=x0,
            t0=t0,
            tf=tf,
            n_samples=n_samples,
            dt=dt,
            solver=solver,
            backend=backend,
            verbose=verbose,
        )
        traj = sim.solve(u=u, port=port)

        if show:
            # A real cycle through minilink.core.system
            from minilink.graphical.signals import plot_time_signals

            plot_time_signals(self, traj)

        self.traj = traj

        return traj

    def compute_cost(self, cost, *, of=None, traj=None):
        """
        Convenience shortcut returning the cost ``J`` of a trajectory, as a number.

        ``J`` is the running cost integrated along the trajectory (the trapezoid
        of :meth:`~minilink.core.costs.CostFunction.integrate`) plus the
        terminal cost at its end.

        Parameters
        ----------
        cost : CostFunction
            Cost written for the system that is scored.
        of : System or str, optional
            On a diagram, the block to score, as it ran inside the diagram: the
            block or its id, ``of="plant"``: its recorded run, ``traj.of`` (a
            default run records the plant's input), else its input rebuilt from
            the diagram's states with the blocks' current numbers. ``None``
            scores this whole system in its own ``(x, u)``.
        traj : Trajectory, optional
            Trajectory of this system; defaults to the last one computed.

        Returns
        -------
        float
            The cost ``J``.
        """
        scored = scored_trajectory(self, of, traj)
        _, running = cost.integrate(scored)

        # J = ∫ g dt + h(x(t_N), t_N)
        J = float(running[-1]) + float(cost.h(scored.x[:, -1], float(scored.t[-1])))

        return J


class DynamicSimulation:
    """
    Continuous-time simulation for :class:`~minilink.core.system.DynamicSystem`, through the :class:`~minilink.simulation.simulator.Simulator`.
    """

    def compute_trajectory(
        self,
        tf=10,
        u=None,
        *,
        port=None,
        t0=0,
        n_samples=None,
        dt=None,
        solver=None,
        show=False,
        x0=None,
        backend="numpy",
        verbose=False,
        solver_warnings="warn",
        record="plant",
    ):
        """
        Convenience shortcut to simulate the system, under its nominal input or ``u``, and return a trajectory.

        This method is a façade over :class:`~minilink.simulation.simulator.Simulator`.
        It uses model defaults such as :attr:`x0` and stores the resulting
        trajectory in :attr:`traj` for later convenience.

        Parameters
        ----------
        u : array_like or callable, optional
            The prescribed input: a sampled matrix ``(m, N)`` (a column per
            sample, the layout of ``traj.u``, so ``compute_trajectory(tf, u=run.u)``
            replays a run), a function ``u(t)`` of the full input, a constant
            vector, or a scalar on a one-input system; ``None`` is the nominal
            input. A sampled input is held over each sample period and a function
            of time is read where the solver evaluates ``f``, on every solver.
        port : str, optional
            The one input port ``u`` describes, the others kept at their nominal
            values.
        n_samples : int, optional
            Number of time samples on ``[t0, tf]``, endpoints included.
        backend : str
            Passed to :class:`~minilink.simulation.simulator.Simulator` (default ``"numpy"``).
            Use ``backend="auto"`` (see :data:`~minilink.core.backends.BACKEND_AUTO`)
            to try JAX then fall back to NumPy.
        verbose : bool
            Print solver selection, time grid, and compile backend (default
            ``False``).
        solver_warnings : str
            ``"warn"`` (default), ``"error"``, or ``"ignore"`` for discontinuous-loop
            warnings (see :mod:`minilink.simulation.solver_warnings`).
        record : "plant", None, sequence of str or "all"
            A diagram's signals kept in the trajectory's ``signals``, from the
            run itself on the run's numbers: ``"plant"`` (the default) the
            plant's whole input ``"plant:u"`` when the diagram has a ``plant``
            block, so ``traj.of("plant")`` is the plant's complete run; ``None``
            nothing (the fastest run); names, ``"block:port"``, a block's whole
            input ``"block:u"``, a nested block by its path; ``"all"`` every
            output port of every block. A fixed-step run reads them off each
            step's own first stage; an adaptive run computes them at the saved
            samples after the run. A lone block records nothing (its ``x`` and
            ``u`` are the trajectory) and refuses names.

        Returns
        -------
        Trajectory
            The simulated trajectory, also stored in :attr:`traj`.
        """
        # A real cycle through minilink.core.system
        from minilink.core.diagram import subsystem_layouts
        from minilink.core.trajectory import Trajectory
        from minilink.simulation.simulator import Simulator

        sim = Simulator(
            self,
            x0=x0,
            t0=t0,
            tf=tf,
            n_samples=n_samples,
            dt=dt,
            solver=solver,
            backend=backend,
            verbose=verbose,
            solver_warnings=solver_warnings,
        )
        traj = sim.solve(u=u, port=port, record=recorded_names_of(self, record))
        if hasattr(self, "state_index"):
            # A diagram's run: every block's state slice, the inputs recorded
            traj = Trajectory(
                t=traj.t,
                x=traj.x,
                u=traj.u,
                signals=traj.signals,
                roles=subsystem_layouts(self, traj.signal_names),
            )

        if show:
            # A real cycle through minilink.core.system
            from minilink.graphical.signals import plot_time_signals

            plot_time_signals(self, traj)

        self.traj = traj

        return traj

    def rollout_batch(
        self,
        x0,
        tf=None,
        u=None,
        *,
        t0=0.0,
        dt=None,
        n_steps=None,
        params=None,
        solver="rk4",
        backend="auto",
    ):
        """
        Roll out a batch of trajectories from initial states ``x0`` (shape ``(B, n)``).

        One run per start, on the compiled form of the system: one ``jax.vmap``
        on JAX, a loop on NumPy (``backend="auto"``: JAX when it imports and
        the system traces).

        Parameters
        ----------
        x0 : array_like, shape ``(B, n)``
            One initial state per rollout in the batch.
        tf : float, optional
            End time in seconds (defaults to ``10.0`` when neither ``tf``,
            ``n_steps``, nor ``u`` is given). Mutually exclusive with
            ``n_steps``.
        u : array_like, optional
            Held inputs per step: ``None`` (nominal input), ``(N, m)`` shared
            by every member, or ``(B, N, m)`` one sequence per member.
        t0 : float
            Start time in seconds (default ``0.0``).
        dt : float, optional
            Integration step in seconds; defaults to the system's automatic
            step (``AUTO_DT_SCALE * smallest_time_constant``).
        n_steps : int, optional
            Number of integration steps (mutually exclusive with ``tf``).
        params : dict, optional
            Parameter tree; any leaf with one more leading dimension than the
            system's own (leading axis ``B``) is swept across the batch.
        solver : {"rk4", "euler"}
            Fixed-step integration formula (default ``"rk4"``).
        backend : {"auto", "jax", "numpy"}
            Array backend: ``"auto"`` (default) tries JAX ``vmap`` and falls
            back to NumPy.

        Returns
        -------
        t : np.ndarray, shape ``(N + 1,)``
            Sample times from ``t0`` to ``t0 + N * dt``.
        xs : np.ndarray, shape ``(B, N + 1, n)``
            Sampled states, ``xs[member, sample, state]``; one run is
            :meth:`compute_trajectory`.
        """
        # A real cycle through minilink.core.system
        from minilink.core.compile.compiler import build_on_auto

        t, dt_step, steps = batch_time_grid(self, tf, t0, dt, n_steps, u)
        _, ev = build_on_auto(lambda b: self.compile(backend=b), backend=backend)
        xs = ev.rollout_batch(
            x0, u, t0=t0, dt=dt_step, n_steps=steps, params=params, solver=solver
        )

        return t, np.asarray(xs)


class StepSimulation:
    """
    The run verbs of :class:`~minilink.core.discrete.step_system.StepSystem`: the ticks and, on a clock, the dense run.

    :meth:`compute_rollout` gives the ticks, what ``evaluate`` scores;
    :meth:`compute_trajectory` is the same scan with a continuous plant's
    substeps kept, wherever continuous time is underneath (a system on a clock
    with a continuous source, a sampled loop on a continuous plant). A tick law
    has no continuous time: it refuses it.
    """

    def compute_trajectory(
        self,
        tf=10.0,
        u=None,
        *,
        x0=None,
        t0=0.0,
        dt=None,
        solver=None,
        backend="numpy",
        record="plant",
        show=False,
        verbose=False,
    ):
        """
        The run with the continuous plant's substeps kept: a :class:`~minilink.core.trajectory.Trajectory` on ``[t0, tf]``.

        The same scan as :meth:`compute_rollout`, its value at each tick the tick
        value bit for bit; inside each period the plant shows its substep ends
        and every other block its state at the tick, the input held.
        ``solver="scipy"`` runs the host clock runner instead: the same blocks
        ticked on the host and the plant integrated adaptively between the
        ticks, the cross-check (NumPy). A loop of step systems (no continuous
        plant) has only its ticks: it refuses, naming :meth:`compute_rollout`.

        Parameters
        ----------
        tf : float
            End of the run in seconds; the run takes ``round((tf - t0) / Δ)`` ticks,
            and warns when it so ends at another time than ``tf``.
        u : array, sequence, callable, or None, optional
            The input of each tick, as for :meth:`compute_rollout`.
        x0 : array, optional
            Initial state; defaults to :attr:`x0`.
        t0 : float
            The clock's origin.
        dt : float, optional
            The plant's integration step, ``⌈Δ / dt⌉`` steps per period (a loop
            with a continuous plant); ``None`` is the automatic step,
            ``AUTO_DT_SCALE`` times the plant's smallest time constant.
        solver : None, "rk4", "euler" or "scipy"
            ``None``: the scan with the plant's own formula (RK4); ``"rk4"`` or
            ``"euler"``: the scan with that formula; ``"scipy"``: the host clock
            runner.
        record : "plant", None, sequence of str or "all"
            Signals kept from the run's own signal pass, in the trajectory's
            ``signals``: ``"plant"`` (the default) the plant's input
            ``"plant:u"`` when the loop has a plant, so ``traj.of("plant")`` and
            the read-backs (plots, animation, overlays) compute nothing again;
            ``None`` nothing; names, ``"path/block:port"`` (a block's output) or
            ``"plant:u"``; ``"all"`` every block output and the plant's input.
            The host clock runner (``solver="scipy"``) records nothing.
        """
        # Tools import core (DESIGN §3): the step runs load on first use
        from minilink.simulation.discrete.step_runs import run_dense

        traj = run_dense(
            self,
            tf,
            u,
            x0=x0,
            t0=t0,
            dt=dt,
            solver=solver,
            backend=backend,
            record=record,
            verbose=verbose,
        )
        self.traj = traj

        if show:
            self.plot_trajectory(traj)

        return traj

    def compute_rollout(
        self,
        n_steps,
        u=None,
        *,
        x0=None,
        t0=0.0,
        dt=None,
        record="plant",
        backend="numpy",
        show=False,
        verbose=False,
    ):
        """
        Convenience shortcut to roll out a discrete-time step system: its ticks, a :class:`~minilink.core.trajectory.Trajectory`.

        The samples sit at ``t = k`` on a tick law, at ``t = t0 + k·Δ``
        seconds on a system on a clock of period ``Δ``.

        Parameters
        ----------
        n_steps : int
            Number of step transitions to apply: ``n_steps + 1`` samples.
        u : array, sequence, callable, or None, optional
            The input of each step: ``None`` (the nominal input), a constant
            vector, an ``(m, n_steps)`` sequence (a column per step, the layout
            of ``traj.u``), or ``u(k)``.
        x0 : array, optional
            Initial state; defaults to :attr:`x0`.
        t0 : float
            The clock's origin, the time of the first tick (a system on a clock).
        dt : float, optional
            The continuous plant's integration step, as for :meth:`compute_trajectory`.
        record : "plant", None, sequence of str or "all"
            Signals kept at the ticks from the run's own signal pass, as for
            :meth:`compute_trajectory`: the plant's input by default.
        backend : str
            Backend passed to :meth:`compile`.
        show : bool
            If ``True``, plot the rollout via :meth:`plot_rollout`.

        Returns
        -------
        Trajectory
            The ticks ``(t, x, u)``, also stored in :attr:`traj`.
        """
        # Tools import core (DESIGN §3): the step runs load on first use
        from minilink.simulation.discrete.step_runs import run_ticks

        traj = run_ticks(
            self,
            n_steps,
            u,
            x0=x0,
            t0=t0,
            dt=dt,
            record=record,
            backend=backend,
            verbose=verbose,
        )
        self.traj = traj

        if show:
            self.plot_rollout(traj)

        return traj


###############################################################################
# Internal machinery
###############################################################################


def recorded_names_of(system, record):
    """The names a run records: ``"plant"`` the plant's input when there is one, ``None`` nothing, ``"all"`` every output port, else the names given."""
    diagram = hasattr(system, "state_index")
    if record is None:
        return ()
    if isinstance(record, str) and record == "plant":
        return ("plant:u",) if diagram and "plant" in system.subsystems else ()
    if isinstance(record, str) and record == "all":
        if not diagram:
            return ()
        return tuple(
            f"{sys_id}:{port_id}"
            for sys_id, block in system.subsystems.items()
            for port_id in block.outputs
        )
    require_record_names(record)
    require_signals_to_record(system)

    return tuple(record)


def require_record_names(record):
    """Refuse a record that is not ``"plant"``, ``"all"``, ``None`` or a sequence of names."""
    if isinstance(record, str):
        raise ValueError(
            f"record={record!r}: pass 'plant', 'all', None, or a sequence of names "
            f"such as ({record!r},)"
        )


def require_signals_to_record(system):
    """Refuse a record on a leaf: its signals are its state and input, already in the trajectory."""
    if not hasattr(system, "reconstruct_internal_signals"):
        raise TypeError(
            f"{system.name} is a leaf: its trajectory already holds its x and u; "
            "record= names the internal signals of a diagram"
        )


def scored_trajectory(system, of, traj):
    """The trajectory a cost shortcut scores: the system's own, or one block's inside it (its recorded run, else reconstructed)."""
    # A real cycle through minilink.core.system
    from minilink.core.diagram import DiagramSystem, subsystem_run

    traj = system.traj if traj is None else traj
    if traj is None:
        raise ValueError(
            "no trajectory to score: call compute_trajectory() first, or pass traj"
        )
    if of is None:
        return traj
    if not hasattr(system, "subsystem_id"):
        raise ValueError(
            f"of= names a block inside a diagram; {system.name!r} is not a diagram"
        )

    # The block's run as recorded (its input among the signals), else rebuilt
    # from the diagram's states on a continuous diagram
    path = of if isinstance(of, str) else system.subsystem_id(of)
    recorded = traj.roles.get(path)
    if recorded is not None and recorded["u"] is not None:
        return traj.of(path)
    if not isinstance(system, DiagramSystem):
        raise ValueError(
            f"this run records no input for {path!r}: record=({path + ':u'!r},)"
        )

    return subsystem_run(system, path, traj)


def batch_time_grid(system, tf, t0, dt, n_steps, u):
    """Resolve ``(t, dt, n_steps)`` for :meth:`DynamicSimulation.rollout_batch`."""
    # A real cycle through minilink.core.system
    from minilink.core.system import automatic_step_of

    if tf is not None and n_steps is not None:
        raise ValueError("pass tf or n_steps, not both")

    t0 = float(t0)
    dt_step = automatic_step_of(system.solver_info) if dt is None else float(dt)
    if dt_step <= 0.0:
        raise ValueError(f"dt must be positive, got {dt_step}")

    if n_steps is None:
        if tf is None and u is not None:
            steps = int(np.asarray(u).shape[-2])
        else:
            end = 10.0 if tf is None else float(tf)
            duration = end - t0
            if duration < 0.0:
                raise ValueError(f"tf ({end}) must be >= t0 ({t0})")
            steps = 0 if duration == 0.0 else max(1, int(round(duration / dt_step)))
            if steps > 0:
                dt_step = duration / steps
    else:
        steps = int(n_steps)
        if steps < 0:
            raise ValueError(f"n_steps must be non-negative, got {steps}")

    t = np.linspace(t0, t0 + steps * dt_step, steps + 1)

    return t, dt_step, steps
