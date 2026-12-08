"""Analysis shortcuts: a system's Jacobian, linearization, transfer function and equilibria."""


###############################################################################
# Public API
###############################################################################


class SystemAnalysis:
    """
    Analysis shortcuts every :class:`~minilink.core.system.System` has.
    """

    def jacobian(
        self,
        of,
        wrt,
        x_bar=None,
        u_bar=None,
        t=0.0,
        params=None,
        *,
        method="auto",
        eps=None,
    ):
        """Return ``d(of)/d(wrt)`` at an operating point, as a NumPy array.

        ``plant.jacobian("f", "x")`` is ∂f/∂x at the nominal point;
        ``plant.jacobian("f", "u", x_bar, u_bar)`` at ``(x̄, ū)``. ``of`` is
        ``"f"``, an output port id, or a diagram wire ``"block:port"``; ``wrt``
        is ``"x"``, ``"u"``, an input port id, ``"t"``, ``"params"`` (dict
        result), or a wire. See :func:`minilink.analysis.derivatives.jacobian`.
        """
        # Tools import core (DESIGN §3): the analysis band loads on first use
        from minilink.analysis.derivatives import jacobian

        return jacobian(self, of, wrt, x_bar, u_bar, t, params, method=method, eps=eps)


class LinearAnalysis:
    """
    The linear-model shortcuts, in ``s`` on a :class:`~minilink.core.system.DynamicSystem` and in ``z`` on a :class:`~minilink.core.discrete.step_system.StepSystem` (``t`` its tick).
    """

    def linearize(
        self,
        x_bar=None,
        u_bar=None,
        t=0.0,
        params=None,
        *,
        of=None,
        wrt=None,
        method="auto",
        eps=None,
    ):
        """Linearize about ``(x_bar, u_bar)`` and return a ``LinearizedSystem`` (a ``LinearizedStepSystem`` on a step system).

        ``lin = plant.linearize(x_bar)`` gives ``lin.A()``, ``lin.B()``,
        ``lin.C()``, ``lin.D()``, the point ``lin.x_bar``, and the pure
        deviation model ``lin.deviation_model()``. See :func:`minilink.analysis.linearization.linearize`.
        """
        # A real cycle through minilink.core.system
        from minilink.analysis.linearization import linearize

        return linearize(
            self, x_bar, u_bar, t, params, of=of, wrt=wrt, method=method, eps=eps
        )

    def transfer_function(
        self,
        x_bar=None,
        u_bar=None,
        t=0.0,
        params=None,
        *,
        of=None,
        wrt=None,
        method="auto",
        eps=None,
        minimal=None,
    ):
        """Return one SISO channel of the linearization as a ``TransferFunction``.

        See :func:`minilink.analysis.frequency.transfer_function`.
        """
        # A real cycle through minilink.core.system
        from minilink.analysis.frequency import transfer_function

        return transfer_function(
            self,
            x_bar,
            u_bar,
            t,
            params,
            of=of,
            wrt=wrt,
            method=method,
            eps=eps,
            minimal=minimal,
        )


class DynamicAnalysis(LinearAnalysis):
    """
    Analysis shortcuts for :class:`~minilink.core.system.DynamicSystem`: each forwards to its :mod:`minilink.analysis` function.
    """

    def discretize(self, dt, *, solver="rk4", substeps=1):
        """Return this system on a clock of period ``dt``, its input held: a ``DiscretizedSystem``.

        ``plant.discretize(0.05)`` is ``discretize(plant, 0.05)``. See
        :func:`minilink.analysis.discretization.discretize`.
        """
        # Tools import core (DESIGN §3): the analysis band loads on first use
        from minilink.analysis.discretization import discretize

        return discretize(self, dt, solver=solver, substeps=substeps)

    def find_equilibrium(
        self, x_guess=None, u_bar=None, t=0.0, params=None, *, tol=1e-9
    ):
        """Return a state near ``x_guess`` where ``f`` vanishes.

        See :func:`minilink.analysis.equilibria.find_equilibrium`.
        """
        # Tools import core (DESIGN §3): the analysis band loads on first use
        from minilink.analysis.equilibria import find_equilibrium

        return find_equilibrium(self, x_guess, u_bar, t, params, tol=tol)


class StepAnalysis(LinearAnalysis):
    """
    Analysis shortcuts for :class:`~minilink.core.discrete.step_system.StepSystem`: the Jacobian of ``step`` at a tick ``k``, and the linear model in ``z``.
    """

    def jacobian(
        self,
        of,
        wrt,
        x_bar=None,
        u_bar=None,
        k=0,
        params=None,
        *,
        method="auto",
        eps=None,
    ):
        """Return ``d(of)/d(wrt)`` at ``(x_bar, u_bar, k)``; ``of="step"`` is the update map.

        See :func:`minilink.analysis.derivatives.jacobian`.
        """
        # Tools import core (DESIGN §3): the analysis band loads on first use
        from minilink.analysis.derivatives import jacobian

        return jacobian(self, of, wrt, x_bar, u_bar, k, params, method=method, eps=eps)
