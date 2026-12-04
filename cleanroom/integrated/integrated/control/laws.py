"""The PI, PD and PID laws: three classes, each with its own equations and its own state.

The control prototype (round 1) with round 2's amendments (control 11): one class per law (R1, R6),
not one class with flags; ``y_filt0`` gone; the integral limits ``e_int_min``/``e_int_max``
dropped (the recommendation: the command's clamp is the anti-windup, R5). The derivative acts on
the measurement, ``−y`` in the reference form and ``−e`` in the error form, as today, so a
reference step gives no kick. ``P`` is today's, borrowed: it is the prototype's law.
"""

import numpy as np

from minilink.core.backends import array_module
from minilink.core.roles import ErrorDriven
from minilink.core.system import DynamicSystem, fastest_time_constant

###############################################################################
# Public API
###############################################################################


class PI(ErrorDriven, DynamicSystem):
    """``u = Kp e + Ki z``, ``ż = e``, the integral held while the command saturates and ``e`` drives it further. State ``z``."""

    def __init__(self, Kp=1.0, Ki=0.0, *, dim=1, ports="error", u_min=-np.inf, u_max=np.inf):
        super().__init__(int(dim))
        self.dim = int(dim)
        self.params = axis_vectors(self.dim, Kp=Kp, Ki=Ki, u_min=u_min, u_max=u_max)
        self.state.labels = [f"e_int{i}" for i in range(self.dim)]
        self.port_layout = self.add_error_ports(ports, self.dim)
        self.add_output_port("u", dim=self.dim, function=self.ctl, dependencies=self.error_dependencies)
        self.solver_info["smallest_time_constant"] = fastest_time_constant(np.zeros(self.dim))

    def f(self, x, u, t=0.0, params=None):
        params = self.params if params is None else params
        xp = array_module(x, u)

        Kp = params["Kp"]
        Ki = params["Ki"]
        u_min = params["u_min"]
        u_max = params["u_max"]

        e = self.error(u)
        z = x

        # ż = e, held while u = Kp e + Ki z is saturated and e drives it further
        u_free = Kp * e + Ki * z
        dz = xp.where(winding(xp, u_free, e, u_min, u_max), 0.0, e)

        return dz

    def ctl(self, x, u, t=0.0, params=None):
        params = self.params if params is None else params
        xp = array_module(x, u)

        Kp = params["Kp"]
        Ki = params["Ki"]
        u_min = params["u_min"]
        u_max = params["u_max"]

        e = self.error(u)
        z = x

        # u = Kp e + Ki z, inside the actuator limits
        u_cmd = xp.clip(Kp * e + Ki * z, u_min, u_max)

        return u_cmd


class PD(ErrorDriven, DynamicSystem):
    """``u = Kp e − Kd ṁ_f``, ``τ ṁ_f = m − m_f`` on the measured signal ``m`` (``−y``, or ``−e``). State ``m_f``."""

    def __init__(self, Kp=1.0, Kd=0.0, tau=0.1, *, dim=1, ports="error", u_min=-np.inf, u_max=np.inf):
        require_positive_tau(tau)
        super().__init__(int(dim))
        self.dim = int(dim)
        self.params = axis_vectors(self.dim, Kp=Kp, Kd=Kd, tau=tau, u_min=u_min, u_max=u_max)
        self.state.labels = [f"d_filt{i}" for i in range(self.dim)]
        self.port_layout = self.add_error_ports(ports, self.dim)
        self.add_output_port("u", dim=self.dim, function=self.ctl, dependencies=self.error_dependencies)
        self.solver_info["smallest_time_constant"] = fastest_time_constant(-1.0 / self.params["tau"])

    def f(self, x, u, t=0.0, params=None):
        params = self.params if params is None else params

        tau = params["tau"]

        m = self.measured(u)
        m_f = x

        # τ ṁ_f = m − m_f
        dm_f = (m - m_f) / tau

        return dm_f

    def ctl(self, x, u, t=0.0, params=None):
        params = self.params if params is None else params
        xp = array_module(x, u)

        Kp = params["Kp"]
        Kd = params["Kd"]
        tau = params["tau"]
        u_min = params["u_min"]
        u_max = params["u_max"]

        e = self.error(u)
        m = self.measured(u)
        m_f = x

        # u = Kp e − Kd ṁ_f, ṁ_f = (m − m_f) / τ, inside the actuator limits
        dm_f = (m - m_f) / tau
        u_cmd = xp.clip(Kp * e - Kd * dm_f, u_min, u_max)

        return u_cmd

    def measured(self, u):
        """The signal the derivative acts on: ``−y`` (reference form, no kick on a step of ``r``) or ``−e``."""
        if self.port_layout == "error":
            return -self.error(u)
        return u[self.dim:]


class PID(ErrorDriven, DynamicSystem):
    """``u = Kp e + Ki z − Kd ṁ_f``: ``ż = e`` held while saturated, ``τ ṁ_f = m − m_f``. State ``[z; m_f]``."""

    def __init__(self, Kp=1.0, Ki=0.0, Kd=0.0, tau=0.1, *, dim=1, ports="error", u_min=-np.inf, u_max=np.inf):
        require_positive_tau(tau)
        super().__init__(2 * int(dim))
        self.dim = int(dim)
        self.params = axis_vectors(self.dim, Kp=Kp, Ki=Ki, Kd=Kd, tau=tau, u_min=u_min, u_max=u_max)
        self.state.labels = [f"e_int{i}" for i in range(self.dim)] + [f"d_filt{i}" for i in range(self.dim)]
        self.port_layout = self.add_error_ports(ports, self.dim)
        self.add_output_port("u", dim=self.dim, function=self.ctl, dependencies=self.error_dependencies)
        poles = np.concatenate([np.zeros(self.dim), -1.0 / self.params["tau"]])
        self.solver_info["smallest_time_constant"] = fastest_time_constant(poles)

    def f(self, x, u, t=0.0, params=None):
        params = self.params if params is None else params
        xp = array_module(x, u)

        Kp = params["Kp"]
        Ki = params["Ki"]
        Kd = params["Kd"]
        tau = params["tau"]
        u_min = params["u_min"]
        u_max = params["u_max"]
        n = self.dim

        e = self.error(u)
        m = self.measured(u)
        z = x[:n]
        m_f = x[n:]

        # τ ṁ_f = m − m_f; ż = e, held while u is saturated and e drives it further
        dm_f = (m - m_f) / tau
        u_free = Kp * e + Ki * z - Kd * dm_f
        dz = xp.where(winding(xp, u_free, e, u_min, u_max), 0.0, e)

        return xp.concatenate([dz, dm_f])

    def ctl(self, x, u, t=0.0, params=None):
        params = self.params if params is None else params
        xp = array_module(x, u)

        Kp = params["Kp"]
        Ki = params["Ki"]
        Kd = params["Kd"]
        tau = params["tau"]
        u_min = params["u_min"]
        u_max = params["u_max"]
        n = self.dim

        e = self.error(u)
        m = self.measured(u)
        z = x[:n]
        m_f = x[n:]

        # u = Kp e + Ki z − Kd ṁ_f, ṁ_f = (m − m_f) / τ, inside the actuator limits
        dm_f = (m - m_f) / tau
        u_cmd = xp.clip(Kp * e + Ki * z - Kd * dm_f, u_min, u_max)

        return u_cmd

    measured = PD.measured


###############################################################################
# Internal machinery
###############################################################################


def axis_vectors(dim, **values):
    """Each number as a vector of the law's dimension: a scalar broadcast, a vector as given."""
    out = {}
    for key, value in values.items():
        v = np.asarray(value, dtype=float).reshape(-1)
        out[key] = np.full(dim, float(v[0])) if v.size == 1 else v
    return out


def winding(xp, u_free, e, u_min, u_max):
    """Whether the integrator would wind up: the command on a limit and the error pushing it further."""
    return ((u_free >= u_max) & (e > 0)) | ((u_free <= u_min) & (e < 0))


def require_positive_tau(tau):
    if np.any(np.asarray(tau, dtype=float) <= 0.0):
        raise ValueError("tau must be positive (it divides the filter rate)")
