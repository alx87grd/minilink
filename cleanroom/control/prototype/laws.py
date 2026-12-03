"""Control laws: the state feedback, the feedback along a path, and the P, PI, PD, PID family."""

import numpy as np

from minilink.core.backends import array_module
from minilink.core.roles import ErrorDriven
from minilink.core.system import DynamicSystem, System


class StateFeedback(System):
    """The static state feedback ``u = ū − K (x − x̄)``: input ``x``, output ``u``."""

    def __init__(self, K, x_bar=None, u_bar=None):
        K = np.atleast_2d(np.asarray(K, dtype=float))
        m, n = K.shape
        super().__init__(0)

        # Parameters
        self.params = {
            "K": K,
            "x_bar": np.zeros(n) if x_bar is None else np.asarray(x_bar, dtype=float),
            "u_bar": np.zeros(m) if u_bar is None else np.asarray(u_bar, dtype=float),
        }

        # Ports
        self.add_input_port("x", dim=n)
        self.add_output_port("u", dim=m, function=self.ctl, dependencies=("x",))

    def ctl(self, x, u, t=0.0, params=None):
        params = self.params if params is None else params

        K = params["K"]
        x_bar = params["x_bar"]
        u_bar = params["u_bar"]

        u_cmd = u_bar - K @ (u - x_bar)

        return u_cmd


class TrajectoryFeedback(System):
    """The feedback along a path ``u = u_d(t) − K(t) (x − x_d(t))``, the samples read linearly between their times.

    A constant ``x_d``, ``u_d`` gives the time-varying regulator about a point.
    """

    def __init__(self, t, K, x_d, u_d):
        t = np.asarray(t, dtype=float)
        K = np.asarray(K, dtype=float)
        x_d = np.broadcast_to(np.asarray(x_d, dtype=float), (t.size, K.shape[2])).copy()
        u_d = np.broadcast_to(np.asarray(u_d, dtype=float), (t.size, K.shape[1])).copy()
        super().__init__(0)

        # Parameters: the samples of the schedule
        self.params = {"t": t, "K": K, "x_d": x_d, "u_d": u_d}

        # Ports
        self.add_input_port("x", dim=K.shape[2])
        self.add_output_port(
            "u", dim=K.shape[1], function=self.ctl, dependencies=("x",)
        )

    def ctl(self, x, u, t=0.0, params=None):
        params = self.params if params is None else params
        xp = array_module(u)

        t_k = params["t"]
        K_k = params["K"]
        x_d_k = params["x_d"]
        u_d_k = params["u_d"]

        # The schedule at t, held past its ends
        K = sampled(xp, t, t_k, K_k)
        x_d = sampled(xp, t, t_k, x_d_k)
        u_d = sampled(xp, t, t_k, u_d_k)

        u_cmd = u_d - K @ (u - x_d)

        return u_cmd

    def plot_gain_schedule(self, show=True):
        """``K(t)``, one line per entry."""
        # Lazy import: the graphics load on first use, not with the laws
        import matplotlib.pyplot as plt

        t = self.params["t"]
        K = self.params["K"]
        fig, ax = plt.subplots()
        for i in range(K.shape[1]):
            for j in range(K.shape[2]):
                ax.plot(t, K[:, i, j], label=f"K[{i},{j}]")
        ax.set_xlabel("t [s]")
        ax.legend()
        if show:
            plt.show()
        return fig


class P(ErrorDriven, System):
    """The proportional law ``u = Kp e``."""

    def __init__(self, Kp=1.0, *, dim=1, ports="error", u_min=-np.inf, u_max=np.inf):
        super().__init__(0)
        self.params = gains(dim, Kp=Kp, u_min=u_min, u_max=u_max)
        self.port_layout = self.add_error_ports(ports, dim)
        self.add_output_port(
            "u", dim=dim, function=self.ctl, dependencies=self.error_dependencies
        )

    def ctl(self, x, u, t=0.0, params=None):
        params = self.params if params is None else params
        xp = array_module(u)

        Kp = params["Kp"]
        u_min = params["u_min"]
        u_max = params["u_max"]

        e = self.error(u)

        u_cmd = xp.clip(Kp * e, u_min, u_max)

        return u_cmd


class PI(ErrorDriven, DynamicSystem):
    """The proportional-integral law ``u = Kp e + Ki z``, ``ż = e``, the integral held while the command saturates."""

    def __init__(
        self, Kp=1.0, Ki=0.0, *, dim=1, ports="error", u_min=-np.inf, u_max=np.inf
    ):
        super().__init__(dim)
        self.params = gains(dim, Kp=Kp, Ki=Ki, u_min=u_min, u_max=u_max)
        self.port_layout = self.add_error_ports(ports, dim)
        self.add_output_port(
            "u", dim=dim, function=self.ctl, dependencies=self.error_dependencies
        )

    def f(self, x, u, t=0.0, params=None):
        params = self.params if params is None else params
        xp = array_module(x, u)

        Kp = params["Kp"]
        Ki = params["Ki"]
        u_min = params["u_min"]
        u_max = params["u_max"]

        e = self.error(u)
        z = x

        # ż = e, stopped while u is saturated and e drives it further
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

        u_cmd = xp.clip(Kp * e + Ki * z, u_min, u_max)

        return u_cmd


class PD(ErrorDriven, DynamicSystem):
    """The proportional-derivative law ``u = Kp e + Kd ė_f``, the rate filtered: ``τ ẏ_f = e − y_f``, ``ė_f = (e − y_f) / τ``."""

    def __init__(
        self,
        Kp=1.0,
        Kd=0.0,
        tau=0.1,
        *,
        dim=1,
        ports="error",
        u_min=-np.inf,
        u_max=np.inf,
    ):
        super().__init__(dim)
        self.params = gains(dim, Kp=Kp, Kd=Kd, tau=tau, u_min=u_min, u_max=u_max)
        self.port_layout = self.add_error_ports(ports, dim)
        self.add_output_port(
            "u", dim=dim, function=self.ctl, dependencies=self.error_dependencies
        )

    def f(self, x, u, t=0.0, params=None):
        params = self.params if params is None else params

        tau = params["tau"]

        e = self.error(u)
        y_f = x

        dy_f = (e - y_f) / tau

        return dy_f

    def ctl(self, x, u, t=0.0, params=None):
        params = self.params if params is None else params
        xp = array_module(x, u)

        Kp = params["Kp"]
        Kd = params["Kd"]
        tau = params["tau"]
        u_min = params["u_min"]
        u_max = params["u_max"]

        e = self.error(u)
        y_f = x

        de_f = (e - y_f) / tau
        u_cmd = xp.clip(Kp * e + Kd * de_f, u_min, u_max)

        return u_cmd


class PID(ErrorDriven, DynamicSystem):
    """The PID law ``u = Kp e + Ki z + Kd ė_f``: ``ż = e`` held while saturated, ``τ ẏ_f = e − y_f``. State ``[z; y_f]``."""

    def __init__(
        self,
        Kp=1.0,
        Ki=0.0,
        Kd=0.0,
        tau=0.1,
        *,
        dim=1,
        ports="error",
        u_min=-np.inf,
        u_max=np.inf,
    ):
        super().__init__(2 * dim)
        self.params = gains(dim, Kp=Kp, Ki=Ki, Kd=Kd, tau=tau, u_min=u_min, u_max=u_max)
        self.port_layout = self.add_error_ports(ports, dim)
        self.add_output_port(
            "u", dim=dim, function=self.ctl, dependencies=self.error_dependencies
        )
        self.dim = dim

    def f(self, x, u, t=0.0, params=None):
        params = self.params if params is None else params
        xp = array_module(x, u)

        Kp = params["Kp"]
        Ki = params["Ki"]
        Kd = params["Kd"]
        tau = params["tau"]
        u_min = params["u_min"]
        u_max = params["u_max"]

        e = self.error(u)
        z = x[: self.dim]
        y_f = x[self.dim :]

        # τ ẏ_f = e − y_f; ż = e, stopped while u is saturated and e drives it further
        de_f = (e - y_f) / tau
        u_free = Kp * e + Ki * z + Kd * de_f
        dz = xp.where(winding(xp, u_free, e, u_min, u_max), 0.0, e)
        dx = xp.concatenate([dz, de_f])

        return dx

    def ctl(self, x, u, t=0.0, params=None):
        params = self.params if params is None else params
        xp = array_module(x, u)

        Kp = params["Kp"]
        Ki = params["Ki"]
        Kd = params["Kd"]
        tau = params["tau"]
        u_min = params["u_min"]
        u_max = params["u_max"]

        e = self.error(u)
        z = x[: self.dim]
        y_f = x[self.dim :]

        de_f = (e - y_f) / tau
        u_cmd = xp.clip(Kp * e + Ki * z + Kd * de_f, u_min, u_max)

        return u_cmd


###############################################################################
# Internal machinery
###############################################################################


def gains(dim, **values):
    """The parameters as arrays of the law's dimension."""
    return {key: np.full(dim, value, dtype=float) for key, value in values.items()}


def winding(xp, u_free, e, u_min, u_max):
    """Whether the integrator would wind up: the command saturated and the error pushing it further."""
    return ((u_free > u_max) & (e > 0)) | ((u_free < u_min) & (e < 0))


def sampled(xp, t, t_k, values):
    """``values`` at ``t`` by linear interpolation between the samples ``t_k``, held at the ends."""
    i = xp.clip(xp.searchsorted(t_k, t) - 1, 0, t_k.size - 2)
    s = xp.clip((t - t_k[i]) / (t_k[i + 1] - t_k[i]), 0.0, 1.0)
    return (1.0 - s) * values[i] + s * values[i + 1]
