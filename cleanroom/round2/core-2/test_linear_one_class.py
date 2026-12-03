"""Item 6: can the linear lattice become fewer classes without bringing back ruling 11's defect?

Run from the worktree root, headless:
    MINILINK_HEADLESS=1 MPLBACKEND=Agg PYTHONPATH=$PWD python cleanroom/round2/core-2/test_linear_one_class.py

Four checks, on today's library:

1. The defect ruling 11 fixed: a model in the deviations whose ``f = A x + B u`` ignores the
   point it stores (reviewer A's prototype ``LinearSystem``), closed under ``lqr(lin)``, does not
   hold the upright pendulum at pi.
2. The merged base: ``StateSpace(A, B, C, D)``, a ``StateSpaceSystem`` whose matrix methods read
   ``params`` (``LTISystem`` and ``ConstantMatrices`` folded into the base), simulates
   byte-identically to today's ``LTISystem`` (the deviation model).
3. The ruling-11 model as one subclass of that base, no mixin: simulates byte-identically to
   today's ``LinearizedSystem`` under today's ``lqr`` law, and holds pi.
4. A parametric plant (``SingleMass``'s matrices from ``params``) on the merged base, byte-identical
   to today's ``SingleMass``.
"""

import numpy as np

from minilink.analysis.linearization import linearize
from minilink.control.design import lqr
from minilink.dynamics.abstraction.state_space import LTISystem, StateSpaceSystem
from minilink.dynamics.catalog.mass_spring_damper.linear import SingleMass
from minilink.dynamics.catalog.pendulum.pendulum import Pendulum


class StateSpace(StateSpaceSystem):
    """``ẋ = A x + B u``, ``y = C x + D u``; the matrices are ``params``, a subclass may compute them."""

    def __init__(self, A=None, B=None, C=None, D=None, *, state_dim=None, input_dim=None, output_dim=None):
        if A is None:
            super().__init__(state_dim=state_dim, input_dim=input_dim, output_dim=output_dim)
            return
        n, m = np.shape(B)
        C = np.eye(n) if C is None else C
        D = np.zeros((np.shape(C)[0], m)) if D is None else D
        super().__init__(state_dim=n, input_dim=m, output_dim=np.shape(C)[0], feedthrough=bool(np.any(D)))
        self.params = {"A": A, "B": B, "C": C, "D": D}

    def A(self, t=0.0, params=None):
        params = self.params if params is None else params
        return params["A"]

    def B(self, t=0.0, params=None):
        params = self.params if params is None else params
        return params["B"]

    def C(self, t=0.0, params=None):
        params = self.params if params is None else params
        return params["C"]

    def D(self, t=0.0, params=None):
        params = self.params if params is None else params
        return params["D"]


class Linearized(StateSpace):
    """``ẋ = f(x̄, ū) + A (x − x̄) + B (u − ū)``, ``y = h(x̄, ū) + C (x − x̄) + D (u − ū)``."""

    def __init__(self, A, B, C, D, *, x_bar, u_bar, y_bar, dx_bar):
        super().__init__(A, B, C, D)
        self.params.update(x_bar=x_bar, u_bar=u_bar, y_bar=y_bar, dx_bar=dx_bar)
        self.state.nominal_value = x_bar

    def f(self, x, u, t=0.0, params=None):
        params = self.params if params is None else params

        A = params["A"]
        B = params["B"]
        x_bar = params["x_bar"]
        u_bar = params["u_bar"]
        dx_bar = params["dx_bar"]

        dx = dx_bar + A @ (x - x_bar) + B @ (u - u_bar)

        return dx

    def h(self, x, u, t=0.0, params=None):
        params = self.params if params is None else params

        C = params["C"]
        D = params["D"]
        x_bar = params["x_bar"]
        u_bar = params["u_bar"]
        y_bar = params["y_bar"]

        y = y_bar + C @ (x - x_bar) + D @ (u - u_bar)

        return y


class IgnoresPoint(StateSpace):
    """Reviewer A's prototype shape: stores the point, ``f = A x + B u``."""


class MergedSingleMass(StateSpace):
    """``SingleMass``'s matrices, computed from ``params`` on the merged base."""

    def __init__(self):
        super().__init__(state_dim=2, input_dim=1, output_dim=1)
        self.params = {"mass": 1.0, "k": 2.0, "b": 0.0}

    A = SingleMass.A
    B = SingleMass.B
    C = SingleMass.C
    D = SingleMass.D


def same(a, b):
    return a.shape == b.shape and np.array_equal(a, b)


plant = Pendulum()
x_up = np.array([np.pi, 0.0])
lin = linearize(plant, x_bar=x_up)
law = lqr(lin, np.diag([10.0, 1.0]), np.array([[1.0]]))
x0 = x_up + np.array([-0.01, 0.0])
grid = dict(x0=x0, tf=6.0, n_samples=61)

# 1. The defect
ignores = IgnoresPoint(lin.A(), lin.B(), lin.C(), lin.D())
final = (law @ ignores).compute_trajectory(**grid).x[:, -1]
print(f"1. f ignores x_bar: final angle {final[0]:.4f} rad (pi = {np.pi:.4f})")

# 2. The merged base against today's LTISystem
dev_today = lin.deviation_model()
dev_merged = StateSpace(lin.A(), lin.B(), lin.C(), lin.D())
u_open = dict(x0=np.array([0.01, 0.0]), tf=2.0, n_samples=21)
t_today = dev_today.compute_trajectory(**u_open)
t_merged = dev_merged.compute_trajectory(**u_open)
print(f"2. StateSpace(A, B, C, D) vs LTISystem: byte-identical x: {same(t_today.x, t_merged.x)}")
assert isinstance(dev_today, LTISystem)

# 3. The ruling-11 subclass against today's LinearizedSystem
p = lin.params
merged_lin = Linearized(
    lin.A(), lin.B(), lin.C(), lin.D(), x_bar=p["x_bar"], u_bar=p["u_bar"], y_bar=p["y_bar"], dx_bar=p["dx_bar"]
)
on_today = (law @ lin).compute_trajectory(**grid)
on_merged = (law @ merged_lin).compute_trajectory(**grid)
print(
    f"3. Linearized(StateSpace) vs LinearizedSystem: byte-identical x: {same(on_today.x, on_merged.x)}; "
    f"final angle {on_merged.x[0, -1]:.6f}"
)

# 4. A parametric plant on the merged base
mass_today = SingleMass().compute_trajectory(x0=np.array([1.0, 0.0]), tf=3.0, n_samples=31)
mass_merged = MergedSingleMass().compute_trajectory(x0=np.array([1.0, 0.0]), tf=3.0, n_samples=31)
print(f"4. SingleMass on the merged base: byte-identical x: {same(mass_today.x, mass_merged.x)}")
