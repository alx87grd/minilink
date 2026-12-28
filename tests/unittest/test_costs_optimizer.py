import copy

import numpy as np

from tests.unittest.planning_helpers import edited
import pytest
from minilink.core.costs import (
    CostFunction,
    QuadraticCost,
    ScaledCost,
    SumCost,
    TimeCost,
)
from minilink.core.trajectory import Trajectory


def test_time_cost_is_unity_off_target_zero_on_target():
    cost = TimeCost(x_bar=np.zeros(2), radius=0.1)
    assert cost.g(np.array([1.0, 0.0]), np.zeros(1)) == 1.0
    assert cost.g(np.array([0.02, 0.0]), np.zeros(1)) == 0.0
    assert cost.h(np.array([1.0, 0.0])) == 0.0


def test_time_cost_from_system_targets_the_nominal_state():
    from minilink.core.system import DynamicSystem

    sys = DynamicSystem(state_dim=2, input_dim=1)
    sys.state.nominal_value = np.array([np.pi, 0.0])
    cost = TimeCost.from_system(sys, radius=0.1)
    np.testing.assert_array_equal(cost.x_bar, [np.pi, 0.0])
    assert cost.g(np.array([np.pi, 0.0]), np.zeros(1)) == 0.0
    assert cost.g(np.zeros(2), np.zeros(1)) == 1.0
    target = TimeCost.from_system(sys, x_bar=[1.0, 2.0])
    np.testing.assert_array_equal(target.x_bar, [1.0, 2.0])


def test_time_cost_jax_matches_numpy():
    jax = pytest.importorskip("jax")
    import jax.numpy as jnp

    cost = TimeCost(x_bar=np.zeros(2), radius=0.1)
    states = jnp.array([[1.0, 0.0], [0.02, 0.0], [0.0, 0.0]])
    u = jnp.zeros(1)

    def g_at(x):
        return cost.g(x, u)

    jax_values = jax.vmap(g_at)(states)
    numpy_values = np.array([cost.g(np.asarray(x), np.zeros(1)) for x in states])
    assert np.allclose(np.asarray(jax_values), numpy_values)


def make_quadratic(n: int = 2, m: int = 1) -> QuadraticCost:
    return QuadraticCost(
        Q=np.eye(n),
        R=np.eye(m),
        S=np.zeros((n, n)),
        x_bar=np.zeros(n),
        u_bar=np.zeros(m),
    )


class _ParamCost(CostFunction):
    """Running cost that reads ``params['w']`` to check forwarding."""

    def g(self, x, u, t=0.0, params=None):
        return 0.0 if params is None else float(params["w"])

    def h(self, x, t=0.0, params=None):
        return 0.0


def test_sum_cost_is_additive():
    c1 = make_quadratic()
    c2 = make_quadratic()
    s = c1 + c2
    x = np.array([1.0, 2.0])
    u = np.array([3.0])
    assert isinstance(s, SumCost)
    assert s.g(x, u) == pytest.approx(c1.g(x, u) + c2.g(x, u))
    assert s.h(x) == pytest.approx(c1.h(x) + c2.h(x))


def test_add_flattens_nested_sums():
    a, b, c = make_quadratic(), make_quadratic(), make_quadratic()
    s = a + b + c
    assert isinstance(s, SumCost)
    assert len(s.terms) == 3


def test_a_sum_holding_one_cost_object_twice_is_refused():
    q = make_quadratic()
    for twice in (lambda: q + 10 * q, lambda: q + q, lambda: 2 * q + 3 * q):
        with pytest.raises(ValueError, match="11 \\* q"):
            twice()
    with pytest.raises(ValueError, match="twice"):
        SumCost.of(q, obstacle=q)
    with pytest.raises(ValueError, match="twice"):
        (q + make_quadratic()) + q

    # One weighted term, or a copy, is the same cost
    x = np.array([1.0, 2.0])
    u = np.array([3.0])
    assert (11 * q).g(x, u) == pytest.approx(11.0 * q.g(x, u))
    assert (q + 10 * copy.deepcopy(q)).g(x, u) == pytest.approx(11.0 * q.g(x, u))


def test_a_sums_keys_do_not_depend_on_the_bracketing():
    a, b, c = make_quadratic(), make_quadratic(), make_quadratic()
    assert list(((a + b) + c).terms) == list((a + (b + c)).terms)
    assert list(SumCost.of(a, SumCost.of(b, obstacle=c)).terms) == [
        "QuadraticCost",
        "QuadraticCost2",
        "obstacle",
    ]


def test_the_quadratic_bound_holds_for_an_indefinite_weight():
    from minilink.core.costs import quadratic_max
    from minilink.core.sets import BoxSet

    box = BoxSet([-1.0, -1.0], [1.0, 1.0])
    grid = np.stack(np.meshgrid(*[np.linspace(-1.0, 1.0, 41)] * 2), -1).reshape(-1, 2)
    for W in (np.diag([1.0, -1.0]), np.array([[1.0, 2.0], [2.0, -1.0]])):
        largest = np.max(np.einsum("ki,ij,kj->k", grid, W, grid))
        assert quadratic_max(W, [0.0, 0.0], box) >= largest - 1e-12


def test_sum_builtin_uses_radd_zero_seed():
    costs = [make_quadratic() for _ in range(3)]
    s = sum(costs)
    x = np.array([1.0, 2.0])
    u = np.array([3.0])
    assert isinstance(s, SumCost)
    assert s.g(x, u) == pytest.approx(3.0 * costs[0].g(x, u))


def test_scaled_cost_weights():
    c = make_quadratic()
    x = np.array([1.0, 2.0])
    u = np.array([3.0])
    weighted = 2.5 * c
    assert isinstance(weighted, ScaledCost)
    assert weighted.g(x, u) == pytest.approx(2.5 * c.g(x, u))
    combo = c + 2.0 * make_quadratic()
    assert combo.g(x, u) == pytest.approx(3.0 * c.g(x, u))


def total(cost, traj, discount_rate=0.0):
    """J = ∫ e^{−ρt} g dt + h(x(t_N)) along ``traj``."""
    _, running = cost.integrate(traj, discount_rate=discount_rate)
    return float(running[-1]) + float(cost.h(traj.x[:, -1], traj.t[-1]))


def test_scaled_and_summed_costs_take_the_discount_as_an_argument():
    d = QuadraticCost(
        Q=np.eye(2),
        R=np.eye(1),
        S=np.zeros((2, 2)),
        x_bar=np.zeros(2),
        u_bar=np.zeros(1),
    )
    t = np.linspace(0.0, 2.0, 21)
    traj = Trajectory(t=t, x=np.ones((2, t.size)), u=np.ones((1, t.size)))
    assert total(2.0 * d, traj) == pytest.approx(2.0 * total(d, traj))
    pair = d + copy.deepcopy(d)
    discounted = total(pair, traj, discount_rate=0.5)
    assert discounted == pytest.approx(2.0 * total(d, traj, discount_rate=0.5))
    assert discounted < total(pair, traj)
    assert not hasattr(pair, "discount_rate")


def test_params_reach_each_term_by_its_id():
    s = make_quadratic() + _ParamCost()
    x = np.array([1.0, 2.0])
    u = np.array([3.0])
    base = make_quadratic().g(x, u)
    assert list(s.terms) == ["QuadraticCost", "_ParamCost"]
    assert s.g(
        x, u, params=edited(s.params, {"_ParamCost": {"w": 5.0}})
    ) == pytest.approx(base + 5.0)
    scaled = 3.0 * _ParamCost()
    assert scaled.g(x, u, params={"weight": 3.0, "cost": {"w": 2.0}}) == pytest.approx(
        6.0
    )
    with pytest.raises(ValueError, match="unknown cost term"):
        s.g(x, u, params={"w": 5.0})  # a flat dictionary names no term


def test_a_composite_cost_nests_its_terms_params_like_a_diagram():
    q = make_quadratic()
    other = make_quadratic()
    obstacle = 5.0 * TimeCost(x_bar=np.zeros(2))
    cost = q + obstacle + other
    x, u = np.array([1.0, 2.0]), np.array([1.0])

    # Ids from the class names, verbatim, a repeat suffixed; a scaled term takes its cost's
    assert list(cost.terms) == ["QuadraticCost", "TimeCost", "QuadraticCost2"]
    assert cost.params["TimeCost"] == {
        "weight": 5.0,
        "cost": {"x_bar": obstacle.cost.x_bar, "radius": obstacle.cost.radius},
    }

    # A tree with one term moved changes that term only; the attributes are views
    zero_obstacle = edited(cost.params, {"TimeCost": {"weight": 0.0}})
    assert cost.g(x, u, params=zero_obstacle) == pytest.approx(
        q.g(x, u) + other.g(x, u)
    )
    q.R[0, 0] = 3.0
    assert cost.g(x, u) == pytest.approx(q.g(x, u) + 5.0 + other.g(x, u))
    cost.params = edited(cost.params, {"TimeCost": {"weight": 2.0}})
    assert obstacle.weight == 2.0

    # Named terms keep their names; sum() flattens like +
    named = SumCost.of(tracking=q, effort=other)
    assert list(named.terms) == ["tracking", "effort"]
    assert list(sum([q, other, make_quadratic()]).terms) == [
        "QuadraticCost",
        "QuadraticCost2",
        "QuadraticCost3",
    ]


@pytest.mark.jax
def test_the_gradient_reaches_every_cost_weight():
    import jax
    import jax.numpy as jnp

    cost = make_quadratic() + 5.0 * TimeCost(x_bar=np.zeros(2))
    x, u = jnp.array([1.0, 2.0]), jnp.array([1.0])
    params = jax.tree_util.tree_map(jnp.asarray, cost.params)
    grad = jax.grad(lambda p: cost.g(x, u, params=p))(params)

    # ∂g/∂Q = (x − x̄)(x − x̄)ᵀ, ∂g/∂w = g₀ = 1 off the target
    np.testing.assert_allclose(grad["QuadraticCost"]["Q"], np.outer(x, x))
    assert float(grad["TimeCost"]["weight"]) == pytest.approx(1.0)


def test_the_running_cost_of_a_sum_on_a_trajectory():
    c = make_quadratic()
    s = c + copy.deepcopy(c)
    t = np.linspace(0.0, 1.0, 5)
    traj = Trajectory(t=t, x=np.ones((2, 5)), u=np.ones((1, 5)))
    assert total(s, traj) == pytest.approx(2.0 * total(c, traj))


def test_compute_cost_scores_a_system_or_a_block_inside_a_diagram():
    import matplotlib

    matplotlib.use("Agg", force=True)
    from minilink import Pendulum
    from minilink.control import StateFeedback

    plant = Pendulum()
    plant.x0 = np.array([0.5, 0.0])
    cost = QuadraticCost.from_system(plant, S=np.eye(2))

    # Open loop: the plant's own trajectory
    traj = plant.compute_trajectory(tf=1.0, dt=0.05, verbose=False)
    assert plant.compute_cost(cost) == pytest.approx(total(cost, traj))

    # Closed loop: the plant as it ran inside the loop, last or given trajectory
    loop = StateFeedback(K=[[5.0, 1.0]]) @ plant
    loop_traj = loop.compute_trajectory(
        tf=1.0, dt=0.05, record=("plant:u",), verbose=False
    )
    J = total(cost, loop_traj.of("plant"))
    assert loop.compute_cost(cost, of=plant) == pytest.approx(J)
    assert loop.compute_cost(cost, of="plant", traj=loop_traj) == pytest.approx(J)

    # A run without the plant's input recorded: the cost rebuilds it from the states
    bare = loop.compute_trajectory(tf=1.0, dt=0.05, verbose=False)
    assert loop.compute_cost(cost, of="plant", traj=bare) == pytest.approx(J)

    # of=None scores the loop in its own (x, u): here x = plant state, u = r
    loop_cost = QuadraticCost.from_system(loop, S=np.eye(2))
    assert loop.compute_cost(loop_cost) == pytest.approx(total(loop_cost, loop_traj))

    result = loop.plot_cost(cost, of=plant, show=False)
    assert result is not None
    assert plant.plot_cost(cost, show=False) is not None


def test_a_quadratic_cost_targets_the_operating_point_by_default():
    from minilink import Pendulum

    plant = Pendulum()
    plant.state.nominal_value = np.array([np.pi, 0.0])
    plant.inputs["u"].nominal_value = np.array([0.2])
    cost = QuadraticCost.from_system(plant)
    np.testing.assert_allclose(cost.x_bar, [np.pi, 0.0])
    np.testing.assert_allclose(cost.u_bar, [0.2])


def test_a_quadratic_cost_of_two_weights_regulates_the_origin():
    """``QuadraticCost(Q, R)``: ``S``, ``x_bar``, ``u_bar`` zero, sized by ``Q`` and ``R``."""
    Q = np.diag([2.0, 1.0])
    R = np.array([[0.5]])
    cost = QuadraticCost(Q, R)
    np.testing.assert_array_equal(cost.S, np.zeros((2, 2)))
    np.testing.assert_array_equal(cost.x_bar, np.zeros(2))
    np.testing.assert_array_equal(cost.u_bar, np.zeros(1))
    x = np.array([1.0, -2.0])
    u = np.array([3.0])
    # g = xᵀ Q x + uᵀ R u = 2 + 4 + 4.5, h = 0
    assert cost.g(x, u) == 10.5
    assert cost.h(x) == 0.0
    full = QuadraticCost(Q, R, np.zeros((2, 2)), np.zeros(2), np.zeros(1))
    assert cost.g(x, u) == full.g(x, u)


def test_a_quadratic_cost_of_two_weights_on_jax():
    pytest.importorskip("jax")
    import jax.numpy as jnp

    cost = QuadraticCost(np.diag([2.0, 1.0]), np.array([[0.5]]))
    g = cost.g(jnp.array([1.0, -2.0]), jnp.array([3.0]))
    assert isinstance(g, jnp.ndarray)
    assert float(g) == 10.5


def test_compute_cost_needs_a_trajectory_and_a_diagram_for_of():
    from minilink import Pendulum

    plant = Pendulum()
    cost = QuadraticCost.from_system(plant)
    with pytest.raises(ValueError, match="compute_trajectory"):
        plant.compute_cost(cost)
    plant.compute_trajectory(tf=0.1, dt=0.05, verbose=False)
    with pytest.raises(ValueError, match="not a diagram"):
        plant.compute_cost(cost, of=plant)


def test_jax_twin_cost_grad():
    jax = pytest.importorskip("jax")
    import jax.numpy as jnp

    s = make_quadratic() + make_quadratic()

    def g(x):
        return s.g(x, jnp.zeros(1))

    gradient = jax.grad(g)(jnp.array([1.0, 2.0]))
    assert np.asarray(gradient).shape == (2,)


from minilink.optimization.mathematical_program import MathematicalProgram
from minilink.optimization.optimizer import Optimizer


def _quadratic_program() -> MathematicalProgram:

    def J(z: np.ndarray):
        return z[0] ** 2

    def grad_J(z: np.ndarray) -> np.ndarray:
        return np.array([2.0 * z[0]])

    return MathematicalProgram(n_z=1, J=J, grad_J=grad_J)


def test_a_solve_always_records_the_backend_solves_wall_time():
    prog = _quadratic_program()
    opt = Optimizer(
        prog,
        z0=np.array([1.0]),
        method="slsqp",
        options={"disp": False, "maxiter": 50},
    )
    out = opt.solve()
    assert isinstance(out.solve_time_s, float)
    assert out.solve_time_s >= 0.0
    assert out.success


def test_scipy_minimize_disp_prints_report(capsys):
    prog = _quadratic_program()
    opt = Optimizer(
        prog,
        z0=np.array([1.0]),
        method="slsqp",
        options={"disp": False, "maxiter": 50},
    )
    out = opt.solve(verbose=True)
    captured = capsys.readouterr()
    assert "Optimization Program" in captured.out
    assert "method=" in captured.out
    assert "Running solver" in captured.out
    assert "OptimizationResult, success=" in captured.out
    assert "solve_time_s:" in captured.out
    assert out.solve_time_s is not None
    assert out.success


def test_scipy_minimize_progress_callback_z_J_t():
    samples: list[tuple[np.ndarray, float, float]] = []
    prog = _quadratic_program()
    opt = Optimizer(
        prog,
        z0=np.array([1.0]),
        method="slsqp",
        options={"disp": False, "maxiter": 50},
    )

    def prog_cb(z: np.ndarray, Jv: float, t: float) -> None:
        samples.append((z.copy(), Jv, t))

    out = opt.solve(callback=prog_cb)
    assert out.success
    assert len(samples) >= 1
    for z, Jv, t in samples:
        assert z.shape == (1,)
        assert Jv == pytest.approx(float(z[0] ** 2))
        assert t >= 0.0
    times = [s[2] for s in samples]
    assert times == sorted(times)


def test_the_optimizer_takes_a_list_of_callbacks():
    opt = Optimizer(
        _quadratic_program(),
        z0=np.array([1.0]),
        method="slsqp",
        options={"disp": False, "maxiter": 50},
    )
    first, second = [], []
    opt.solve(
        callback=[lambda z, J, t: first.append(J), lambda z, J, t: second.append(J)]
    )
    assert len(first) >= 1
    assert first == second


def test_solve_accepts_one_off_initial_guess_without_recompiling():
    prog = _quadratic_program()
    opt = Optimizer(
        prog,
        z0=np.array([1.0]),
        method="slsqp",
        options={"disp": False, "maxiter": 50},
    )
    program_evaluator = opt.compiled
    out = opt.solve(z0=np.array([2.0]))
    assert opt.compiled is program_evaluator
    assert out.success
    assert np.allclose(out.z, [0.0], atol=1e-08)


def test_ipopt_without_cyipopt_names_the_install(monkeypatch):
    import sys

    monkeypatch.setitem(sys.modules, "cyipopt", None)  # import cyipopt fails
    prog = MathematicalProgram(n_z=1, J=lambda z: float(z[0] ** 2))
    with pytest.raises(
        ImportError, match=r"conda install -c conda-forge cyipopt"
    ) as refusal:
        Optimizer(prog, z0=np.zeros(1), method="ipopt")
    assert isinstance(refusal.value.__cause__, ImportError)


_IPOPT_QUIET = {"print_level": 0, "max_iter": 200}


@pytest.mark.ipopt
def test_ipopt_unconstrained_quadratic():
    pytest.importorskip("cyipopt")

    def J(z: np.ndarray):
        return 0.5 * np.sum((z - np.array([1.0, 2.0])) ** 2)

    def grad_J(z: np.ndarray) -> np.ndarray:
        return z - np.array([1.0, 2.0])

    prog = MathematicalProgram(n_z=2, J=J, grad_J=grad_J)
    out = Optimizer(prog, z0=np.zeros(2), method="ipopt", options=_IPOPT_QUIET).solve()
    assert out.success
    assert np.allclose(out.z, [1.0, 2.0], atol=1e-06)
    assert out.J is not None and out.J < 1e-10


@pytest.mark.ipopt
def test_ipopt_box_bounds():
    pytest.importorskip("cyipopt")

    def J(z: np.ndarray):
        return 0.5 * np.sum(z**2)

    def grad_J(z: np.ndarray) -> np.ndarray:
        return z

    prog = MathematicalProgram(
        n_z=3, J=J, grad_J=grad_J, lower=np.ones(3), upper=np.full(3, np.inf)
    )
    out = Optimizer(
        prog, z0=2.0 * np.ones(3), method="ipopt", options=_IPOPT_QUIET
    ).solve()
    assert out.success
    assert np.allclose(out.z, np.ones(3), atol=1e-06)


@pytest.mark.ipopt
def test_ipopt_equality_constraint():
    pytest.importorskip("cyipopt")

    def J(z: np.ndarray):
        return z[0] + z[1]

    def grad_J(z: np.ndarray) -> np.ndarray:
        return np.array([1.0, 1.0])

    def h(z: np.ndarray) -> np.ndarray:
        return np.array([z[0] ** 2 + z[1] ** 2 - 1.0])

    def jac_h(z: np.ndarray) -> np.ndarray:
        return np.array([[2.0 * z[0], 2.0 * z[1]]])

    prog = MathematicalProgram(n_z=2, J=J, h=h, grad_J=grad_J, jac_h=jac_h)
    out = Optimizer(
        prog, z0=np.array([-0.5, -0.5]), method="ipopt", options=_IPOPT_QUIET
    ).solve()
    assert out.success
    assert np.allclose(out.z, [-1.0 / np.sqrt(2.0), -1.0 / np.sqrt(2.0)], atol=1e-05)


@pytest.mark.ipopt
def test_ipopt_inequality_with_bounds():
    pytest.importorskip("cyipopt")

    def J(z: np.ndarray):
        return (z[0] - 2.0) ** 2 + (z[1] - 1.0) ** 2

    def grad_J(z: np.ndarray) -> np.ndarray:
        return np.array([2.0 * (z[0] - 2.0), 2.0 * (z[1] - 1.0)])

    def g(z: np.ndarray) -> np.ndarray:
        return np.array([1.0 - z[0] - z[1]])

    def jac_g(z: np.ndarray) -> np.ndarray:
        return np.array([[-1.0, -1.0]])

    prog = MathematicalProgram(
        n_z=2,
        J=J,
        g=g,
        grad_J=grad_J,
        jac_g=jac_g,
        lower=np.zeros(2),
        upper=np.full(2, np.inf),
    )
    out = Optimizer(
        prog, z0=np.array([0.5, 0.5]), method="ipopt", options=_IPOPT_QUIET
    ).solve()
    assert out.success
    assert np.allclose(out.z, [1.0, 0.0], atol=0.0001)


@pytest.mark.ipopt
def test_ipopt_records_the_solve_time():
    pytest.importorskip("cyipopt")

    def J(z: np.ndarray):
        return z[0] ** 2

    def grad_J(z: np.ndarray) -> np.ndarray:
        return np.array([2.0 * z[0]])

    prog = MathematicalProgram(n_z=1, J=J, grad_J=grad_J)
    opt = Optimizer(prog, z0=np.array([1.0]), method="ipopt", options=_IPOPT_QUIET)
    out = opt.solve()
    assert out.success
    assert out.solve_time_s is not None and out.solve_time_s >= 0.0


@pytest.mark.ipopt
def test_ipopt_solve_callback_not_supported():
    pytest.importorskip("cyipopt")

    def J(z: np.ndarray):
        return z[0] ** 2

    def grad_J(z: np.ndarray) -> np.ndarray:
        return np.array([2.0 * z[0]])

    prog = MathematicalProgram(n_z=1, J=J, grad_J=grad_J)
    opt = Optimizer(prog, z0=np.array([1.0]), method="ipopt", options=_IPOPT_QUIET)

    def _cb(z: np.ndarray, _J: float, _t: float) -> None:
        del z, _J, _t

    with pytest.raises(NotImplementedError, match="does not support solve\\(callback"):
        opt.solve(callback=_cb)


# --- the method table: the program's class, "auto", and the first-order backend ---


def quadratic_program(**fields):
    from minilink.optimization.mathematical_program import MathematicalProgram

    target = np.array([1.0, -2.0])
    return MathematicalProgram(
        n_z=2,
        J=lambda z: (z - target) @ (z - target),
        grad_J=lambda z: 2.0 * (z - target),
        **fields,
    )


def test_the_program_class_is_read_from_its_fields():
    from minilink.optimization.mathematical_program import program_class

    assert program_class(quadratic_program()) == "unconstrained"
    assert program_class(quadratic_program(lower=[0.0, -np.inf])) == "bounded"
    assert program_class(quadratic_program(lower=[-np.inf] * 2)) == "unconstrained"
    assert program_class(quadratic_program(g=lambda z: z)) == "constrained"


def test_auto_picks_by_class_and_a_method_the_class_refuses_is_refused():
    from minilink.optimization.optimizer import Optimizer

    assert (
        Optimizer(quadratic_program(), z0=np.zeros(2), method="auto").method == "l-bfgs"
    )
    constrained = quadratic_program(g=lambda z: z)
    assert Optimizer(constrained, z0=np.zeros(2), method="auto").method == "slsqp"
    with pytest.raises(ValueError, match="constrained"):
        Optimizer(constrained, z0=np.zeros(2), method="gd")
    with pytest.raises(ValueError, match="Unknown optimizer method"):
        Optimizer(quadratic_program(), z0=np.zeros(2), method="newton")


@pytest.mark.parametrize(
    "method", ["gd", "l-bfgs", pytest.param("adam", marks=pytest.mark.jax)]
)
def test_each_method_reaches_the_minimum(method):
    from minilink.optimization.optimizer import Optimizer

    native = method in ("gd", "adam")
    numbers = {"max_iterations": 2000, "learning_rate": 0.1} if native else {}
    result = Optimizer(
        quadratic_program(), z0=np.zeros(2), method=method, **numbers
    ).solve()
    np.testing.assert_allclose(result.z, [1.0, -2.0], atol=1e-4)


def test_gradient_descent_is_projected_on_the_box():
    from minilink.optimization.optimizer import Optimizer

    program = quadratic_program(lower=[-np.inf, 0.0])
    result = Optimizer(program, z0=np.ones(2), method="gd", learning_rate=0.1).solve()
    np.testing.assert_allclose(result.z, [1.0, 0.0], atol=1e-6)
    assert result.stats["method"] == "gd"

    # The optimum on the face z₂ = 0: stationary on the box, though ∇J ≠ 0 there
    assert result.success and result.stats["nit"] < 1000


def test_gradient_descent_at_its_floating_point_fixed_point_is_a_success():
    from minilink.optimization.optimizer import Optimizer

    result = Optimizer(
        quadratic_program(),
        z0=np.zeros(2),
        method="gd",
        max_iterations=3000,
        learning_rate=0.1,
    ).solve()
    assert result.success and result.n_iterations == result.stats["nit"] < 3000
    np.testing.assert_allclose(result.z, [1.0, -2.0], atol=1e-12)


def test_gradient_descent_out_of_steps_is_not_a_success():
    from minilink.optimization.optimizer import Optimizer

    result = Optimizer(
        quadratic_program(),
        z0=np.zeros(2),
        method="gd",
        max_iterations=5,
        learning_rate=0.1,
    ).solve()
    assert not result.success
    np.testing.assert_allclose(
        result.stats["grad_norm"], np.linalg.norm(2.0 * (result.z - [1.0, -2.0]))
    )


def test_gradient_descent_steps_like_the_hand_loop():
    from minilink.optimization.optimizer import Optimizer

    target = np.array([1.0, -2.0])
    z = np.zeros(2)
    for _ in range(5):
        z = z - 0.1 * 2.0 * (z - target)

    result = Optimizer(
        quadratic_program(),
        z0=np.zeros(2),
        method="gd",
        max_iterations=5,
        learning_rate=0.1,
    ).solve()
    np.testing.assert_allclose(result.z, z, rtol=1e-12)


def test_a_first_order_method_needs_a_gradient():
    from minilink.optimization.mathematical_program import MathematicalProgram
    from minilink.optimization.optimizer import Optimizer

    program = MathematicalProgram(n_z=1, J=lambda z: z @ z)
    with pytest.raises(ValueError, match="gradient"):
        Optimizer(program, z0=np.ones(1), method="gd").solve()


def test_the_start_defaults_to_the_programs_own():
    from minilink.optimization.optimizer import Optimizer

    program = quadratic_program(z0=np.array([3.0, 3.0]))
    assert Optimizer(program).z0.tolist() == [3.0, 3.0]
    with pytest.raises(ValueError, match="z0"):
        Optimizer(quadratic_program())


def test_an_optimizer_returns_the_optimum_its_cost_and_its_record():
    from minilink.optimization import OptimizationResult
    from minilink.optimization.optimizer import Optimizer

    result = Optimizer(quadratic_program(), z0=np.zeros(2), method="l-bfgs").solve()

    # z*, J(z*), the verdict and the solver's own record
    assert isinstance(result, OptimizationResult)
    np.testing.assert_allclose(result.z, [1.0, -2.0], atol=1e-6)
    assert result.success and result.J == pytest.approx(0.0, abs=1e-10)
    assert isinstance(result.message, str) and isinstance(result.stats, dict)


def test_one_method_table_builds_every_solve_paths_adapter():
    from minilink.optimization.optimizer import make_optimizer_backend
    from minilink.optimization.optimizers.first_order import FirstOrderOptimizer
    from minilink.optimization.optimizers.scipy_minimize import ScipyMinimizeOptimizer

    slsqp = make_optimizer_backend("slsqp", options={"maxiter": 7})
    assert isinstance(slsqp, ScipyMinimizeOptimizer)
    assert slsqp.options == {
        "disp": False,
        "maxiter": 7,
    }  # the preset's, the caller's over it
    assert isinstance(make_optimizer_backend("adam"), FirstOrderOptimizer)

    with pytest.raises(ValueError, match="Unknown optimizer method"):
        make_optimizer_backend("newton")
    with pytest.raises(ValueError, match="name the method"):
        make_optimizer_backend("auto")


def test_the_method_table_gives_ipopt():
    pytest.importorskip("cyipopt")
    from minilink.optimization.optimizer import make_optimizer_backend
    from minilink.optimization.optimizers.ipopt import IpoptOptimizer

    assert isinstance(make_optimizer_backend("ipopt"), IpoptOptimizer)


@pytest.mark.parametrize(
    "backend", ["numpy", pytest.param("jax", marks=pytest.mark.jax)]
)
def test_one_program_with_parameters_solves_for_each_value(backend):
    from minilink.optimization.mathematical_program import MathematicalProgram

    traces = []

    # J(z; c) = ‖z − c‖², its minimum at c
    def J(z, params):
        traces.append(1)
        c = params["target"]["c"]
        return (z - c) @ (z - c)

    program = MathematicalProgram(
        n_z=2, J=J, backend=backend, params={"target": {"c": np.array([1.0, 2.0])}}
    )
    opt = Optimizer(program, z0=[0.0, 0.0], method="l-bfgs")

    np.testing.assert_allclose(opt.solve().z, [1.0, 2.0], atol=1e-6)
    moved = opt.solve(
        params=edited(opt.params, {"target": {"c": np.array([-3.0, 0.5])}})
    )
    np.testing.assert_allclose(moved.z, [-3.0, 0.5], atol=1e-6)
    n_traces = len(traces)  # the frozen form and the parametric one, each traced once
    again = opt.solve(
        params=edited(opt.params, {"target": {"c": np.array([0.5, -1.0])}})
    )
    np.testing.assert_allclose(again.z, [0.5, -1.0], atol=1e-6)
    np.testing.assert_allclose(
        opt.solve().z, [1.0, 2.0], atol=1e-6
    )  # the defaults again
    if backend == "jax":
        assert len(traces) == n_traces  # a new value never retraces

    # The one check at the boundary: an unknown path, a new shape
    with pytest.raises(ValueError, match="known entries are"):
        opt.solve(params=edited(opt.params, {"target": {"d": 1.0}}))
    with pytest.raises(ValueError, match="shape"):
        opt.solve(params=edited(opt.params, {"target": {"c": np.zeros(3)}}))


def test_a_program_without_parameters_refuses_values():
    from minilink.optimization.mathematical_program import MathematicalProgram

    program = MathematicalProgram(n_z=1, J=lambda z: z @ z)
    opt = Optimizer(program, z0=[1.0], method="l-bfgs")
    assert abs(opt.solve(params=opt.params).z[0]) < 1e-6
    with pytest.raises(ValueError, match="declares no parameters"):
        opt.solve(params={"c": 1.0})
    with pytest.raises(TypeError, match="must be a dict"):
        MathematicalProgram(n_z=1, J=lambda z, p: z @ z, params=[1.0])


def parametric_quadratic(backend):
    """``J(z; c, a) = ½ a ‖z − c‖² + ¼ ‖z‖⁴`` on a box: its minimizer a smooth function of ``c`` and ``a``."""
    from minilink.core.backends import array_module
    from minilink.optimization.mathematical_program import MathematicalProgram

    def J(z, params):
        xp = array_module(z)
        c = params["c"]
        a = params["a"]
        return 0.5 * a * xp.sum((z - c) ** 2) + 0.25 * xp.sum(z**2) ** 2

    return MathematicalProgram(
        n_z=2,
        J=J,
        backend=backend,
        lower=np.array([-3.0, -3.0]),
        upper=np.array([3.0, 3.0]),
        params={"c": np.array([1.0, -0.5]), "a": 2.0},
    )


@pytest.mark.jax
@pytest.mark.parametrize("method", ["gd", "adam"])
def test_a_fixed_count_solve_is_one_pure_scan_with_a_gradient(method):
    import jax
    import jax.numpy as jnp

    program = parametric_quadratic("jax")
    opt = Optimizer(
        program, z0=[0.0, 0.0], method=method, learning_rate=0.05, n_iterations=40
    )

    # Exactly K steps: the iterates of the step-system view end where the solve does
    result = opt.solve()
    assert result.stats["nit"] == 40 and result.success
    rollout = opt.as_step_system().compute_rollout(40)
    np.testing.assert_allclose(
        rollout.x[:2, -1], result.z, rtol=1e-12
    )  # z leads the state

    # d z_K / d c through the K steps, against a central difference
    def z_of(c):
        return opt.solve(params=edited(opt.params, {"c": c})).z

    c = jnp.asarray([1.0, -0.5])
    jacobian = np.asarray(jax.jacobian(z_of)(c))
    h = 1e-6
    for i in range(2):
        dc = np.zeros(2)
        dc[i] = h
        central = (np.asarray(z_of(c + dc)) - np.asarray(z_of(c - dc))) / (2 * h)
        np.testing.assert_allclose(jacobian[:, i], central, rtol=1e-5, atol=1e-8)

    # A batch of starts in one vmap, each the solve from its start
    starts = jnp.asarray([[0.0, 0.0], [1.0, 1.0], [-2.0, 0.5]])
    batch = jax.vmap(lambda z0: opt.solve(z0=z0).z)(starts)
    for z0, z in zip(starts, batch):
        np.testing.assert_allclose(z, opt.solve(z0=np.asarray(z0)).z, rtol=1e-12)


@pytest.mark.parametrize("method", ["gd", "adam"])
def test_a_fixed_count_solve_on_numpy_takes_the_same_steps(method):
    def grad(z, params):
        a = params["a"]
        return a * (z - params["c"]) + np.sum(z**2) * z

    program = parametric_quadratic("numpy")
    program = type(program)(**{**program.__dict__, "grad_J": grad})
    fixed = Optimizer(
        program,
        z0=[0.0, 0.0],
        method=method,
        max_iterations=25,
        learning_rate=0.05,
        n_iterations=25,
    )
    loop = Optimizer(
        program, z0=[0.0, 0.0], method=method, max_iterations=25, learning_rate=0.05
    )
    np.testing.assert_allclose(fixed.solve().z, loop.solve().z, rtol=1e-12)

    # A count is for the native methods, and a whole number
    with pytest.raises(ValueError, match="native methods"):
        Optimizer(program, z0=[0.0, 0.0], method="l-bfgs", n_iterations=10)
    with pytest.raises(ValueError, match="positive whole number"):
        Optimizer(program, z0=[0.0, 0.0], method=method, n_iterations=0)


@pytest.mark.jax
def test_adams_fixed_count_gradient_is_finite_at_a_zero_gradient_entry():
    import jax
    import jax.numpy as jnp

    from minilink.core.backends import array_module
    from minilink.optimization.mathematical_program import MathematicalProgram

    def J(z, params):
        xp = array_module(z)
        return xp.sum((z - params["c"]) ** 2)

    program = MathematicalProgram(
        n_z=2, J=J, backend="jax", params={"c": np.array([0.0, 2.0])}
    )
    for max_grad_norm in (None, 1.0):
        opt = Optimizer(
            program,
            z0=[0.0, 0.0],  # a list: the start is checked as on the host path
            method="adam",
            n_iterations=20,
            max_grad_norm=max_grad_norm,
        )
        jacobian = jax.jacobian(
            lambda c: opt.solve(params=edited(opt.params, {"c": c})).z
        )(jnp.asarray([0.0, 2.0]))
        assert np.all(np.isfinite(np.asarray(jacobian)))
    with pytest.raises(ValueError, match="shape"):
        opt.solve(z0=[0.0, 0.0, 0.0])


@pytest.mark.jax
def test_a_method_number_is_a_parameter_on_the_host_and_the_pure_route():
    """Adam's learning rate under ``params["method"]``: read by the host loop, and traced by the pure scan under ``jit``, ``vmap`` and ``grad``."""
    import jax
    import jax.numpy as jnp

    program = parametric_quadratic("jax")
    numbers = dict(method="adam", learning_rate=0.05, max_iterations=30, tol=0.0)
    host = Optimizer(program, z0=[0.0, 0.0], **numbers)
    pure = Optimizer(
        program, z0=[0.0, 0.0], method="adam", learning_rate=0.05, n_iterations=30
    )

    def at(optimizer, eta):
        return edited(optimizer.params, {"method": {"learning_rate": eta}})

    # The host route: the number in the tree is the number a fresh optimizer is built on
    moved = host.solve(params=at(host, 0.02)).z
    fresh = Optimizer(program, z0=[0.0, 0.0], **{**numbers, "learning_rate": 0.02})
    np.testing.assert_array_equal(moved, fresh.solve().z)
    np.testing.assert_allclose(pure.solve(params=at(pure, 0.02)).z, moved, rtol=1e-12)

    # The pure route: the number traced under jit, vmap and grad
    def z_of(eta):
        return pure.solve(params=at(pure, eta)).z

    np.testing.assert_allclose(jax.jit(z_of)(0.02), moved, rtol=1e-12)
    etas = jnp.asarray([0.01, 0.02, 0.05])
    for eta, z in zip(etas, jax.vmap(z_of)(etas)):
        np.testing.assert_allclose(z, z_of(float(eta)), rtol=1e-12)
    slope = np.asarray(jax.jacobian(z_of)(0.02))
    h = 1e-6
    central = (np.asarray(z_of(0.02 + h)) - np.asarray(z_of(0.02 - h))) / (2 * h)
    np.testing.assert_allclose(slope, central, rtol=1e-5, atol=1e-8)


class _RunningOnly(CostFunction):
    """A running cost that writes ``g`` only: ``h`` is the base's zero."""

    def g(self, x, u, t=0.0, params=None):
        return x @ x + u @ u


def test_a_running_cost_alone_charges_no_terminal_cost():
    cost = _RunningOnly()
    h = cost.h(np.array([1.0, 2.0]))
    assert isinstance(h, np.ndarray) and h.shape == () and h == 0.0
    assert cost.g(np.array([1.0, 2.0]), np.array([1.0])) == 6.0


def test_the_default_terminal_cost_traces_on_jax():
    jax = pytest.importorskip("jax")
    import jax.numpy as jnp

    cost = _RunningOnly()
    h = jax.jit(cost.h)(jnp.array([1.0, 2.0]))
    assert isinstance(h, jnp.ndarray) and float(h) == 0.0
    grad = jax.grad(lambda x: cost.g(x, jnp.zeros(1)) + cost.h(x))(jnp.ones(2))
    np.testing.assert_allclose(np.asarray(grad), [2.0, 2.0])


@pytest.mark.jax
@pytest.mark.slow
def test_the_slsqp_preset_lets_the_cartpole_swing_up_converge():
    """SLSQP's preset caps the iterations at 500: the swing-up needs more than SciPy's own 100."""
    from minilink import (
        CartPole,
        PlanningProblem,
        QuadraticCost,
        SingletonSet,
        TrajectoryOptimizationPlanner,
    )
    from minilink.optimization.optimizer import METHODS

    assert METHODS["slsqp"][1]["options"]["maxiter"] == 500

    plant = CartPole()
    plant.inputs["u"].lower[0] = -10.0
    plant.inputs["u"].upper[0] = 10.0
    x_goal = np.array([0.0, np.pi, 0.0, 0.0])
    cost = QuadraticCost.from_system(
        plant, Q=np.diag([1.0, 1.0, 0.0, 0.0]), R=np.diag([0.01]), x_bar=x_goal
    )
    problem = PlanningProblem(
        plant,
        x0=np.zeros(4),
        Xf=SingletonSet(x_goal),
        cost=cost,
        X=plant.state.box,
        U=plant.input_box,
        horizon=4.0,
    )
    record = (
        TrajectoryOptimizationPlanner(
            problem, n_steps=40, transcription="direct_collocation", backend="jax"
        )
        .solve()
        .record
    )

    assert record.success
    assert 100 < record.n_iterations <= 500


def exponential_fit(backend="numpy", params=None, **fields):
    """``y = a e^{−b t}`` sampled at ``a = 2000``, ``b = 0.5``: two decisions of very different sizes."""
    from minilink.core.backends import array_module
    from minilink.optimization import LeastSquaresProgram

    t = np.linspace(0.0, 4.0, 30)
    y = 2000.0 * np.exp(-0.5 * t)

    def residual(z, params=None):
        gain = 1.0 if params is None else params["gain"]
        return gain * z[0] * array_module(z).exp(-z[1] * t) - y

    return LeastSquaresProgram(
        n_z=2,
        residual=residual,
        backend=backend,
        params=params,
        z0=[100.0, 2.0],
        **fields,
    )


@pytest.mark.parametrize(
    "backend", ["numpy", pytest.param("jax", marks=pytest.mark.jax)]
)
def test_a_least_squares_program_is_solved_on_its_residual(backend):
    program = exponential_fit(backend)
    r = np.asarray(program.residual(program.z0))
    assert program.J(program.z0) == pytest.approx(0.5 * r @ r)

    optimizer = Optimizer(program)
    assert optimizer.method == "least-squares"
    result = optimizer.solve()
    np.testing.assert_allclose(result.z, [2000.0, 0.5], rtol=1e-6)
    assert result.success and result.J == pytest.approx(0.0, abs=1e-6)

    # The box, and the program's numbers rebound
    bounded = Optimizer(exponential_fit(backend, lower=[0.0, 0.6])).solve()
    assert bounded.z[1] == pytest.approx(0.6)
    parametric = Optimizer(exponential_fit(backend, params={"gain": 1.0}))
    halved = parametric.solve(params=edited(parametric.params, {"gain": 2.0}))
    np.testing.assert_allclose(halved.z, [1000.0, 0.5], rtol=1e-6)


def test_a_least_squares_program_is_a_mathematical_program():
    from minilink.optimization import LeastSquaresProgram

    A = np.array([[1.0, 0.0], [1.0, 1.0], [1.0, 2.0]])
    b = np.array([1.0, 3.0, 5.0])
    program = LeastSquaresProgram(
        n_z=2, residual=lambda z: A @ z - b, jac_residual=lambda z: A, z0=[0.0, 0.0]
    )
    for method in ("least-squares", "l-bfgs", "slsqp"):
        z = Optimizer(program, method=method).solve().z
        np.testing.assert_allclose(z, [1.0, 2.0], atol=1e-4)


def test_the_least_squares_method_needs_a_residual():
    from minilink.optimization import LeastSquaresProgram

    with pytest.raises(ValueError, match="does not take a unconstrained"):
        Optimizer(quadratic_program(), z0=np.zeros(2), method="least-squares")
    with pytest.raises(ValueError, match="needs its residual"):
        LeastSquaresProgram(n_z=2)
    with pytest.raises(NotImplementedError, match="callback"):
        Optimizer(exponential_fit()).solve(callback=lambda z, J, t: None)
