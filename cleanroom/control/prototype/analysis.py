"""Linear analysis: equilibria, structure, and the SISO channel in s (poles, zeros, Bode, margins, root locus, step)."""

import numpy as np
import scipy.linalg
import scipy.optimize

from minilink.blocks.transfer_function import TransferFunction

from .linearization import command_model, linearize, point_of

RANK_TOL = 1e-9
CANCEL_TOL = 1e-6


###############################################################################
# Public API
###############################################################################


def find_equilibrium(sys, x_guess, u_bar=None, *, t=0.0, params=None, tol=1e-9):
    """The state ``x̄`` with ``f(x̄, ū) = 0``, from a guess."""
    _, u_bar = point_of(sys, x_guess, u_bar)
    evaluator = sys.compile()

    # f(x, ū) = 0
    solution = scipy.optimize.root(lambda x: evaluator.f(x, u_bar, t, params), x_guess)
    x_bar = solution.x

    residual = np.max(np.abs(evaluator.f(x_bar, u_bar, t, params)))
    if residual > tol:
        raise ValueError(
            f"No equilibrium near the guess: |f(x, ū)| = {residual:.3g} > tol = {tol}."
        )

    return x_bar


def controllability(sys, x_bar=None, u_bar=None, *, tol=RANK_TOL):
    """The controllability matrix ``𝒞 = [B, AB, …, Aⁿ⁻¹B]`` from the command input, and its rank."""
    lin = command_model(sys, x_bar, u_bar)
    A = lin.A()
    B = lin.B()
    n = A.shape[0]

    # 𝒞 = [B, AB, …, Aⁿ⁻¹B]
    ctrb = np.hstack([np.linalg.matrix_power(A, k) @ B for k in range(n)])

    # The rank: the singular values σᵢ > tol σ₁
    sigma = np.linalg.svd(ctrb, compute_uv=False)
    rank = int(np.sum(sigma > tol * sigma.max(initial=0.0)))

    return ctrb, rank


def observability(sys, x_bar=None, u_bar=None, *, tol=RANK_TOL):
    """The observability matrix ``𝒪 = [C; CA; …; CAⁿ⁻¹]`` and its rank."""
    lin = linearize(sys, x_bar, u_bar)
    A = lin.A()
    C = lin.C()
    n = A.shape[0]

    # 𝒪 = [C; CA; …; CAⁿ⁻¹]
    obsv = np.vstack([C @ np.linalg.matrix_power(A, k) for k in range(n)])

    sigma = np.linalg.svd(obsv, compute_uv=False)
    rank = int(np.sum(sigma > tol * sigma.max(initial=0.0)))

    return obsv, rank


def pzmap(sys, x_bar=None, u_bar=None, *, of=None, wrt=None):
    """The zeros, the poles and the gain of one channel, ``G(s) = k ∏(s − zᵢ) / ∏(s − pᵢ)``, cancelled pairs removed."""
    A, b, c, d = channel(sys, x_bar, u_bar, of, wrt)
    n = A.shape[0]

    # The poles: eig(A)
    poles = np.linalg.eigvals(A)

    # The zeros: the finite generalized eigenvalues of the Rosenbrock pencil
    # [[A, b], [c, d]] − s [[I, 0], [0, 0]]
    M = np.block([[A, b], [c, d]])
    N = scipy.linalg.block_diag(np.eye(n), 0.0)
    pencil = scipy.linalg.eigvals(M, N)
    zeros = pencil[np.isfinite(pencil) & (np.abs(pencil) < 1e12)]

    # The gain: the first nonzero Markov parameter, d, c b, c A b, …
    markov = [d[0, 0]] + [
        (c @ np.linalg.matrix_power(A, k) @ b)[0, 0] for k in range(n)
    ]
    gain = next((value for value in markov if abs(value) > 1e-12), 0.0)

    zeros, poles = cancelled(zeros, poles)

    return zeros, poles, gain


def transfer_function(sys, x_bar=None, u_bar=None, *, of=None, wrt=None):
    """One channel as a ``TransferFunction`` block: ``G(s) = c (sI − A)⁻¹ b + d`` in its zero-pole-gain form."""
    zeros, poles, gain = pzmap(sys, x_bar, u_bar, of=of, wrt=wrt)

    # num(s) = k ∏(s − zᵢ), den(s) = ∏(s − pᵢ)
    numerator = gain * np.atleast_1d(np.real(np.poly(zeros)))
    denominator = np.real(np.poly(poles))

    return TransferFunction(numerator, denominator)


def frequency_response(sys, x_bar=None, u_bar=None, *, of=None, wrt=None, w=None):
    """``G(jω) = c (jωI − A)⁻¹ b + d`` on the frequencies ``w`` [rad/s]."""
    A, b, c, d = channel(sys, x_bar, u_bar, of, wrt)
    w = frequency_grid(A) if w is None else np.atleast_1d(np.asarray(w, dtype=float))
    n = A.shape[0]

    # G(jω) = c (jωI − A)⁻¹ b + d, one batched solve over ω
    jwI_minus_A = 1j * w[:, None, None] * np.eye(n) - A
    G = (c @ np.linalg.solve(jwI_minus_A, b))[:, 0, 0] + d[0, 0]

    return w, G


def bode(sys, x_bar=None, u_bar=None, *, of=None, wrt=None, w=None):
    """The magnitude ``20 log₁₀ |G(jω)|`` [dB] and the unwrapped phase ``∠G(jω)`` [deg]."""
    w, G = frequency_response(sys, x_bar, u_bar, of=of, wrt=wrt, w=w)

    magnitude_db = 20.0 * np.log10(np.abs(G))
    phase_deg = np.degrees(np.unwrap(np.angle(G)))

    return w, magnitude_db, phase_deg


def margins(sys, x_bar=None, u_bar=None, *, of=None, wrt=None, n_samples=2000):
    """The gain margin (a ratio), the phase margin [deg] and their frequencies ``(gm, pm, w_pc, w_gc)``.

    The crossings ``|L(jω)| = 1`` and ``∠L(jω) = −180°`` are bracketed on a grid and
    refined to the root; a crossing that does not exist gives ``inf`` and ``nan``.
    """
    A, b, c, d = channel(sys, x_bar, u_bar, of, wrt)

    def L(w):
        return (c @ np.linalg.solve(1j * w * np.eye(A.shape[0]) - A, b))[0, 0] + d[0, 0]

    w = frequency_grid(A, n_samples)
    G = np.array([L(wk) for wk in w])

    # The gain crossover: |L(jω_gc)| = 1, pm = 180° + ∠L(jω_gc) in (−180°, 180°]
    gain_crossings = refined(lambda wk: np.log(np.abs(L(wk))), w, np.log(np.abs(G)))
    pm_all = [np.degrees(np.angle(-L(wk))) for wk in gain_crossings]

    # The phase crossover: ∠L(jω_pc) = −180°, L real and negative; gm = 1 / |L(jω_pc)|
    phase_crossings = [
        wk for wk in refined(lambda wk: L(wk).imag, w, G.imag) if L(wk).real < 0
    ]
    gm_all = [1.0 / np.abs(L(wk)) for wk in phase_crossings]

    pm, w_gc = least(pm_all, gain_crossings, key=abs)
    gm, w_pc = least(gm_all, phase_crossings, key=lambda g: abs(np.log(g)))

    return gm, pm, w_pc, w_gc


def root_locus(sys, x_bar=None, u_bar=None, *, of=None, wrt=None, gains=None):
    """The closed-loop poles of ``u = −k y`` for each gain: ``eig(A − k b (1 + k d)⁻¹ c)``."""
    A, b, c, d = channel(sys, x_bar, u_bar, of, wrt)
    gains = default_gains() if gains is None else np.asarray(gains, dtype=float)

    roots = []
    for k in gains:
        # A_cl = A − k b (1 + k d)⁻¹ c
        A_cl = A - k * b @ c / (1.0 + k * d[0, 0])
        roots.append(continued(np.linalg.eigvals(A_cl), roots[-1] if roots else None))

    return gains, np.array(roots)


def step_response(
    sys, x_bar=None, u_bar=None, *, of=None, wrt=None, tf=None, n_samples=500
):
    """The response ``y(t)`` to a unit step on the input, from rest: ``[x(t); 1] = exp([[A, b], [0, 0]] t) [0; 1]``."""
    A, b, c, d = channel(sys, x_bar, u_bar, of, wrt)
    n = A.shape[0]
    tf = settling_horizon(A) if tf is None else tf
    t = np.linspace(0.0, tf, n_samples)

    # The augmented matrix of ẋ = A x + b · 1
    M = scipy.linalg.block_diag(A, 0.0)
    M[:n, n:] = b

    # x(t) from the exponential, then y = c x + d
    x = np.array([scipy.linalg.expm(M * tk)[:n, n] for tk in t])
    y = x @ c[0] + d[0, 0]

    return t, y


def step_info(t, y):
    """The step's textbook numbers: steady state, overshoot [%], rise time 10–90 % [s], settling time 2 % [s]."""
    y_ss = y[-1]

    overshoot = (
        max(0.0, (np.max(y) - y_ss) / abs(y_ss) * 100.0) if y_ss != 0 else np.nan
    )
    t_10 = t[np.argmax(y >= 0.1 * y_ss)]
    t_90 = t[np.argmax(y >= 0.9 * y_ss)]
    outside = np.nonzero(np.abs(y - y_ss) > 0.02 * abs(y_ss))[0]
    t_settle = t[outside[-1] + 1] if outside.size and outside[-1] + 1 < t.size else t[0]

    return {
        "steady_state": y_ss,
        "overshoot": overshoot,
        "rise_time": t_90 - t_10,
        "settling_time": t_settle,
    }


###############################################################################
# Internal machinery
###############################################################################


def channel(sys, x_bar, u_bar, of, wrt):
    """The one-input one-output ``(A, b, c, d)`` the SISO verbs read: ``of=(port, i)``, ``wrt=(port, j)``."""
    lin = linearize(sys, x_bar, u_bar)
    A = lin.A()
    B = lin.B()
    C = lin.C()
    D = lin.D()

    j = component_index(sys.inputs, wrt, B.shape[1])
    i = component_index(sys.outputs, of, C.shape[0], first="y")

    return A, B[:, [j]], C[[i], :], D[[i]][:, [j]]


def component_index(ports, choice, size, first=None):
    """The flat index of ``(port, i)`` among the ports stacked in order (the first by default)."""
    if choice is None:
        return 0
    port_id, k = choice
    if first == "y":
        return k
    start = 0
    for name, port in ports.items():
        if name == port_id:
            return start + k
        start += port.dim
    return k


def cancelled(zeros, poles, tol=CANCEL_TOL):
    """The zeros and poles with each pole-zero pair closer than ``tol max(1, |p|)`` removed."""
    zeros = list(zeros)
    kept_poles = []
    for p in poles:
        distance = [abs(p - z) for z in zeros]
        if distance and min(distance) <= tol * max(1.0, abs(p)):
            zeros.pop(int(np.argmin(distance)))
        else:
            kept_poles.append(p)
    return np.array(zeros, dtype=complex), np.array(kept_poles, dtype=complex)


def frequency_grid(A, n_samples=200):
    """A log grid two decades past the slowest and the fastest pole."""
    corners = np.abs(np.linalg.eigvals(A))
    corners = corners[corners > 1e-8]
    low = np.floor(np.log10(corners.min())) - 2 if corners.size else -2
    high = np.ceil(np.log10(corners.max())) + 2 if corners.size else 2
    return np.logspace(low, high, n_samples)


def refined(g, w, values):
    """The frequencies where ``g`` changes sign between grid points, refined by ``brentq``."""
    roots = []
    for k in range(len(w) - 1):
        if np.sign(values[k]) == np.sign(values[k + 1]) or values[k] == 0:
            continue
        roots.append(scipy.optimize.brentq(g, w[k], w[k + 1], xtol=1e-14))
    return roots


def least(values, frequencies, key):
    """The margin closest to instability and its frequency, ``(inf, nan)`` when there is none."""
    if not values:
        return np.inf, np.nan
    k = int(np.argmin([key(v) for v in values]))
    return values[k], frequencies[k]


def default_gains():
    """Zero, then a log sweep wide enough to reach the asymptotes."""
    return np.concatenate([[0.0], np.logspace(-3, 3, 400)])


def continued(roots, previous):
    """The roots ordered to continue each branch of the row before (nearest pairing)."""
    if previous is None:
        return np.sort_complex(roots)
    cost = np.abs(previous[:, None] - roots[None, :])
    _, order = scipy.optimize.linear_sum_assignment(cost)
    return roots[order]


def settling_horizon(A):
    """Seven time constants of the slowest stable mode."""
    rates = -np.real(np.linalg.eigvals(A))
    rates = rates[rates > 1e-6]
    return 7.0 / rates.min() if rates.size else 10.0
