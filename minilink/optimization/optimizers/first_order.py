"""The first-order backend: gradient descent and Adam on a program, projected on its box."""

import numpy as np

from minilink.core.backends import array_module, require_jax
from minilink.optimization.evaluators.program_evaluator import (
    MathematicalProgramEvaluator,
)
from minilink.optimization.mathematical_program import OptimizationResult
from minilink.optimization.optimizers.optimizer_backend import (
    BackendIterateCallback,
    OptimizerBackend,
)

ALGORITHMS = ("gd", "adam")

###############################################################################
# Public API
###############################################################################


class FirstOrderOptimizer(OptimizerBackend):
    """
    Gradient descent or Adam on an unconstrained or box-bounded program.

    Each iteration reads ``J(z)`` and ``∇J(z)`` and steps, then projects on the
    box: ``z ← Π(z − η ∇J)`` for ``"gd"``, the bias-corrected moment step of
    :class:`Adam` for ``"adam"``. :meth:`solve` stops after ``max_iterations``
    steps, or when ``‖∇J‖ ≤ tol``; :meth:`run` takes exactly ``K`` steps, one
    ``lax.scan`` on JAX, pure and differentiable. Both run the method's
    pure law (:meth:`law`): ``init(z0) -> state`` and
    ``update(grad, state) -> state``, the gradient oracle beside it.

    Parameters
    ----------
    algorithm : {"gd", "adam"}
        The step rule.
    options : dict, optional
        ``learning_rate`` (η, default ``1e-2``), ``max_iterations`` (default
        1000), ``tol`` (default ``0``: run every step), and for Adam ``b1``, ``b2``,
        ``eps`` and ``max_grad_norm`` (a global gradient clip, ``None`` for none).
    """

    DEFAULTS = {
        "learning_rate": 1e-2,
        "max_iterations": 1000,
        "tol": 0.0,
        "b1": 0.9,
        "b2": 0.999,
        "eps": 1e-8,
        "max_grad_norm": None,
    }

    def __init__(self, algorithm="gd", options=None):
        require_algorithm(algorithm)
        self.algorithm = algorithm
        self.options = {**self.DEFAULTS, **(options or {})}

    @property
    def method_params(self) -> dict:
        """The law's numbers: ``{"learning_rate"}`` for gradient descent, and Adam's ``b1``, ``b2``, ``eps`` (and its clip when set)."""
        return self.law_of(None, None).params

    def numbers(self, method=None):
        """The law's numbers of a solve: its own, ``method``'s given ones over them."""
        if not method:
            return self.method_params

        return {**self.method_params, **method}

    def law(self, program_evaluator):
        """The method's pure law on the program's box: :class:`GradientDescentLaw` or :class:`AdamLaw`."""
        lower, upper = box_of(program_evaluator)

        return self.law_of(lower, upper)

    def solve(
        self,
        program_evaluator: MathematicalProgramEvaluator,
        z0: np.ndarray,
        *,
        callback: BackendIterateCallback | None = None,
        method=None,
    ) -> OptimizationResult:
        """Run the first-order loop from ``z0`` to its tolerance (``max_iterations`` its cap) on the law's numbers ``method`` (``None``: its own) and return a backend-neutral result."""
        require_gradient(program_evaluator)
        require_no_constraints(program_evaluator)
        opts = self.options

        max_iterations = int(opts["max_iterations"])
        tol = float(opts["tol"])
        lower, upper = box_of(program_evaluator)
        method = self.numbers(method)

        # The law, Adam's update compiled once per JAX program (not once per step,
        # nor once per solve); its numbers an argument
        law = self.law(program_evaluator)
        update = law.update
        if self.algorithm == "adam" and program_evaluator.backend == "jax":
            update = self.compiled(program_evaluator, ("update",), law.update)
        state = law.init(np.asarray(z0, dtype=float))

        z = state["z"]
        converged = False
        for k in range(max_iterations):
            # Stationary on the box: ‖z − Π(z − ∇J)‖ ≤ tol (‖∇J‖ inside the box)
            grad = program_evaluator.grad_J(z)
            grad_norm = projected_gradient_norm(z, grad, lower, upper)
            if grad_norm <= tol:
                converged = True
                break

            # z ← Π(z − η ∇J), or Π of Adam's step
            state = update(grad, state, method)
            z_next = np.asarray(state["z"], dtype=float)

            # Gradient descent at a fixed point in floating point: the step no longer
            # moves z (Adam's moments still evolve, so its step may move z again)
            if self.algorithm == "gd" and np.array_equal(z_next, z):
                converged = True
                break
            z = z_next

            if callback is not None:
                callback(z.copy())
        else:
            k = max_iterations
            grad = program_evaluator.grad_J(z)
            grad_norm = projected_gradient_norm(z, grad, lower, upper)

        J = program_evaluator.objective(z)
        message = (
            f"stationary (projected gradient {grad_norm:.3g})"
            if converged
            else f"{max_iterations} steps taken"
        )

        return OptimizationResult(
            z=z,
            success=bool(converged and np.isfinite(J)),
            J=float(J),
            message=message,
            stats={"nit": k, "grad_norm": grad_norm, "method": self.algorithm},
        )

    def run(self, program_evaluator, z0, params, iterations, method=None):
        """
        Exactly ``iterations`` steps of the law from ``z0`` on the tree ``params``: ``(z_K, J(z_K))``.

        ``method`` is the law's numbers (``None``: its own), an argument of the
        jitted run, so a new learning rate never recompiles.

        On a JAX program the steps are one ``lax.scan``, jitted once per
        program and numbers (a call from Python is one dispatch): pure, so the
        solve traces under ``jit``, ``vmap`` and ``grad``; on NumPy, a loop of
        the same steps. No tolerance, no early stop: the count is the contract.
        """
        require_gradient(program_evaluator)
        require_no_constraints(program_evaluator)
        K = int(iterations)
        on_jax = program_evaluator.backend == "jax"
        method = self.numbers(method)
        law = self.law(program_evaluator)
        gradient = program_evaluator.native_gradient

        def steps(z0, params, method):
            # z_{k+1} = S(z_k, ∇J(z_k; p); η, …), k = 0 … K − 1
            def body(state, _):
                grad = gradient(state["z"], params)
                return law.update(grad, state, method), None

            state = law.init(z0)
            if on_jax:
                state, _ = require_jax().lax.scan(body, state, None, length=K)
            else:
                for _ in range(K):
                    state, _ = body(state, None)

            z = state["z"]
            J = program_evaluator.native_objective(z, params)

            return z, J

        if on_jax:
            steps = self.compiled(program_evaluator, ("run", K), steps)

        return steps(z0, params, method)

    def compiled(self, program_evaluator, kind, function):
        """``function`` jitted once on ``program_evaluator``, keyed by ``kind`` and what this solver's law bakes in."""
        forms = program_evaluator.compiled_forms
        key = (*kind, *self.numbers_key(program_evaluator))
        if key not in forms:
            forms[key] = require_jax().jit(function)

        return forms[key]

    def law_of(self, lower, upper):
        """The law on the box ``[lower, upper]``, its numbers from the options."""
        opts = self.options
        eta = float(opts["learning_rate"])

        if self.algorithm == "gd":
            return GradientDescentLaw(eta, lower, upper)

        return AdamLaw(
            eta,
            lower,
            upper,
            b1=opts["b1"],
            b2=opts["b2"],
            eps=opts["eps"],
            max_grad_norm=opts["max_grad_norm"],
        )

    def numbers_key(self, program_evaluator):
        """What the law bakes in at trace time: the step rule, its structure (a clip or none) and the program's box."""
        lower, upper = box_of(program_evaluator)
        options = (self.options["max_grad_norm"] is None,)

        return (
            self.algorithm,
            options,
            np.asarray(lower).tobytes(),
            np.asarray(upper).tobytes(),
        )


class GradientDescentLaw:
    """Projected gradient descent as a pure law: ``z ← Π(z − η ∇J)`` on the array module of its input; ``params`` is ``{"learning_rate"}``."""

    def __init__(self, learning_rate, lower, upper):
        self.params = {"learning_rate": float(learning_rate)}
        self.lower = lower
        self.upper = upper

    def init(self, z0):
        """The state ``{"z": Π(z0)}``: the start projected on the box."""
        xp = array_module(z0)
        z = xp.clip(z0, self.lower, self.upper)

        return {"z": z}

    def update(self, grad, state, params=None):
        """One step: ``z ← Π(z − η ∇J)``."""
        params = self.params if params is None else params
        xp = array_module(grad, state["z"])

        eta = params["learning_rate"]
        lower = self.lower
        upper = self.upper
        z = state["z"]

        # z ← Π(z − η ∇J)
        z_next = xp.clip(z - eta * grad, lower, upper)

        return {"z": z_next}


class AdamLaw:
    """
    Projected Adam on a flat ``z`` as a pure law, on the array module of its input: :class:`Adam`'s step, then ``Π``.

    ``params`` is ``{"learning_rate", "b1", "b2", "eps"}``, and
    ``"max_grad_norm"`` when the gradient is clipped (the clip's presence is
    structure).
    """

    def __init__(
        self,
        learning_rate,
        lower,
        upper,
        b1=0.9,
        b2=0.999,
        eps=1e-8,
        max_grad_norm=None,
    ):
        # Parameters: the step size η, the moment decay rates β₁ and β₂, ε, and the
        # gradient's clip when there is one
        self.params = {
            "learning_rate": float(learning_rate),
            "b1": float(b1),
            "b2": float(b2),
            "eps": float(eps),
        }
        if max_grad_norm is not None:
            self.params["max_grad_norm"] = float(max_grad_norm)

        # The box the step is projected on
        self.lower = lower
        self.upper = upper

    def init(self, z0):
        """The state: ``z`` projected on the box, zero moments ``m`` and ``v``, the step count ``0``."""
        xp = array_module(z0)

        z = xp.clip(z0, self.lower, self.upper)
        moments = adam_init(z0)

        return {"z": z, **moments}

    def update(self, grad, state, params=None):
        """One step: :func:`adam_update` on ``z``, then ``Π``."""
        params = self.params if params is None else params
        xp = array_module(grad, state["z"])

        lower = self.lower
        upper = self.upper
        z = state["z"]
        moments = {key: state[key] for key in ("m", "v", "step")}

        # z ← Π(Adam's step from z)
        z_step, moments = adam_update(grad, moments, z, params)
        z_next = xp.clip(z_step, lower, upper)

        return {"z": z_next, **moments}


class Adam:
    """
    Adam on a pytree of weights (``eps`` as in the common PPO configs).

    Any object exposing Optax-style ``init(params)`` and
    ``update(grads, state, params)`` can replace it.
    """

    def __init__(
        self, learning_rate=3e-4, b1=0.9, b2=0.999, eps=1e-5, max_grad_norm=0.5
    ):
        # Hyperparameters: the step size η, the moment decay rates β₁ and β₂, and ε
        self.learning_rate = float(learning_rate)
        self.b1 = float(b1)
        self.b2 = float(b2)
        self.eps = float(eps)

        # Gradient clip: the largest global norm, or None for none
        self.max_grad_norm = None if max_grad_norm is None else float(max_grad_norm)

    @property
    def method_params(self) -> dict:
        """The step's numbers, by name: ``learning_rate``, ``b1``, ``b2``, ``eps`` (and the clip when set)."""
        numbers = {
            "learning_rate": self.learning_rate,
            "b1": self.b1,
            "b2": self.b2,
            "eps": self.eps,
        }
        if self.max_grad_norm is not None:
            numbers["max_grad_norm"] = self.max_grad_norm

        return numbers

    def init(self, params):
        """Zero moment estimates and a step counter."""
        return adam_init(params)

    def update(self, grads, state, params):
        """Return ``(new_params, new_state)`` after one clipped Adam step."""
        return adam_update(grads, state, params, self.method_params)


def adam_init(weights):
    """Adam's state for a pytree of weights (a NumPy array its own leaf): zero moments ``m`` and ``v`` in their shape, the step count ``0``."""
    xp = array_module(*tree_leaves(weights))

    # m = v = 0 in the shape of the weights, at step k = 0
    zeros = tree_map(lambda w: w * 0.0, weights)
    step = xp.asarray(0)

    return {"m": zeros, "v": zeros, "step": step}


def adam_update(grads, state, weights, numbers):
    """
    One Adam step on a pytree of weights (a NumPy array its own leaf): ``(weights, state)``.

    ``numbers`` holds the step size ``learning_rate`` (η), the moment decay
    rates ``b1`` and ``b2`` (β₁, β₂) and ``eps`` (ε), and ``max_grad_norm``
    when the gradient is clipped to one global norm (the clip's presence is
    structure). The program's :class:`AdamLaw` and the learners'
    :class:`Adam` both step with it.
    """
    xp = array_module(*tree_leaves(weights))

    eta = numbers["learning_rate"]
    b1 = numbers["b1"]
    b2 = numbers["b2"]
    eps = numbers["eps"]

    # The gradients clipped to one global norm, then the step count k advanced
    if "max_grad_norm" in numbers:
        grads = clip_by_global_norm(grads, numbers["max_grad_norm"])
    step = state["step"] + 1

    # Moment estimates: m = β₁ m + (1 − β₁) g,  v = β₂ v + (1 − β₂) g²
    m = tree_map(lambda m, g: b1 * m + (1 - b1) * g, state["m"], grads)
    v = tree_map(lambda v, g: b2 * v + (1 - b2) * g * g, state["v"], grads)

    # Bias-corrected step: w = w − η_k m / (√v + ε), η_k = η √(1 − β₂ᵏ) / (1 − β₁ᵏ)
    eta_k = eta * (1 - b2**step) ** 0.5 / (1 - b1**step)
    weights = tree_map(
        lambda w, m, v: w - eta_k * m / (safe_root(v, xp) + eps), weights, m, v
    )

    state = {"m": m, "v": v, "step": step}

    return weights, state


def clip_by_global_norm(grads, max_norm):
    """Scale a gradient pytree (a NumPy array its own leaf) so its global L2 norm is at most ``max_norm``."""
    leaves = tree_leaves(grads)
    xp = array_module(*leaves)

    # The global norm ‖g‖ = √(Σ g²) over every leaf
    norm = safe_root(sum(xp.sum(g**2) for g in leaves), xp)

    # One common scale, min(1, max_norm / (‖g‖ + 10⁻⁶)), on every leaf
    scale = xp.minimum(1.0, max_norm / (norm + 1e-6))
    clipped = tree_map(lambda g: g * scale, grads)

    return clipped


###############################################################################
# Internal machinery
###############################################################################


def safe_root(v, xp):
    """``√v`` with a finite derivative at ``v = 0`` (zero there): the same value, so ``grad`` through a step is never ``nan``."""
    positive = v > 0

    # √v where v > 0, 0 elsewhere, the root never taken at 0
    root = xp.where(positive, xp.where(positive, v, 1.0) ** 0.5, 0.0)

    return root


def tree_map(function, tree, *rest):
    """``function`` on every leaf of ``tree`` and the matching leaves of ``rest``: a NumPy array is its own leaf (no JAX needed), any other tree is mapped by JAX."""
    if isinstance(tree, np.ndarray):
        return function(tree, *rest)

    return require_jax().tree_util.tree_map(function, tree, *rest)


def tree_leaves(tree):
    """The leaves of ``tree``: a NumPy array is its own one leaf, any other tree's leaves are JAX's."""
    if isinstance(tree, np.ndarray):
        return [tree]

    return require_jax().tree_util.tree_leaves(tree)


def require_algorithm(algorithm):
    """Refuse a step rule the backend does not have."""
    if algorithm not in ALGORITHMS:
        raise ValueError(f"algorithm must be one of {ALGORITHMS}, got {algorithm!r}")


def require_gradient(program_evaluator):
    """Refuse a program without a gradient: a first-order step needs one."""
    if not program_evaluator.has_gradient:
        raise ValueError(
            "a first-order method needs the objective's gradient: give the program "
            "grad_J, or compile it on JAX (backend='jax')"
        )


def require_no_constraints(program_evaluator):
    """Refuse a program with constraint rows: the first-order step only projects on the box."""
    if program_evaluator.n_g or program_evaluator.n_h:
        raise ValueError(
            "gd and adam take an unconstrained or box-bounded program; this one has "
            "constraint rows (use 'slsqp', 'trust-constr' or 'ipopt')"
        )


def projected_gradient_norm(z, grad, lower, upper):
    """The stationarity measure on the box, ``‖z − Π(z − ∇J)‖``: ``‖∇J‖`` inside it."""
    return float(np.linalg.norm(z - np.clip(z - grad, lower, upper)))


def box_of(program_evaluator):
    """The box of ``z``, open sides at ∓∞."""
    n_z = program_evaluator.n_z
    program = program_evaluator.program

    lower = np.full(n_z, -np.inf) if program.lower is None else program.lower
    upper = np.full(n_z, np.inf) if program.upper is None else program.upper

    return lower, upper
