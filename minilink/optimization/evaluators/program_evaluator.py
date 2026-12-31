"""The compiled program: a mathematical program bound to its NumPy or JAX evaluation, the solver-facing side."""

import numpy as np
from scipy.sparse import coo_array

from minilink.core.backends import (
    BACKEND_JAX,
    BACKEND_NUMPY,
    ensure_jax_x64,
    require_jax,
    require_jax_numpy,
)
from minilink.core.params import canonical_tree, merge_known, tree_digest
from minilink.optimization.evaluators.sparsity import (
    compressed_jacobian,
    patterns_of,
)
from minilink.optimization.mathematical_program import (
    LeastSquaresProgram,
    MathematicalProgram,
)

###############################################################################
# Public API
###############################################################################


class MathematicalProgramEvaluator:
    """
    The compiled program: a :class:`~minilink.optimization.mathematical_program.MathematicalProgram` on one backend, as the solvers call it.

    It owns validation, scalar conversion, residual flattening and derivative
    availability; :meth:`objective`, :meth:`grad_J`, :meth:`jac_h`, … give
    Python ``float`` and flat NumPy arrays, the SciPy and Ipopt bridge.

    - **NumPy:** the program's functions as given, with the derivatives it
      supplies (no finite differences).
    - **JAX:** ``J``, ``h`` and ``g`` JIT-compiled, ``∇J`` and the constraint
      Jacobians by autodiff when not supplied, the second derivatives (``∇²J``,
      and those of the constraints weighted by their multipliers) only with
      ``use_hessian=True``. Each function has two compiled forms: the
      frozen one, the defaults constants of the trace (the faster run of one
      fixed program, an offline solve), used while the defaults are bound; the
      parametric one, ``(z, params)`` with the bound tree a traced argument,
      used after a :meth:`bind` of values, so a new value never recompiles. The
      derivatives are with respect to ``z``.

    With ``sparse=True`` and a program that declares its ``sparsity``, the constraint
    Jacobians and the Hessians are SciPy sparse arrays of the declared places, computed
    without the others; the arrays are full in every other case.

    One body serves a program with parameters and one without: the
    evaluator holds the bound tree :attr:`params` (the program's defaults
    until :meth:`bind`), every call reads it, and the solver sees a function
    of ``z`` alone. A program without parameters binds the empty tree.
    """

    def __init__(
        self,
        program: MathematicalProgram,
        backend: str = BACKEND_NUMPY,
        sample_z=None,
        *,
        use_hessian: bool = False,
        sparse: bool = False,
        verbose: bool = False,
    ):
        # The backend; JAX an optional dependency, its float64 policy
        # applied at every construction, not only at the first import
        self.backend = backend
        if backend == BACKEND_JAX:
            self.jax, self.jnp = jax_modules()

        # The program and its size
        self.program = program
        self.n_z = int(program.n_z)
        self.n_r = 0  # The residual's, of a least-squares program

        # The sample point, the origin unless given
        self.sample_z = decision_vector(
            np.zeros(self.n_z) if sample_z is None else sample_z, self.n_z
        )

        # The bound parameters: the program's defaults (on JAX in strong types, so the
        # warm-up and every bind share one trace), the empty tree for none
        self.params = self.merged(None)
        self.frozen = True

        # The forms a solver compiles on this program once, by the solver's numbers
        self.compiled_forms = {}

        # The functions of (z, params): J, h and g flattened, and the derivatives the
        # backend has (the program's own, else on JAX by autodiff)
        array_module = np if backend == BACKEND_NUMPY else self.jnp
        self.raw_forms = raw_forms_of(program, array_module, backend, use_hessian)

        # NumPy: the functions as they are, each evaluated once at the sample to check
        # its shape
        if backend == BACKEND_NUMPY:
            self.parametric = self.raw_forms
            self.n_h = int(np.asarray(self.h(self.sample_z)).size)
            self.n_g = int(np.asarray(self.g(self.sample_z)).size)
            if self.has_residual:
                self.n_r = int(np.asarray(self.form("r")(self.sample_z)).size)
            self.patterns = self.declared_patterns(sparse)
            self.raw_forms.update(sparse_forms_of(self))
            self.check_derivative_shapes(self.sample_z)
            return

        # JAX: each function traced at the sample, then compiled with the tree an
        # argument
        jax = self.jax
        z_sample = self.jnp.asarray(self.sample_z)
        self.require_traceable(z_sample)
        if verbose:
            print("[compile] Warm-starting JAX mathematical-program evaluator.")

        # The constraint sizes and every derivative's shape, traced at the sample and
        # never compiled: the consumer compiles the form it uses (warm, warm_parametric,
        # else the first call)
        h_raw = self.raw_forms["h"]
        g_raw = self.raw_forms["g"]
        self.n_h = int(np.prod(jax.eval_shape(h_raw, z_sample, self.params).shape))
        self.n_g = int(np.prod(jax.eval_shape(g_raw, z_sample, self.params).shape))
        if self.has_residual:
            r_raw = self.raw_forms["r"]
            self.n_r = int(np.prod(jax.eval_shape(r_raw, z_sample, self.params).shape))
        self.patterns = self.declared_patterns(sparse)
        self.raw_forms.update(sparse_forms_of(self))
        self.check_traced_shapes(z_sample)

        self.parametric = {name: jax.jit(raw) for name, raw in self.raw_forms.items()}

        # The frozen forms, each compiled on first use at the compiled defaults
        self.frozen_forms = {}
        self.default_tree = self.params
        self.default_digest = tree_digest(self.params)

    @property
    def has_gradient(self) -> bool:
        """True when :meth:`grad_J` can be called."""
        return "grad_J" in self.raw_forms

    @property
    def has_hessian(self) -> bool:
        """True when :meth:`hess_J` can be called."""
        return "hess_J" in self.raw_forms

    @property
    def has_constraint_hessians(self) -> bool:
        """True when :meth:`hess_h` and :meth:`hess_g` can be called for the constraints the program has."""
        return (self.n_h == 0 or "hess_h" in self.raw_forms) and (
            self.n_g == 0 or "hess_g" in self.raw_forms
        )

    @property
    def has_jacobian_h(self) -> bool:
        """True when :meth:`jac_h` can be evaluated.

        Note this means "callable", not "analytic derivatives exist": with no
        equality constraints the empty ``(0, n_z)`` Jacobian is always
        available.
        """
        return self.n_h == 0 or "jac_h" in self.raw_forms

    @property
    def has_jacobian_g(self) -> bool:
        """True when :meth:`jac_g` can be evaluated (see :attr:`has_jacobian_h`)."""
        return self.n_g == 0 or "jac_g" in self.raw_forms

    @property
    def has_residual(self) -> bool:
        """True on a least-squares program: :meth:`residual` can be called."""
        return "r" in self.raw_forms

    @property
    def has_jacobian_residual(self) -> bool:
        """True when :meth:`jac_residual` can be called."""
        return "jac_r" in self.raw_forms

    @property
    def box(self):
        """The box of ``z``, ``(lower, upper)``, open sides at ∓∞."""
        lower = self.program.lower
        upper = self.program.upper

        lower = np.full(self.n_z, -np.inf) if lower is None else lower
        upper = np.full(self.n_z, np.inf) if upper is None else upper

        return lower, upper

    def bind(self, params=None) -> None:
        """
        Bind the parameter values of the next calls: the program's defaults with ``params`` merged over them.

        ``None`` (or ``{}``) binds the defaults. The merge is the one at the
        boundary: a path the program does not declare raises naming the known
        ones, and a leaf of a new shape raises; a program without parameters
        refuses any. On JAX the form of the next calls is decided here, once:
        frozen while the bound tree is the compiled defaults.
        """
        self.params = self.merged(params)
        self.frozen = not params
        if self.backend == BACKEND_JAX:
            self.frozen = (
                self.frozen and tree_digest(self.params) == self.default_digest
            )

    def merged(self, params=None):
        """The program's defaults with ``params`` merged over them, on the evaluator's backend: :meth:`bind`'s tree, bound to nothing (pure, so it traces)."""
        defaults = self.program.params
        if params:
            require_declared_params(defaults)
            tree = merge_known(defaults, params)
        else:
            tree = defaults or {}

        # NumPy reads the defaults as given: nothing is traced, and a leaf stays the
        # number its program holds (a Python float is the fastest scalar)
        if not params and self.backend == BACKEND_NUMPY:
            return tree

        # Each leaf in its default's dtype and shape: one trace for every value
        return self.native_tree(canonical_tree(tree, defaults))

    # The program's functions at the bound tree, on a checked decision vector

    def J(self, z):
        """Return backend-native objective scalar expression ``J(z)``."""
        return self.form("J")(self.vector(z))

    def h(self, z):
        """Return backend-native equality residual array ``h(z)``."""
        return self.form("h")(self.vector(z))

    def g(self, z):
        """Return backend-native inequality margin array ``g(z)``."""
        return self.form("g")(self.vector(z))

    # The oracle of a solve on a given tree, on the backend's arrays, no conversion:
    # the oracle of a traced solve

    def native_objective(self, z, params):
        """``J(z; params)`` on the backend's arrays, no conversion."""
        return self.parametric["J"](z, params)

    def native_gradient(self, z, params):
        """``∇J(z; params)`` on the backend's arrays, no conversion."""
        require_form(self, "grad_J")
        return self.parametric["grad_J"](z, params)

    # The SciPy/Ipopt bridge: Python floats and flat NumPy arrays

    def objective(self, z) -> float:
        """Return ``J(z)`` as a Python ``float`` for optimizer backends."""
        return self.as_scalar(self.J(z), "objective")

    def equality_residual(self, z) -> np.ndarray:
        """Return ``h(z)`` as a flat NumPy residual vector."""
        return self.as_vector(self.h(z), self.n_h, "equality residual")

    def inequality_margin(self, z) -> np.ndarray:
        """Return ``g(z)`` as a flat NumPy nonnegative margin vector."""
        return self.as_vector(self.g(z), self.n_g, "inequality margin")

    def residual(self, z) -> np.ndarray:
        """Return the least-squares residual ``r(z)`` as a flat NumPy vector."""
        require_form(self, "r")
        return self.as_vector(self.form("r")(self.vector(z)), self.n_r, "residual")

    def constraint_violations(self, z) -> tuple[float, float | None, float]:
        """Constraint-violation summary of a solution ``z``.

        Returns
        -------
        eq_inf : float
            Max absolute equality residual (0.0 when there are no equalities).
        min_ineq : float or None
            Smallest inequality margin (negative = violated); ``None`` when
            there are no inequality constraints.
        bound_inf : float
            Max box-bound violation (0.0 when within bounds or unbounded).
        """
        n_h = self.n_h
        n_g = self.n_g
        lower = self.program.lower
        upper = self.program.upper

        # ‖h(z)‖∞, the largest equality residual
        eq_inf = 0.0
        if n_h:
            eq_inf = float(np.max(np.abs(self.equality_residual(z))))

        # minᵢ gᵢ(z), the smallest inequality margin
        min_ineq: float | None = None
        if n_g:
            min_ineq = float(np.min(self.inequality_margin(z)))

        # The largest bound violation, max(lower − z, z − upper, 0) over the entries
        bound_inf = 0.0
        if lower is not None:
            bound_inf = max(bound_inf, float(np.max(np.maximum(lower - z, 0.0))))
        if upper is not None:
            bound_inf = max(bound_inf, float(np.max(np.maximum(z - upper, 0.0))))

        return eq_inf, min_ineq, bound_inf

    # The derivatives, as NumPy arrays (SciPy sparse arrays with sparse=True on a program
    # that declares its sparsity); one the backend lacks raises

    def grad_J(self, z) -> np.ndarray:
        """Return objective gradient ``dJ/dz`` or raise if unavailable."""
        require_form(self, "grad_J")
        value = self.form("grad_J")(self.vector(z))
        return self.as_vector(value, self.n_z, "objective gradient")

    def hess_J(self, z) -> np.ndarray:
        """Return objective Hessian ``d2J/dz2`` or raise if unavailable."""
        require_form(self, "hess_J")
        value = self.form("hess_J")(self.vector(z))
        return self.as_matrix(value, (self.n_z, self.n_z), "hess_J")

    def hess_h(self, z, lam) -> np.ndarray:
        """Return ``Σᵢ λᵢ ∇²hᵢ(z)``, the equalities' part of the Lagrangian's Hessian at the multipliers ``lam``."""
        require_form(self, "hess_h")
        value = self.form("hess_h")(self.vector(z), lam)
        return self.as_matrix(value, (self.n_z, self.n_z), "hess_h")

    def hess_g(self, z, lam) -> np.ndarray:
        """Return ``Σᵢ λᵢ ∇²gᵢ(z)``, the inequalities' part of the Lagrangian's Hessian at the multipliers ``lam``."""
        require_form(self, "hess_g")
        value = self.form("hess_g")(self.vector(z), lam)
        return self.as_matrix(value, (self.n_z, self.n_z), "hess_g")

    def jac_h(self, z) -> np.ndarray:
        """Return equality Jacobian ``dh/dz``."""
        # With no equalities the Jacobian is the empty (0, n_z) matrix
        if self.n_h == 0:
            return np.zeros((0, self.n_z), dtype=float)
        require_form(self, "jac_h")
        value = self.form("jac_h")(self.vector(z))
        return self.as_matrix(value, (self.n_h, self.n_z), "jac_h")

    def jac_g(self, z) -> np.ndarray:
        """Return inequality Jacobian ``dg/dz``."""
        # With no inequalities the Jacobian is the empty (0, n_z) matrix
        if self.n_g == 0:
            return np.zeros((0, self.n_z), dtype=float)
        require_form(self, "jac_g")
        value = self.form("jac_g")(self.vector(z))
        return self.as_matrix(value, (self.n_g, self.n_z), "jac_g")

    def jac_residual(self, z) -> np.ndarray:
        """Return the residual Jacobian ``dr/dz`` or raise if unavailable."""
        require_form(self, "jac_r")
        value = self.form("jac_r")(self.vector(z))
        return self.as_matrix(value, (self.n_r, self.n_z), "jac_r")

    def scipy_bounds(self):
        """Return SciPy ``minimize`` bounds or ``None``."""
        # An unbounded program passes no bounds
        if self.program.lower is None and self.program.upper is None:
            return None

        # One (lower, upper) pair per entry of z, an open side at ∓∞
        lower, upper = self.box
        bounds = list(zip(lower, upper))

        return bounds

    def warm(self) -> None:
        """Compile every form of the bound tree now, at the sample (the frozen one while the defaults are bound): an offline solve pays no compile inside its timed solve. NumPy compiles nothing."""
        if self.backend == BACKEND_NUMPY:
            return
        z_sample = self.jnp.asarray(self.sample_z)

        for name in self.raw_forms:
            lam = self.sample_multipliers(name)
            self.jax.block_until_ready(self.form(name)(z_sample, *lam))

    def warm_parametric(self) -> None:
        """Compile every parametric form now, at the sample: a program built to be solved on bound values (an online tick) pays no compile inside its first solve. NumPy compiles nothing."""
        if self.backend == BACKEND_NUMPY:
            return
        z_sample = self.jnp.asarray(self.sample_z)

        for name, parametric in self.parametric.items():
            lam = self.sample_multipliers(name)
            self.jax.block_until_ready(parametric(z_sample, self.params, *lam))

    ###########################################################################
    # Internal machinery
    ###########################################################################

    def form(self, name):
        """The ``name`` function at the bound tree, a function of ``z`` (and of the multipliers for a constraint's Hessian): on JAX the frozen form while :meth:`bind` found the compiled defaults, else the parametric one."""
        if self.backend == BACKEND_NUMPY or not self.frozen:
            parametric = self.parametric[name]
            return lambda z, *lam: parametric(z, self.params, *lam)

        # The defaults constants of the trace, compiled on first use
        if name not in self.frozen_forms:
            raw = self.raw_forms[name]
            tree = self.default_tree
            self.frozen_forms[name] = self.jax.jit(lambda z, *lam: raw(z, tree, *lam))

        return self.frozen_forms[name]

    def sample_multipliers(self, name):
        """What the ``name`` form reads after ``z`` at the sample: one multiplier a row for a constraint's Hessian, else nothing."""
        n_rows = {"hess_h": self.n_h, "hess_g": self.n_g}

        return (np.ones(n_rows[name]),) if name in n_rows else ()

    def declared_patterns(self, sparse):
        """The places of each sparse derivative, by name: empty for a program without ``sparsity``, or when the solver reads full arrays."""
        if not sparse or self.program.sparsity is None:
            return {}

        return patterns_of(self.program, self.n_h, self.n_g)

    def native_tree(self, tree):
        """The bound tree as the backend reads it: NumPy keeps it as given, JAX makes every numeric leaf a JAX array (``None`` kept), a traced argument of the compiled functions."""
        if self.backend == BACKEND_NUMPY:
            return tree
        jnp = self.jnp

        return self.jax.tree.map(jnp.asarray, tree)

    def vector(self, z):
        """``z`` as the backend's flat decision vector of shape ``(n_z,)``: :func:`decision_vector` on NumPy, :meth:`jax_decision_vector` on JAX."""
        if self.backend == BACKEND_NUMPY:
            return decision_vector(z, self.n_z)

        return self.jax_decision_vector(z)

    def check_derivative_shapes(self, z) -> None:
        """Evaluate every available quantity once at ``z``: each checks its own shape."""
        self.objective(z)
        self.equality_residual(z)
        self.inequality_margin(z)
        if self.has_gradient:
            self.grad_J(z)
        if self.has_hessian:
            self.hess_J(z)
        if self.has_jacobian_h:
            self.jac_h(z)
        if self.has_jacobian_g:
            self.jac_g(z)
        if self.has_jacobian_residual:
            self.jac_residual(z)

    def check_traced_shapes(self, z_sample) -> None:
        """Every derivative's shape at the sample, by tracing alone: ``∇J`` ``(n_z,)``, ``∂h/∂z`` ``(n_h, n_z)``, ``∂g/∂z`` ``(n_g, n_z)``, ``∇²J`` and the constraints' ``Σᵢ λᵢ ∇²hᵢ``, ``Σᵢ λᵢ ∇²gᵢ`` ``(n_z, n_z)``, ``∂r/∂z`` ``(n_r, n_z)``."""
        n_z = int(np.asarray(self.sample_z).size)
        expected = {
            "J": (),
            "grad_J": (n_z,),
            "hess_J": (n_z, n_z),
            "hess_h": (n_z, n_z),
            "hess_g": (n_z, n_z),
            "jac_h": (self.n_h, n_z),
            "jac_g": (self.n_g, n_z),
            "jac_r": (self.n_r, n_z),
        }

        for name, shape in expected.items():
            raw = self.raw_forms.get(name)
            if name in self.patterns:
                shape = (self.patterns[name].nnz,)
            if raw is None or name in ("jac_h", "jac_g") and shape[0] == 0:
                continue
            lam = self.sample_multipliers(name)
            traced = self.jax.eval_shape(raw, z_sample, self.params, *lam).shape
            if int(np.prod(traced)) != int(np.prod(shape)):
                raise ValueError(
                    f"the program's {name} has shape {tuple(traced)}; expected {shape}"
                )

    def require_traceable(self, z_sample) -> None:
        """Refuse a program whose ``J``, ``h`` or ``g`` does not trace under JAX at ``z_sample`` (a NumPy-only callable)."""
        for label in ("J", "h", "g"):
            if label != "J" and getattr(self.program, label) is None:
                continue
            try:
                self.jax.make_jaxpr(self.raw_forms[label])(z_sample, self.params)
            except Exception as exc:
                raise RuntimeError(
                    f"MathematicalProgram function {label!r} is not JAX-traceable. "
                    "Use backend='numpy' or rewrite the callable with jax.numpy."
                ) from exc

    def jax_decision_vector(self, z):
        """``z`` as a flat JAX array of shape ``(n_z,)``, on a JAX evaluator's ``jnp``."""
        arr = self.jnp.asarray(z).reshape(-1)
        require_decision_shape(arr, self.n_z)
        return arr

    def as_scalar(self, value, label: str) -> float:
        """A native one-element expression as a Python ``float``."""
        arr = np.asarray(value, dtype=float)
        if arr.size != 1:
            raise ValueError(f"{label} must return a scalar")
        return float(arr.reshape(-1)[0])

    def as_vector(self, value, n_expected: int, label: str) -> np.ndarray:
        """A native array as a flat float NumPy vector of ``n_expected`` entries."""
        arr = np.asarray(value, dtype=float).reshape(-1)
        if arr.shape != (n_expected,):
            raise ValueError(f"{label} must have shape ({n_expected},)")
        return arr

    def as_matrix(self, value, shape: tuple[int, int], name: str):
        """The ``name`` derivative as a float NumPy matrix of the given ``shape``, or as a sparse array of its declared places."""
        label = FORM_LABELS[name]
        arr = np.asarray(value, dtype=float)
        if name in self.patterns:
            return coo_array((arr, self.patterns[name].coords), shape=shape)
        if arr.shape != shape:
            raise ValueError(f"{label} must have shape {shape}")
        return arr


###############################################################################
# Internal machinery
###############################################################################


def raw_forms_of(program, xp, backend, use_hessian):
    """
    The program's functions of ``(z, params)``, by name: ``J``, ``h`` and ``g``, a least-squares program's residual ``r``, and the derivatives the backend has.

    A derivative is the program's own when it supplies one. On NumPy that is
    all; on JAX a missing ``∇J`` comes by reverse-mode autodiff in ``z``, a
    missing ``∂h/∂z``, ``∂g/∂z`` or ``∂r/∂z`` by forward mode (for a function
    the program has), and only when ``use_hessian`` asks a missing ``∇²J`` and the
    constraints' ``Σᵢ λᵢ ∇²hᵢ`` and ``Σᵢ λᵢ ∇²gᵢ``, functions of ``(z, params, lam)``.
    """

    def own(function):
        """A function the program supplies, as a function of ``(z, params)``."""
        return lambda z, p: program_call(program, function, z, p)

    def J_raw(z, p):
        return program_call(program, program.J, z, p)

    # h and g flattened, empty when the program has none
    def h_raw(z, p):
        if program.h is None:
            return xp.zeros(0, dtype=z.dtype)
        return xp.asarray(program_call(program, program.h, z, p)).reshape(-1)

    def g_raw(z, p):
        if program.g is None:
            return xp.zeros(0, dtype=z.dtype)
        return xp.asarray(program_call(program, program.g, z, p)).reshape(-1)

    def r_raw(z, p):
        return xp.asarray(program_call(program, program.residual, z, p)).reshape(-1)

    forms = {"J": J_raw, "h": h_raw, "g": g_raw}
    least_squares = isinstance(program, LeastSquaresProgram)
    if least_squares:
        forms["r"] = r_raw
    supplied = {
        name: getattr(program, name)
        for name in ("grad_J", "hess_J", "jac_h", "jac_g")
        if getattr(program, name) is not None
    }
    if least_squares and program.jac_residual is not None:
        supplied["jac_r"] = program.jac_residual
    if backend == BACKEND_NUMPY:
        forms.update({name: own(function) for name, function in supplied.items()})
        return forms

    jax = require_jax()

    # ∇J: the program's own, else by reverse-mode autodiff in z
    forms["grad_J"] = own(program.grad_J) if "grad_J" in supplied else jax.grad(J_raw)

    # ∇²J: the program's own, else by autodiff only when use_hessian asks for it
    if "hess_J" in supplied:
        forms["hess_J"] = own(program.hess_J)
    elif use_hessian:
        forms["hess_J"] = jax.hessian(J_raw)

    # Σᵢ λᵢ ∇²hᵢ and Σᵢ λᵢ ∇²gᵢ: the Hessian of λᵀ h and of λᵀ g, the multipliers held
    if use_hessian and program.h is not None:
        forms["hess_h"] = jax.hessian(lambda z, p, lam: lam @ h_raw(z, p))
    if use_hessian and program.g is not None:
        forms["hess_g"] = jax.hessian(lambda z, p, lam: lam @ g_raw(z, p))

    # ∂h/∂z and ∂g/∂z: the program's own, else by forward-mode autodiff in z
    if "jac_h" in supplied:
        forms["jac_h"] = own(program.jac_h)
    elif program.h is not None:
        forms["jac_h"] = jax.jacfwd(h_raw)

    if "jac_g" in supplied:
        forms["jac_g"] = own(program.jac_g)
    elif program.g is not None:
        forms["jac_g"] = jax.jacfwd(g_raw)

    # ∂r/∂z: the program's own, else by forward-mode autodiff in z
    if "jac_r" in supplied:
        forms["jac_r"] = own(program.jac_residual)
    elif least_squares:
        forms["jac_r"] = jax.jacfwd(r_raw)

    return forms


def sparse_forms_of(evaluator):
    """The derivatives of a program that declares its ``sparsity``, by name: each the entries at its declared places, in one vector."""
    program = evaluator.program
    raw = evaluator.raw_forms
    patterns = evaluator.patterns

    def entries_of(full, pattern):
        """The entries of ``pattern`` in a derivative ``full(z, p)`` the program supplies."""
        rows, columns = pattern.coords
        return lambda z, p: full(z, p)[rows, columns]

    names = [name for name in patterns if name in raw]
    forms = {
        name: entries_of(raw[name], patterns[name])
        for name in names
        if getattr(program, name, None) is not None
    }
    if evaluator.backend == BACKEND_NUMPY:
        return forms

    # The others by autodiff; a Hessian is the Jacobian of a gradient
    grad = evaluator.jax.grad
    J, h, g = raw["J"], raw["h"], raw["g"]
    functions = {
        "jac_h": h,
        "jac_g": g,
        "hess_J": grad(J),
        "hess_h": grad(lambda z, p, lam: lam @ h(z, p)),
        "hess_g": grad(lambda z, p, lam: lam @ g(z, p)),
    }
    for name in names:
        if name not in forms:
            forms[name] = compressed_jacobian(functions[name], patterns[name])

    return forms


def decision_vector(z, n_z: int) -> np.ndarray:
    """``z`` as a flat float array of shape ``(n_z,)``."""
    arr = np.asarray(z, dtype=float).reshape(-1)
    require_decision_shape(arr, n_z)
    return arr


def require_decision_shape(z, n_z):
    """Refuse a decision vector that is not of shape ``(n_z,)``."""
    if tuple(z.shape) != (int(n_z),):
        raise ValueError(f"decision vector must have shape ({int(n_z)},)")


def program_call(program, function, z, params):
    """A program callable at ``(z, params)``: ``function(z)`` for a program without parameters."""
    if program.params is None:
        return function(z)

    return function(z, params)


def jax_modules():
    """``(jax, jnp)`` with the float64 policy applied; refuse a JAX program without JAX installed."""
    try:
        jax = require_jax()
        jnp = require_jax_numpy()
        ensure_jax_x64()
    except ImportError as exc:  # pragma: no cover - optional dependency
        raise ImportError(
            "JAX is required for mathematical-program backend='jax'. "
            "Install with `pip install jax jaxlib`."
        ) from exc

    return jax, jnp


def require_form(evaluator, name):
    """Refuse a derivative the compiled program does not have."""
    if name not in evaluator.raw_forms:
        raise ValueError(
            f"This mathematical-program evaluator has no {FORM_LABELS[name]}"
        )


# What a refusal calls each function of a compiled program
FORM_LABELS = {
    "grad_J": "objective gradient",
    "hess_J": "objective Hessian",
    "hess_h": "equality Hessian",
    "hess_g": "inequality Hessian",
    "jac_h": "equality Jacobian",
    "jac_g": "inequality Jacobian",
    "r": "least-squares residual",
    "jac_r": "residual Jacobian",
}


def require_declared_params(defaults):
    """Refuse parameter values for a program that declares none."""
    if defaults is None:
        raise ValueError(
            "this program declares no parameters: its functions take z alone "
            "(MathematicalProgram(..., params=...) declares them)"
        )
