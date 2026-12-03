"""Which of the controllers the courses and examples build does today's C export handle?

    MINILINK_HEADLESS=1 PYTHONPATH=$PWD python cleanroom/round3/gaps-spatial/test_c_export.py

For each system: ``export_system_to_c``, then ``cc`` and ``ctypes`` (``load_exported_c``), then
the C function against the JAX evaluator at 20 seeded inputs (float32). Reported: exported or
the refusal, the C source's lines, the worst relative error. A failure here is a fact about
the transpiler, not a verdict: the tier promises nothing.
"""

import json
import sys
from pathlib import Path

import jax
import numpy as np

import minilink as ml
from minilink.experimental.c_export import export_system_to_c, load_exported_c

HERE = Path(__file__).resolve().parent
RESULTS = {}


def systems():
    """The candidates, each with the size of what its C function returns."""
    cart = ml.CartPole()
    x_up = np.array([0.0, np.pi, 0.0, 0.0])
    gain = ml.lqr(cart, np.diag([1.0, 10.0, 1.0, 1.0]), np.array([[0.1]]), x_bar=x_up)
    noisy = ml.NoisyCartPole()
    Q_n, R_n = 1e-2 * np.eye(4), 1e-4 * np.eye(4)
    observer = ml.kalman(noisy, Q_n, R_n, x_bar=x_up)
    from minilink.blocks import MLP
    from minilink.control import NeuralPolicy

    yield "P (demo)", ml.P(Kp=8.7, ports="reference"), 1
    yield "PID with anti-windup (demo)", ml.PID(ports="reference", dim=1, Kp=10.0, Ki=1.0, Kd=2.0, tau=0.05, u_min=-5.0, u_max=5.0, e_int_min=-1.0, e_int_max=1.0), 2
    yield "PI saturated (racecar inner loop)", ml.PI(Kp=40.0, Ki=40.0, ports="reference", u_min=-80.0, u_max=80.0), 1
    yield "LQR StateFeedback (cartpole)", gain, 1
    yield "Kalman StateObserver (cartpole_lqg)", observer, 4
    yield "MLP (tutorial advanced/05)", MLP(input_dim=2, output_dim=1, hidden=(4,), output_gain=0.1), 1
    yield "NeuralPolicy (drone PPO)", NeuralPolicy(ml.Drone2D(), hidden=(16, 16)), 2
    yield "Pendulum f (a plant)", ml.Pendulum(), 2
    yield "CartPole f (a plant)", cart, 4


def main():
    rng = np.random.default_rng(0)
    for name, sys_, n_out in systems():
        row = {"n": int(sys_.n), "m": int(sys_.m)}
        try:
            source = export_system_to_c(sys_, "evaluate")
            row["C lines"] = source.count("\n") + 1
            c_eval = load_exported_c(source, "evaluate", n_out=n_out)
            evaluator = sys_.compile(backend="jax")
            worst = 0.0
            for _ in range(20):
                x = rng.uniform(-1, 1, sys_.n).astype(np.float32)
                u = rng.uniform(-1, 1, sys_.m).astype(np.float32)
                if hasattr(evaluator, "f") and sys_.n:
                    ref = evaluator.f(x, u, 0.0)
                else:
                    outs = evaluator.outputs(x, u, 0.0)
                    ref = next(iter(outs.values())) if isinstance(outs, dict) else outs
                ref = np.asarray(ref, dtype=np.float64).ravel()[:n_out]
                got = np.asarray(c_eval(x, u), dtype=np.float64)
                worst = max(worst, float(np.max(np.abs(got - ref) / (1.0 + np.abs(ref)))))
            row["worst relative error (float32)"] = worst
            row["result"] = "exported, matches" if worst < 1e-4 else "exported, differs"
        except NotImplementedError as exc:
            row["result"] = f"refused: {exc}"
        except Exception as exc:  # noqa: BLE001
            row["result"] = f"error: {type(exc).__name__}: {str(exc)[:160]}"
        RESULTS[name] = row
        print(f"{name}: {row}")
    RESULTS["jax version"] = jax.__version__
    (HERE / "test_c_export.json").write_text(json.dumps(RESULTS, indent=1))


if __name__ == "__main__":
    sys.exit(main())
